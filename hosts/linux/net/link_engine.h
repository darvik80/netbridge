#ifndef NETBRIDGE_LINUX_LINK_ENGINE_H
#define NETBRIDGE_LINUX_LINK_ENGINE_H

#include <cstdint>

#include "net/transport.h"
#include "netlink/net_link_codec.h"
#include "netlink/net_link_proto.h"

namespace netbridge {

/**
 * @brief POSIX implementation of the host half of the netlink protocol.
 *
 * Same wire behaviour as the STM32 and ESP32 hosts: HELLO/HELLO_ACK handshake,
 * absolute byte-credit windows in both directions, 1 s PING and a 3 s silence
 * timeout, control requests, peer log forwarding and the optional baud ladder.
 * The class is single-threaded; transports live below it and only move bytes.
 */
class LinkEngine {
public:
    /** @brief Sink for one bridged 802.3 frame. */
    using DataSink = void (*)(const uint8_t* frame, uint32_t len, void* ctx);

    /** @brief Wi-Fi association report delivered by the bridge. */
    struct WifiUp {
        int8_t  rssi;
        uint8_t channel;
        uint8_t bssid[6];
        char    ssid[33];
        uint8_t sta_mac[6];
    };

    explicit LinkEngine(Transport& phy) noexcept;

    /** @brief Bind the sink and start the handshake. */
    void init(uint32_t now_ms, DataSink sink, void* sink_ctx) noexcept;

    /** @brief Drain the transport through the COBS decoder; false if it died. */
    bool poll() noexcept;

    /** @brief Handshake and heartbeat maintenance; call every pass. */
    void tick(uint32_t now_ms) noexcept;

    /** @brief true once HELLO/HELLO_ACK completed and the peer answers heartbeats. */
    bool ready() const noexcept { return ready_; }

    /** @brief Current line rate in bit/s (SPI: the nominal SCK rate). */
    uint32_t baud() const noexcept { return phy_.baud(); }

    /** @brief Send one bridged 802.3 frame, waiting for peer credit. */
    bool send_data(const uint8_t* frame, uint32_t len) noexcept;

    /** @brief Ask the bridge to join @p ssid; @p save persists it in its NVS. */
    netlink::Status wifi_config(const char* ssid, const char* pass, bool save) noexcept;
    /** @brief Reconnect using the credentials the bridge already holds. */
    netlink::Status wifi_connect() noexcept;
    /** @brief Drop the Wi-Fi association. */
    netlink::Status wifi_disconnect() noexcept;

    /** @brief Fetch the peer's link statistics. */
    netlink::Status stats(netlink::LinkStats& out) noexcept;

    /** @brief Walk the baud ladder from the best remaining tier downwards. */
    bool upgrade_baud() noexcept;

    /** @brief Drop one ladder tier after the link proved unstable at this rate. */
    void demote_baud() noexcept;

    /** @brief Last Wi-Fi report (valid after the first Evt::Up). */
    const WifiUp& wifi_up() const noexcept { return wifi_up_; }

    /** @brief Longest text of one forwarded bridge log line. */
    static constexpr uint32_t kPeerLogTextMax = 120;

    /** @brief Dequeue one bridge log line. */
    bool pop_peer_log(uint8_t& level, char* dst, uint32_t cap, uint32_t& len) noexcept;

    /** @brief Callback invoked when the bridge reports association / loss. */
    void set_wifi_cb(void (*fn)(bool up, void* ctx), void* ctx) noexcept
    {
        wifi_cb_ = fn;
        wifi_cb_ctx_ = ctx;
    }

    /** @brief Non-fatal framing counters since boot. */
    uint32_t crc_errors() const noexcept { return crc_errors_; }
    uint32_t oversize() const noexcept { return oversize_; }
    uint32_t rx_frames() const noexcept { return rx_frames_; }
    uint32_t tx_frames() const noexcept { return tx_frames_; }

    /** @brief Bytes the peer currently lets us send (diagnostics). */
    uint16_t tx_credit() const noexcept { return tx_credit_; }
    /** @brief Bridged frames refused for lack of peer credit since boot. */
    uint32_t credit_drops() const noexcept { return credit_drops_; }
    /** @brief Bridged frames the transport refused (ring full) since boot. */
    uint32_t fifo_drops() const noexcept { return fifo_drops_; }
    /** @brief Bytes the transport overwrote in its receive ring since boot. */
    uint32_t rx_dropped() const noexcept { return phy_.rx_dropped(); }

    /** @brief Bridge firmware version from the last HELLO_ACK. */
    uint32_t peer_version() const noexcept { return peer_version_; }
    /** @brief 1 when the bridge reports an empty credential store. */
    bool peer_needs_provisioning() const noexcept { return needs_provisioning_ != 0; }

    /**
     * @brief Consume the "peer restarted under a live link" flag.
     *
     * Set when the peer opens a fresh handshake while this side stayed ready,
     * i.e. its RAM state (including any credentials) is gone.
     */
    bool take_peer_restart() noexcept
    {
        const bool restarted = peer_restarted_ != 0;
        peer_restarted_ = 0;
        return restarted;
    }

private:
    static constexpr uint32_t kHelloPeriodMs = 500u;
    // Keepalive while ready must be well inside kSilenceMs, or an idle link
    // drops itself between two pings.
    static constexpr uint32_t kPingPeriodMs  = 1000u;
    static constexpr uint32_t kSilenceMs     = 3000u;
    // Re-granting both halves on a timer resynchronises a window that lost a
    // frame on the wire.
    static constexpr uint32_t kWindowRefreshMs = 500u;
    static constexpr uint32_t kHandshakeMs     = 1500u;
    static constexpr uint32_t kErrLogPeriodMs  = 1000u;
    // A failed switch leaves the bridge on its own timers before it parks at
    // the default rate; this wait outlasts both the grace and silence paths.
    static constexpr uint32_t kRecoverMs       = 5000u;

    static void on_frame(const netlink::FrameView& f, void* ctx) noexcept;
    void handle_frame(const netlink::FrameView& f) noexcept;
    void handle_control(const netlink::FrameView& f) noexcept;
    void handle_hello(const uint8_t* p, uint8_t len) noexcept;
    void handle_hello_ack(const uint8_t* p, uint8_t len) noexcept;

    bool send_frame(netlink::FrameType type, netlink::Chan chan, uint8_t flags,
                    uint16_t req_id, const uint8_t* payload, uint16_t len) noexcept;
    void send_hello() noexcept;
    void send_window(uint16_t bytes) noexcept;
    void send_pong(uint16_t req_id, const uint8_t* payload, uint16_t len) noexcept;

    netlink::Status request(netlink::CtrlOp op, const uint8_t* payload, uint16_t len) noexcept;
    netlink::Status request_frame(netlink::FrameType type, uint8_t op,
                                  const uint8_t* payload, uint16_t len) noexcept;
    bool wait_ready(uint32_t timeout_ms) noexcept;
    bool wait_tx_credit(uint16_t bytes) noexcept;
    void link_lost() noexcept;

    /** @brief Outcome of one ladder step. */
    enum class BaudSwitch : uint8_t {
        Refused,
        Lost,
        Ready,
    };

    BaudSwitch switch_baud(uint32_t rate, uint32_t handshake_ms) noexcept;
    bool probe_rate(uint32_t rate) noexcept;
    bool recover_default() noexcept;

    Transport& phy_;
    netlink::Decoder decoder_;

    DataSink sink_ = nullptr;
    void*    sink_ctx_ = nullptr;
    void (*wifi_cb_)(bool, void*) = nullptr;
    void*    wifi_cb_ctx_ = nullptr;

    uint16_t features_ = 0;
    uint32_t now_ms_ = 0;

    bool     ready_ = false;
    uint32_t last_rx_ms_ = 0;
    uint32_t last_hello_ms_ = 0;
    uint32_t last_ping_ms_ = 0;
    uint32_t last_window_ms_ = 0;
    uint16_t next_req_id_ = 1;
    uint16_t pending_req_id_ = 0;
    bool     resp_pending_ = false;
    netlink::Status resp_status_ = netlink::Status::Timeout;
    uint8_t  resp_buf_[160]{};
    uint16_t resp_len_ = 0;
    uint16_t resp_cap_ = 0;

    uint16_t tx_credit_ = netlink::kRxWindowBytes;
    uint16_t rx_outstanding_ = netlink::kRxWindowBytes;
    uint32_t credit_drops_ = 0;
    uint32_t fifo_drops_ = 0;

    uint32_t crc_errors_ = 0;
    uint32_t oversize_ = 0;
    uint32_t last_err_log_ms_ = 0;
    uint32_t rx_frames_ = 0;
    uint32_t tx_frames_ = 0;
    uint32_t pongs_ = 0;
    uint32_t peer_version_ = 0;
    uint16_t peer_features_ = 0;
    uint8_t  needs_provisioning_ = 0;
    uint8_t  peer_restarted_ = 0;
    uint8_t  peer_mismatch_logged_ = 0;
    uint8_t  baud_next_ = 0;

    WifiUp   wifi_up_{};

    struct PeerLogLine {
        uint8_t level;
        uint8_t len;
        char    text[kPeerLogTextMax];
    };
    static constexpr uint8_t kPeerLogSlots = 8;
    PeerLogLine peer_logs_[kPeerLogSlots]{};
    uint8_t     peer_log_head_ = 0;
    uint8_t     peer_log_tail_ = 0;

    uint8_t tx_buf_[netlink::kMaxEncodedWire]{};
};

} // namespace netbridge

#endif
