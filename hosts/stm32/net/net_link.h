#ifndef NET_NET_LINK_H
#define NET_NET_LINK_H

#include <cstdint>

#include "netlink/net_link_codec.h"
#include "netlink/net_link_config.h"
#include "netlink/net_link_proto.h"
#include "netlink/net_link_reliable.h"
#if NETLINK_TRANSPORT_SPI
#include "net/net_link_spi.h"
#else
#include "net/net_link_uart.h"
#endif

namespace net {

/**
 * @brief STM32 side of the netlink protocol: handshake, credits, control ops.
 *
 * The peer is an ESP32-C3 or BW16 bridge that carries 802.3 frames between its
 * Wi-Fi station and this link, and (when FeatureBle) host-driven BLE GATT.
 * The class owns framing, the HELLO/ACK handshake, the byte credit windows in
 * both directions, heartbeat timing and the control request correlation. It
 * knows nothing about lwIP or sockets: received 802.3 frames go to a sink
 * callback, and the owner feeds outgoing frames through send_data().
 *
 * Only the network thread may call these methods; callbacks also run there.
 */
class NetLink {
public:
    /** @brief Sink for one bridged 802.3 frame. */
    using DataSink = void (*)(const uint8_t* frame, uint32_t len, void* ctx);
    /** @brief Runs lwIP timers while this class waits for the peer. */
    using PumpFn = void (*)(void* ctx);

    /** @brief Wi-Fi association report delivered by the C3. */
    struct WifiUp {
        int8_t  rssi;
        uint8_t channel;
        uint8_t bssid[6];
        char    ssid[33];
        uint8_t sta_mac[6];
    };

    /** @brief Host-facing BLE event from the bridge (BW16 / ESP32-C3). */
    enum class BleEvtKind : uint8_t {
        Connected    = 1,
        Disconnected = 2,
        Write        = 3,
        Cccd         = 4,
    };

    struct BleEvt {
        BleEvtKind kind;
        uint16_t   handle;
        uint16_t   cccd;
        uint8_t    addr[6];
        uint8_t    addr_type;
        uint16_t   data_len;
        const uint8_t* data; ///< points into the frame buffer for Write only
        uint8_t    reason;   ///< Disconnected
    };

    using BleCb = void (*)(const BleEvt& ev, void* ctx);

    NetLink() noexcept = default;

    /** @brief Bind the receive/transmit paths and start the UART. */
    void init(DataSink sink, void* sink_ctx, PumpFn pump, void* pump_ctx) noexcept;

    /** @brief Drain the UART through the COBS decoder. */
    void poll() noexcept;

    /** @brief Handshake and heartbeat maintenance; call every pass with ticks_ms(). */
    void tick(uint32_t now_ms) noexcept;

    /** @brief true once HELLO/HELLO_ACK completed and the peer answers heartbeats. */
    bool ready() const noexcept { return ready_; }

    /** @brief Last negotiated line rate in bit/s (SPI: the fixed SCK rate). */
    uint32_t baud() const noexcept { return phy_.baud(); }

    /** @brief Send one bridged 802.3 frame, waiting for peer credit. */
    bool send_data(const uint8_t* frame, uint32_t len) noexcept;

    /** @brief Ask the peer to join @p ssid; @p save persists it in C3 NVS. */
    netlink::Status wifi_config(const char* ssid, const char* pass, bool save) noexcept;
    /** @brief Reconnect using the credentials the C3 already holds. */
    netlink::Status wifi_connect() noexcept;
    /** @brief Drop the Wi-Fi association. */
    netlink::Status wifi_disconnect() noexcept;
    /** @brief Query the peer radio state into @p out (and refresh wifi_up_ on Connected). */
    netlink::Status wifi_status(netlink::WifiStatusReply& out) noexcept;

    /** @brief Fetch the peer's link statistics. */
    netlink::Status stats(netlink::LinkStats& out) noexcept;

    /** @brief Begin a C3 firmware update of @p size bytes with SHA-256 @p sha256. */
    netlink::Status ota_begin(uint32_t size, const uint8_t sha256[32]) noexcept;
    /** @brief Send one image chunk (Data frame); waits for peer credit. */
    bool ota_write(const uint8_t* data, uint16_t len) noexcept;
    /** @brief Finish the image; the C3 verifies it and restarts. */
    netlink::Status ota_end() noexcept;
    /** @brief Discard the partial image. */
    netlink::Status ota_abort() noexcept;

    /** @brief Walk the baud ladder from the best remaining tier downwards. */
    bool upgrade_baud() noexcept;

    /** @brief Drop one ladder tier after the link proved unstable at this rate. */
    void demote_baud() noexcept;

    /** @brief Last Wi-Fi report (valid after the first Evt::Up). */
    const WifiUp& wifi_up() const noexcept { return wifi_up_; }

    /** @brief Longest text of one forwarded C3 log line. */
    static constexpr uint32_t kPeerLogTextMax = 120;

    /**
     * @brief Dequeue one C3 log line (app thread; the net thread only enqueues).
     *
     * Console output blocks the writer for milliseconds, which is longer than the
     * SPI receive ring survives, so the net thread never prints peer logs itself.
     */
    bool pop_peer_log(uint8_t& level, char* dst, uint32_t cap, uint32_t& len) noexcept;

    /** @brief Callback invoked when the C3 reports association / loss. */
    void set_wifi_cb(void (*fn)(bool up, void* ctx), void* ctx) noexcept
    {
        wifi_cb_ = fn;
        wifi_cb_ctx_ = ctx;
    }

    /** @brief Callback for BLE connection / GATT write / CCCD events. */
    void set_ble_cb(BleCb fn, void* ctx) noexcept
    {
        ble_cb_ = fn;
        ble_cb_ctx_ = ctx;
    }

    /** @brief true when the peer advertised kFeatureBle in HELLO_ACK. */
    bool peer_has_ble() const noexcept
    {
        return (peer_features_ & netlink::kFeatureBle) != 0;
    }

    netlink::Status ble_enable() noexcept;
    netlink::Status ble_disable() noexcept;
    netlink::Status ble_adv_start(const char* name, uint8_t flags = 0) noexcept;
    netlink::Status ble_adv_stop() noexcept;
    netlink::Status ble_gatt_clear() noexcept;
    netlink::Status ble_gatt_add_service(const uint8_t* uuid, uint8_t uuid_len) noexcept;
    netlink::Status ble_gatt_add_char(const uint8_t* uuid, uint8_t uuid_len, uint8_t props,
                                      uint16_t max_len, uint16_t& handle_out) noexcept;
    netlink::Status ble_gatt_set_value(uint16_t handle, const uint8_t* data,
                                       uint16_t len) noexcept;
    netlink::Status ble_notify(uint16_t handle, const uint8_t* data, uint16_t len) noexcept;
    netlink::Status ble_disconnect() noexcept;
    netlink::Status ble_status(netlink::BleStatusReply& out) noexcept;

    /** @brief Non-fatal framing counters since boot. */
    uint32_t crc_errors() const noexcept { return crc_errors_; }
    uint32_t oversize() const noexcept { return oversize_; }
    uint32_t rx_frames() const noexcept { return rx_frames_; }
    uint32_t tx_frames() const noexcept { return tx_frames_; }

    /** @brief Bytes the peer currently lets us send (diagnostics). */
    uint16_t tx_credit() const noexcept { return tx_credit_; }
    /** @brief Bridged frames refused for lack of peer credit since boot. */
    uint32_t credit_drops() const noexcept { return credit_drops_; }
    /** @brief Bridged frames the PHY refused (TX queue full) since boot. */
    uint32_t fifo_drops() const noexcept { return fifo_drops_; }

    /** @brief C3 firmware version from the last HELLO_ACK. */
    uint32_t peer_version() const noexcept { return peer_version_; }
    /** @brief 1 when the C3 reports an empty credential store. */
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

    /** @brief Handle the USART3 interrupt from the application IRQ handler. */
    static void uart_isr() noexcept;

private:
    /** @brief Physical link selected at build time (mutually exclusive). */
#if NETLINK_TRANSPORT_SPI
    using Phy = NetLinkSpi;
#else
    using Phy = NetLinkUart;
#endif

    static constexpr uint32_t kHelloPeriodMs = 500u;
    // Keepalive while ready must be well inside kSilenceMs, or an idle link
    // drops itself between two pings.
    static constexpr uint32_t kPingPeriodMs  = 1000u;
    static constexpr uint32_t kSilenceMs     = 3000u;
    // The credit window is an absolute allowance, so a frame lost on the wire
    // would otherwise leave the peer short of credit forever. Re-granting both
    // halves on a timer resynchronises the window at most one period later.
    static constexpr uint32_t kWindowRefreshMs = 500u;
    static constexpr uint32_t kHandshakeMs     = 1500u;  ///< Wait for HELLO after a rate switch.
    static constexpr uint32_t kErrLogPeriodMs  = 1000u;  ///< Bad-frame console print throttle.
    // A failed switch leaves the peer on the bad rate until its own timers fire
    // (grace when never ready, silence when it went ready), then it drops to
    // kDefaultBaud; this wait must comfortably outlast both.
    static constexpr uint32_t kRecoverMs       = 5000u;
    static constexpr uint16_t kFeatures =
        (Phy::kRateSwitchable ? static_cast<uint16_t>(netlink::kFeatureBaud) : 0u)
        | (NETLINK_TRANSPORT_SPI ? static_cast<uint16_t>(netlink::kFeatureSpi) : 0u)
        | netlink::kFeatureLog | netlink::kFeatureStats | netlink::kFeatureOta
        | netlink::kFeatureAck;

    static void on_frame(const netlink::FrameView& f, void* ctx) noexcept;
    void handle_frame(const netlink::FrameView& f) noexcept;
    void handle_control(const netlink::FrameView& f) noexcept;
    void handle_hello(const uint8_t* p, uint8_t len) noexcept;
    void handle_hello_ack(const uint8_t* p, uint8_t len) noexcept;

    bool send_frame(netlink::FrameType type, netlink::Chan chan, uint8_t flags,
                    uint16_t req_id, const uint8_t* payload, uint16_t len) noexcept;
    void send_hello() noexcept;
    void send_window(uint16_t bytes) noexcept;
    bool flush_window() noexcept;
    void send_pong(uint16_t req_id, const uint8_t* payload, uint16_t len) noexcept;
    void arm_reliable() noexcept;
    void disarm_reliable() noexcept;
    void note_ack(uint16_t ack) noexcept;
    void service_reliable(uint32_t now_ms) noexcept;
    bool wait_tx_slot(uint16_t bytes) noexcept;

    netlink::Status request(netlink::CtrlOp op, const uint8_t* payload, uint16_t len) noexcept;
    netlink::Status request_frame(netlink::FrameType type, uint8_t op,
                                  const uint8_t* payload, uint16_t len) noexcept;
    bool wait_ready(uint32_t timeout_ms) noexcept;
    void pump_once() noexcept;
    bool wait_tx_credit(uint16_t bytes) noexcept;
    void link_lost() noexcept;

    /** @brief Outcome of one ladder step. */
    enum class BaudSwitch : uint8_t {
        Refused,  ///< The peer declined or did not answer the Baud request.
        Lost,     ///< The rate changed but no HELLO_ACK completed in time.
        Ready,    ///< Both sides changed the rate and re-handshook.
    };

    BaudSwitch switch_baud(uint32_t rate, uint32_t handshake_ms) noexcept;
    bool probe_rate(uint32_t rate) noexcept;
    bool recover_default() noexcept;

    Phy                    phy_;
    netlink::Decoder       decoder_;

    DataSink               sink_ = nullptr;
    void*                  sink_ctx_ = nullptr;
    PumpFn                 pump_ = nullptr;
    void*                  pump_ctx_ = nullptr;
    void (*wifi_cb_)(bool, void*) = nullptr;
    void*                  wifi_cb_ctx_ = nullptr;
    BleCb                  ble_cb_ = nullptr;
    void*                  ble_cb_ctx_ = nullptr;

    bool                   ready_ = false;
    uint32_t               last_rx_ms_ = 0;
    uint32_t               last_hello_ms_ = 0;
    uint32_t               last_ping_ms_ = 0;
    uint32_t               last_window_ms_ = 0;
    uint16_t               next_req_id_ = 1;
    uint16_t               pending_req_id_ = 0;
    bool                   resp_pending_ = false;
    netlink::Status        resp_status_ = netlink::Status::Timeout;
    uint8_t                resp_buf_[160]{};
    uint16_t               resp_len_ = 0;
    uint16_t               resp_cap_ = 0;

    uint16_t               tx_credit_ = netlink::kRxWindowBytes;  ///< Bytes the C3 lets us send.
    uint16_t               rx_outstanding_ = netlink::kRxWindowBytes;
    uint16_t               window_bytes_ = netlink::kRxWindowBytes;
    bool                   window_pending_ = false;
    bool                   reliable_ = false;
    bool                   ack_pending_ = false;
    bool                   retransmit_busy_ = false;
    uint32_t               last_rtx_log_ms_ = 0;
    netlink::ReliableRx    reliable_rx_{};
    netlink::ReliableTx    reliable_tx_{};
    uint32_t               credit_drops_ = 0;
    uint32_t               fifo_drops_ = 0;

    uint32_t               crc_errors_ = 0;
    uint32_t               oversize_ = 0;
    uint32_t               last_err_log_ms_ = 0;
    uint32_t               rx_frames_ = 0;
    uint32_t               tx_frames_ = 0;
    uint32_t               pongs_ = 0;
    uint32_t               peer_version_ = 0;
    uint16_t               peer_features_ = 0;   ///< HELLO_ACK feature bits.
    uint8_t                needs_provisioning_ = 0;
    uint8_t                peer_restarted_ = 0;
    uint8_t                peer_mismatch_logged_ = 0;
    uint8_t                baud_next_ = 0;   ///< Ladder index to try first on the next upgrade.

    WifiUp                 wifi_up_{};
    bool                   wifi_is_up_ = false;

    /** @brief C3 log lines queued for the app thread (single producer/consumer). */
    struct PeerLogLine {
        uint8_t level;
        uint8_t len;
        char    text[kPeerLogTextMax];
    };
    static constexpr uint8_t kPeerLogSlots = 8;
    PeerLogLine    peer_logs_[kPeerLogSlots]{};
    volatile uint8_t peer_log_head_ = 0;
    volatile uint8_t peer_log_tail_ = 0;

    uint8_t                tx_buf_[netlink::kMaxEncodedWire]{};
};

} // namespace net

#endif
