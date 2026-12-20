#ifndef BRIDGE_H
#define BRIDGE_H

#include <cstdint>

#include "esp_err.h"
#include "esp_ota_ops.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "link.h"
#include "mbedtls/sha256.h"
#if NETBRIDGE_BLE
#include "bridge_ble.h"
#endif
#include "netlink/net_link_codec.h"
#include "netlink/net_link_config.h"
#include "netlink/net_link_proto.h"
#include "netlink/net_link_reliable.h"

class WifiSta;

/**
 * @brief ESP32-C3 side of the netlink bridge.
 *
 * Dual-listens on UART1 and SPI2 until a host HELLO locks the PHY (SPI wins
 * immediately; UART waits a short hold so a concurrent SPI peer can take
 * over). After lock, framing, credit windows, Wi-Fi bridging and control ops
 * run on the active link only.
 */
class Bridge {
public:
    /** @brief Bind the station; owns both PHYs and resets protocol state. */
    void init(WifiSta* wifi) noexcept;

    /** @brief Main loop; never returns. */
    [[noreturn]] void run() noexcept;

    /** @brief Forward one diagnostic line as a Log frame when the link is up. */
    void log_line(const char* text, size_t len) noexcept;

private:
    enum class Phy : uint8_t { None = 0, Spi = 1, Uart = 2 };

    static constexpr uint32_t kHelloPeriodMs = 500u;
    static constexpr uint32_t kSilenceMs     = 3000u;
    static constexpr uint32_t kPingPeriodMs  = 1000u;
    static constexpr uint32_t kReconnectMs   = 5000u;
    /** @brief UART Hello hold before locking so SPI can still win. */
    static constexpr uint32_t kUartHoldMs    = 1500u;
    // A rate switch is a two-sided operation: if no HELLO_ACK completes within
    // this grace period, fall back to the default rate so the peer can reach us
    // again. Without it a failed switch would strand both ends on one rate.
    static constexpr uint32_t kBaudGraceMs   = 2500u;
    // Absolute credit windows: re-granting on a timer recovers the window after
    // a frame lost on the wire, which would otherwise starve the peer.
    static constexpr uint32_t kWindowRefreshMs = 500u;
    static constexpr uint16_t kBaseFeatures =
        netlink::kFeatureLog | netlink::kFeatureStats | netlink::kFeatureOta
        | netlink::kFeatureAck
#if NETBRIDGE_BLE
        | netlink::kFeatureBle
#endif
        ;

    // ACK bursts during a long HTTP send must not overflow this queue.
    static constexpr int kPoolFrames = 24;
    static constexpr uint16_t kMaxBridgeFrame = 1520;
    static constexpr size_t kLogTextMax = 120;

    struct PoolSlot {
        uint16_t len;
        uint8_t  data[kMaxBridgeFrame];
    };

    static void s_on_frame(const netlink::FrameView& f, void* ctx) noexcept;
    static esp_err_t s_wifi_rx(void* buffer, uint16_t len, void* eb) noexcept;
    static void s_rx_hook(void* ctx) noexcept;

    void pump_links() noexcept;
    /** @brief Retry Wi-Fi frames the driver refused. false while any are still held. */
    bool flush_wifi_pending() noexcept;
    bool hold_wifi_frame(const uint8_t* p, uint16_t len) noexcept;
    void drain_wifi_rx() noexcept;
    void poll_wifi(uint32_t now) noexcept;
    void timers(uint32_t now) noexcept;
    void drain_logs() noexcept;

    void handle_frame(const netlink::FrameView& f) noexcept;
    void handle_hello(const uint8_t* p, uint16_t len) noexcept;
    void handle_hello_ack(const uint8_t* p, uint16_t len) noexcept;
    void handle_bridge_data(uint16_t seq, const uint8_t* p, uint16_t len) noexcept;
    void handle_req(const netlink::FrameView& f) noexcept;
    void handle_baud(const netlink::FrameView& f) noexcept;

    bool phy_features_ok(Phy phy, uint16_t features) const noexcept;
    uint16_t features_for(Phy phy) const noexcept;
    const char* phy_name(Phy phy) const noexcept;
    uint32_t phy_rate(Phy phy) const noexcept;

    void note_spi_hello() noexcept;
    void note_uart_hello() noexcept;
    void lock_phy(Phy phy) noexcept;
    void enter_ready() noexcept;
    void reset_link(bool switch_to_default_baud) noexcept;
    void begin_listen() noexcept;
    void report_wifi(bool up, uint8_t reason, bool log = true) noexcept;
    void hook_sta_rx() noexcept;

    bool send_frame(netlink::FrameType type, netlink::Chan chan, uint8_t flags,
                    uint16_t req_id, const uint8_t* payload, uint16_t len,
                    Phy via = Phy::None) noexcept;
    void send_hello() noexcept;
    void send_hello_on(Phy phy) noexcept;
    void send_window(uint16_t bytes) noexcept;
    void send_pong(uint16_t req_id, const uint8_t* payload, uint16_t len) noexcept;
    void reply(uint16_t req_id, netlink::Status st,
               const uint8_t* data, uint16_t len) noexcept;
    bool send_data(const uint8_t* data, uint16_t len) noexcept;
    bool wait_tx_credit(uint16_t bytes) noexcept;
    void arm_reliable() noexcept;
    void disarm_reliable() noexcept;
    void note_ack(uint16_t ack) noexcept;
    void service_reliable(uint32_t now) noexcept;
    bool flush_ack() noexcept;

    void op_wifi_config(uint16_t req_id, const uint8_t* body, uint16_t len) noexcept;
    void op_wifi_status(uint16_t req_id) noexcept;
    void op_wifi_scan(uint16_t req_id) noexcept;
    void op_stats(uint16_t req_id) noexcept;
    void op_if_info(uint16_t req_id) noexcept;
    void op_ota_begin(uint16_t req_id, const uint8_t* body, uint16_t len) noexcept;
    void op_ota_end(uint16_t req_id) noexcept;
    void op_ota_abort(uint16_t req_id) noexcept;
    void ota_write(const uint8_t* data, uint16_t len) noexcept;
    void ota_fail() noexcept;

#if NETBRIDGE_BLE
    void drain_ble_evt() noexcept;
    void op_ble(netlink::CtrlOp op, uint16_t req_id, const uint8_t* body, uint16_t len) noexcept;
    static bool parse_uuid(const uint8_t* body, uint16_t len, uint16_t& consumed,
                           const uint8_t*& uuid, uint8_t& uuid_len) noexcept;
#endif

    UartLink        uart_{};
    SpiLink         spi_{};
    WifiSta*        wifi_ = nullptr;
#if NETBRIDGE_BLE
    BridgeBle       ble_{};
    uint16_t        ble_adv_req_id_ = 0;
#endif
    netlink::Decoder uart_dec_{};
    netlink::Decoder spi_dec_{};

    Phy      active_ = Phy::None;
    Phy      feeding_ = Phy::None;
    uint32_t uart_hold_ms_ = 0; ///< 0 = no UART hold pending.

    bool     ready_ = false;
    uint32_t last_rx_ms_ = 0;
    uint32_t last_hello_ms_ = 0;
    uint32_t last_ping_ms_ = 0;
    uint32_t last_window_ms_ = 0;
    uint32_t last_wifi_poll_ms_ = 0;
    uint32_t last_wifi_evt_ms_ = 0;
    uint32_t last_reconnect_ms_ = 0;
    uint32_t last_ping_token_ = 0;
    uint32_t baud_set_ms_ = 0;
    uint32_t rtt_us_ = 0;
    uint32_t resets_ = 0;
    uint32_t frames_ = 0;
    uint32_t rx_bytes_ = 0;
    uint32_t tx_bytes_ = 0;
    uint32_t windows_ = 0;
    uint32_t wifi_drops_ = 0;

    uint16_t tx_credit_ = netlink::kRxWindowBytes;
    uint16_t rx_allowance_ = netlink::kRxWindowBytes;
    uint16_t window_grant_ = netlink::kRxWindowBytes;
    uint16_t peer_features_ = 0;
    bool     reliable_ = false;
    bool     ack_pending_ = false;
    bool     retransmit_busy_ = false;
    uint32_t last_rtx_log_ms_ = 0;
    netlink::ReliableRx reliable_rx_{};
    netlink::ReliableTx reliable_tx_{};

    bool     wifi_up_ = false;
    bool     wifi_reported_ = false;
    bool     peer_mismatch_logged_ = false;
    uint8_t  wifi_reason_ = 0;

    bool                  ota_active_ = false;
    esp_ota_handle_t      ota_handle_ = 0;
    const esp_partition_t* ota_part_ = nullptr;
    uint32_t              ota_size_ = 0;
    uint32_t              ota_written_ = 0;
    // One credit window of MSS frames, plus the SPI bytes already clocked.
    static constexpr uint8_t kWifiHold = 12;
    uint8_t               wifi_hold_[kWifiHold][kMaxBridgeFrame]{};
    uint16_t              wifi_hold_len_[kWifiHold]{};
    uint8_t               wifi_hold_n_ = 0;
    uint8_t               ota_sha_expected_[32] = {};
    mbedtls_sha256_context ota_sha_{};

    PoolSlot pool_[kPoolFrames] = {};
    StaticQueue_t free_q_buf_{};
    StaticQueue_t ready_q_buf_{};
    uint8_t free_q_store_[kPoolFrames] = {};
    uint8_t ready_q_store_[kPoolFrames] = {};
    QueueHandle_t free_q_ = nullptr;
    QueueHandle_t ready_q_ = nullptr;

    uint8_t tx_buf_[netlink::kMaxEncodedWire] = {};
};

#endif // BRIDGE_H
