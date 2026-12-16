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

class WifiSta;

/**
 * @brief ESP32-C3 side of the netlink bridge.
 *
 * Owns framing and the HELLO handshake, both byte-credit windows, the 802.3
 * data path between the physical link and the Wi-Fi station, and the control
 * operations (Wi-Fi, statistics, OTA). Only the bridge task calls the protocol
 * methods.
 */
class Bridge {
public:
    /** @brief Bind the transport and the station; resets all protocol state. */
    void init(Link* link, WifiSta* wifi) noexcept;

    /** @brief Main loop; never returns. */
    [[noreturn]] void run() noexcept;

    /** @brief Forward one diagnostic line as a Log frame when the link is up. */
    void log_line(const char* text, size_t len) noexcept;

private:
    static constexpr uint32_t kHelloPeriodMs = 500u;
    static constexpr uint32_t kSilenceMs     = 3000u;
    static constexpr uint32_t kPingPeriodMs  = 1000u;
    static constexpr uint32_t kReconnectMs   = 5000u;
    // A rate switch is a two-sided operation: if no HELLO_ACK completes within
    // this grace period, fall back to the default rate so the peer can reach us
    // again. Without it a failed switch would strand both ends on one rate.
    static constexpr uint32_t kBaudGraceMs   = 2500u;
    // Absolute credit windows: re-granting on a timer recovers the window after
    // a frame lost on the wire, which would otherwise starve the peer.
    static constexpr uint32_t kWindowRefreshMs = 500u;
    static constexpr uint16_t kFeatures =
        (Link::kRateSwitchable ? static_cast<uint16_t>(netlink::kFeatureBaud) : 0u)
        | (NETLINK_TRANSPORT_SPI ? static_cast<uint16_t>(netlink::kFeatureSpi) : 0u)
        | netlink::kFeatureLog | netlink::kFeatureStats | netlink::kFeatureOta
#if NETBRIDGE_BLE
        | netlink::kFeatureBle
#endif
        ;

    static constexpr int kPoolFrames = 8;
    static constexpr uint16_t kMaxBridgeFrame = 1520;
    static constexpr size_t kLogTextMax = 120;

    struct PoolSlot {
        uint16_t len;
        uint8_t  data[kMaxBridgeFrame];
    };

    static void s_on_frame(const netlink::FrameView& f, void* ctx) noexcept;
    static esp_err_t s_wifi_rx(void* buffer, uint16_t len, void* eb) noexcept;
    static void s_rx_hook(void* ctx) noexcept;

    void pump_uart() noexcept;
    void drain_wifi_rx() noexcept;
    void poll_wifi(uint32_t now) noexcept;
    void timers(uint32_t now) noexcept;
    void drain_logs() noexcept;

    void handle_frame(const netlink::FrameView& f) noexcept;
    void handle_hello(const uint8_t* p, uint16_t len) noexcept;
    void handle_hello_ack(const uint8_t* p, uint16_t len) noexcept;
    void handle_bridge_data(const uint8_t* p, uint16_t len) noexcept;
    void handle_req(const netlink::FrameView& f) noexcept;
    void handle_baud(const netlink::FrameView& f) noexcept;

    void enter_ready() noexcept;
    void reset_link(bool switch_to_default_baud) noexcept;
    void report_wifi(bool up, uint8_t reason, bool log = true) noexcept;
    void hook_sta_rx() noexcept;

    bool send_frame(netlink::FrameType type, netlink::Chan chan, uint8_t flags,
                    uint16_t req_id, const uint8_t* payload, uint16_t len) noexcept;
    void send_hello() noexcept;
    void send_window(uint16_t bytes) noexcept;
    void send_pong(uint16_t req_id, const uint8_t* payload, uint16_t len) noexcept;
    void reply(uint16_t req_id, netlink::Status st,
               const uint8_t* data, uint16_t len) noexcept;
    bool send_data(const uint8_t* data, uint16_t len) noexcept;
    bool wait_tx_credit(uint16_t bytes) noexcept;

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

    Link*           link_ = nullptr;
    WifiSta*        wifi_ = nullptr;
#if NETBRIDGE_BLE
    BridgeBle       ble_{};
    uint16_t        ble_adv_req_id_ = 0;
#endif
    netlink::Decoder decoder_;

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

    bool     wifi_up_ = false;
    bool     wifi_reported_ = false;
    bool     peer_mismatch_logged_ = false;
    uint8_t  wifi_reason_ = 0;

    bool                  ota_active_ = false;
    esp_ota_handle_t      ota_handle_ = 0;
    const esp_partition_t* ota_part_ = nullptr;
    uint32_t              ota_size_ = 0;
    uint32_t              ota_written_ = 0;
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
