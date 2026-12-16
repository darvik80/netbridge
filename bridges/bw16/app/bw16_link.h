#ifndef BW16_LINK_H
#define BW16_LINK_H

#include <cstdint>

#ifndef BW16_TRANSPORT_SPI
#define BW16_TRANSPORT_SPI 0
#endif

#if BW16_TRANSPORT_SPI
#include "bw16_spi.h"
#else
#include "bw16_uart.h"
#endif
#include "bw16_wifi.h"
#include "bw16_ble.h"

// The SDK's u8/u16/u32 macros were dropped by bw16_wifi.h, so the shared
// Reader/Writer members keep their names.
#include "net_link_codec.h"

/**
 * @brief Netlink peer and 802.3 bridge on the BW16/RTL8720DN.
 *
 * Runs the same framed stream as the ESP32-C3 bridge: HELLO/HELLO_ACK, PING,
 * credit windows and control requests, plus transparent bridging between the
 * netlink link and the wlan0 station interface at the driver level. Received
 * 802.3 frames are handed to rltk_wlan_send(); frames the driver delivers to
 * wlan0 are copied into a static pool and forwarded as Data frames.
 *
 * The physical link is SPI1 or UART3, selected at build time with
 * BW16_TRANSPORT_SPI; the STM32 side must be built for the same transport.
 * The class is owned by one FreeRTOS task; the Wi-Fi calls and the scan run in
 * Bw16Wifi's task, and the WLAN receive callback only enqueues pool slots.
 */
class Bw16Link {
public:
    /** @brief Physical link selected at build time (mutually exclusive). */
#if BW16_TRANSPORT_SPI
    using Phy = Bw16Spi;
#else
    using Phy = Bw16Uart;
#endif

    /** @brief Bind the SPI transport, the pool and the Wi-Fi worker. */
    bool init() noexcept;

    /** @brief Task body: pump the byte pipe, bridge traffic, run timers. */
    void run() noexcept;

    static void task_entry(void* arg) noexcept;

private:
    static constexpr uint32_t kHelloPeriodMs   = 500u;
    static constexpr uint32_t kPingPeriodMs    = 1000u;
    static constexpr uint32_t kSilenceMs       = 3000u;
    static constexpr uint32_t kWindowRefreshMs = 500u;
    static constexpr uint32_t kWifiPollMs      = 100u;
    static constexpr uint8_t  kPoolFrames      = 8;
    static constexpr uint16_t kFeatures =
        (BW16_TRANSPORT_SPI ? static_cast<uint16_t>(netlink::kFeatureSpi) : 0u) |
        netlink::kFeatureLog | netlink::kFeatureStats | netlink::kFeatureBle;

    struct PoolSlot {
        uint16_t len;
        uint8_t  data[netlink::kMaxPayload];
    };

    static void on_frame(const netlink::FrameView& f, void* ctx) noexcept;
    static err_t s_eth_input(struct pbuf* p, struct netif* netif) noexcept;

    void handle_frame(const netlink::FrameView& f) noexcept;
    void handle_hello(const uint8_t* p, uint16_t len) noexcept;
    void handle_hello_ack(const uint8_t* p, uint16_t len) noexcept;
    void handle_bridge_data(const uint8_t* p, uint16_t len) noexcept;
    void handle_req(const netlink::FrameView& f) noexcept;

    void pump() noexcept;
    void drain_wifi_rx() noexcept;
    void poll_wifi(uint32_t now) noexcept;
    void drain_ble_evt() noexcept;
    void timers(uint32_t now) noexcept;
    void enter_ready() noexcept;
    void reset_link() noexcept;
    void hook_netif() noexcept;

    bool send_frame(netlink::FrameType type, netlink::Chan chan, uint8_t flags,
                    uint16_t req_id, const uint8_t* payload, uint16_t len) noexcept;
    void send_hello() noexcept;
    void send_window(uint16_t bytes) noexcept;
    void send_pong(uint16_t req_id, const uint8_t* payload, uint16_t len) noexcept;
    void reply(uint16_t req_id, netlink::Status st,
               const uint8_t* data, uint16_t len) noexcept;
    void logf(uint8_t level, const char* fmt, ...) noexcept;
    void report_wifi(bool up, uint8_t reason) noexcept;

    bool wait_tx_credit(uint16_t bytes) noexcept;
    bool send_data(const uint8_t* data, uint16_t len) noexcept;

    void op_wifi_config(uint16_t req_id, const uint8_t* body, uint16_t len) noexcept;
    void op_wifi_status(uint16_t req_id) noexcept;
    void op_wifi_scan(uint16_t req_id) noexcept;
    void op_stats(uint16_t req_id) noexcept;
    void op_if_info(uint16_t req_id) noexcept;
    void op_ble(netlink::CtrlOp op, uint16_t req_id, const uint8_t* body, uint16_t len) noexcept;
    static bool parse_uuid(const uint8_t* body, uint16_t len, uint16_t& consumed,
                           const uint8_t*& uuid, uint8_t& uuid_len) noexcept;

    Phy              phy_;
    Bw16Wifi         wifi_;
    Bw16Ble          ble_;
    netlink::Decoder decoder_;

    PoolSlot         pool_[kPoolFrames]{};
    QueueHandle_t    free_q_  = nullptr;
    QueueHandle_t    ready_q_ = nullptr;

    bool     ready_  = false;
    bool     hooked_ = false;
    uint32_t last_rx_ms_ = 0;
    uint32_t last_hello_ms_ = 0;
    uint32_t last_ping_ms_ = 0;
    uint32_t last_window_ms_ = 0;
    uint32_t last_ping_token_ = 0;
    uint32_t last_wifi_poll_ms_ = 0;
    uint32_t rtt_us_ = 0;

    bool     wifi_up_ = false;
    bool     wifi_reported_ = false;
    uint8_t  wifi_reason_ = 0;
    uint16_t scan_req_id_ = 0;
    uint16_t ble_adv_req_id_ = 0;

    uint16_t tx_credit_ = netlink::kRxWindowBytes;
    uint16_t rx_allowance_ = netlink::kRxWindowBytes;

    uint32_t frames_ = 0;
    uint32_t rx_bytes_ = 0;
    uint32_t tx_bytes_ = 0;
    uint32_t windows_ = 0;
    uint32_t resets_ = 0;
    volatile uint32_t wifi_drops_ = 0;

    uint8_t reply_buf_[netlink::kMaxPayload]{};
    uint8_t scan_buf_[Bw16Wifi::kMaxScanWire]{};
    uint8_t tx_buf_[netlink::kMaxEncodedWire]{};
};

#endif // BW16_LINK_H
