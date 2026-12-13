#ifndef BW16_LINK_H
#define BW16_LINK_H

#include <cstdint>

#include "bw16_spi.h"

// basic_types.h in the Ameba SDK defines u8/u16/u32 as object-like macros,
// which would rewrite the Reader/Writer member names in the shared codec.
#undef u8
#undef u16
#undef u32

#include "net_link_codec.h"

/**
 * @brief Netlink peer on the BW16/RTL8720DN: handshake, heartbeats, credits.
 *
 * Runs the same framed stream as the ESP32-C3 bridge. This stage only keeps
 * the link up: it answers HELLO with HELLO_ACK, echoes PING with PONG and
 * refreshes the credit window, so the STM32 netlink driver reports the peer
 * as ready. Bridged 802.3 traffic is not forwarded yet.
 *
 * The class is owned by one FreeRTOS task; callbacks run in that task and
 * the SPI completion callback only releases its semaphore.
 */
class Bw16Link {
public:
    /** @brief Bind the SPI transport and the decoder. */
    bool init() noexcept;

    /** @brief Task body: pump the byte pipe, then run the protocol timers. */
    void run() noexcept;

    static void task_entry(void* arg) noexcept;

private:
    static constexpr uint32_t kHelloPeriodMs   = 500u;
    static constexpr uint32_t kPingPeriodMs    = 1000u;
    static constexpr uint32_t kSilenceMs       = 3000u;
    static constexpr uint32_t kWindowRefreshMs = 500u;
    static constexpr uint16_t kFeatures =
        static_cast<uint16_t>(netlink::kFeatureSpi) | netlink::kFeatureLog |
        netlink::kFeatureStats | netlink::kFeatureOta;

    static void on_frame(const netlink::FrameView& f, void* ctx) noexcept;
    void handle_frame(const netlink::FrameView& f) noexcept;
    void handle_hello(const uint8_t* p, uint16_t len) noexcept;
    void handle_hello_ack(const uint8_t* p, uint16_t len) noexcept;

    void pump() noexcept;
    void timers(uint32_t now) noexcept;
    void enter_ready() noexcept;
    void reset_link() noexcept;

    bool send_frame(netlink::FrameType type, netlink::Chan chan, uint8_t flags,
                    uint16_t req_id, const uint8_t* payload, uint16_t len) noexcept;
    void send_hello() noexcept;
    void send_window(uint16_t bytes) noexcept;
    void send_pong(uint16_t req_id, const uint8_t* payload, uint16_t len) noexcept;
    void reply(uint16_t req_id, netlink::Status st) noexcept;

    Bw16Spi          spi_;
    netlink::Decoder decoder_;

    bool     ready_ = false;
    uint32_t last_rx_ms_ = 0;
    uint32_t last_hello_ms_ = 0;
    uint32_t last_ping_ms_ = 0;
    uint32_t last_window_ms_ = 0;
    uint16_t tx_credit_ = netlink::kRxWindowBytes;
    uint16_t rx_allowance_ = netlink::kRxWindowBytes;
    uint32_t windows_ = 0;
    uint32_t resets_ = 0;

    uint8_t tx_buf_[netlink::kMaxEncodedWire]{};
};

#endif // BW16_LINK_H
