#ifndef NETBRIDGE_NET_LINK_SPI_H
#define NETBRIDGE_NET_LINK_SPI_H

#include <cstddef>
#include <cstdint>

#include "driver/spi_slave.h"
#include "freertos/FreeRTOS.h"

/**
 * @brief SPI slave transport of the ESP32 host netlink.
 *
 * The bridge is the SPI master: it clocks fixed 1 KiB chunks and opens a fresh
 * chip-select frame for each one. This side runs the peripheral as a slave, so
 * the link is a byte pipe; intervals the master leaves unclocked carry no
 * bytes.
 *
 * The slave keeps one transaction armed at all times so a probe is always
 * received. While data is pending it keeps four chunks armed, which keeps up
 * with the master's own four-slot queue. Bytes are pulled from a software ring
 * in frame order and the tail of a chunk is padded with 0x00 delimiters; those
 * delimiters are only ever appended after the ring has run dry, so they can
 * never cut a frame in half.
 *
 * The READY output tells the master that bytes are still queued or in flight;
 * the master clocks continuously only while it is high.
 */
class NetLinkSpi {
public:
    /** @brief The clock is owned by the bridge master. */
    static constexpr bool kRateSwitchable = false;

    /** @brief Transport name for logs. */
    static constexpr const char* name() noexcept { return "spi"; }

    NetLinkSpi() noexcept = default;

    /** @brief Install the SPI slave, start the READY line and the service task. */
    bool init(uint32_t sck_hz) noexcept;

    /** @brief Read buffered bytes; never waits. */
    size_t read(uint8_t* out, size_t cap) noexcept;

    /** @brief Queue @p len bytes; false when the outgoing stream is full. */
    bool write(const uint8_t* data, size_t len) noexcept;

    /** @brief Discard every buffered byte. */
    void flush_rx() noexcept;

    /** @brief Refused: the master owns the fixed clock. */
    bool set_baud(uint32_t) noexcept { return false; }

    /** @brief Nominal SCK rate in bit/s. */
    uint32_t baud() const noexcept { return sck_hz_; }

private:
    static constexpr int    kSlots = 4;
    static constexpr size_t kChunk = 1024;
    static constexpr size_t kRing  = 16384;
    static constexpr size_t kMask  = kRing - 1;

    static void task_entry(void* arg) noexcept;

    void run() noexcept;
    bool arm_one() noexcept;
    void arm_up_to(int target) noexcept;
    void publish(spi_slave_transaction_t* t) noexcept;
    bool update_ready() noexcept;

    spi_slave_transaction_t trans_[kSlots]{};
    alignas(4) uint8_t tx_buf_[kSlots][kChunk]{};
    alignas(4) uint8_t rx_buf_[kSlots][kChunk]{};
    bool    has_data_[kSlots]{};
    uint8_t next_slot_ = 0;
    int     armed_ = 0;
    uint32_t sck_hz_ = 0;
    bool    ready_level_ = false;
    portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;

    alignas(4) uint8_t tx_ring_[kRing]{};
    alignas(4) uint8_t rx_ring_[kRing]{};
    volatile uint32_t tx_head_ = 0;
    volatile uint32_t tx_tail_ = 0;
    volatile uint32_t rx_head_ = 0;
    volatile uint32_t rx_tail_ = 0;
    uint32_t rx_dropped_ = 0;
};

#endif
