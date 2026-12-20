#ifndef SPI_LINK_H
#define SPI_LINK_H

#include <cstddef>
#include <cstdint>

#include "driver/spi_master.h"

/**
 * @brief SPI2 byte pipe between the ESP32-C3 master and the STM32 slave.
 *
 * The C3 owns the clock and only runs it while there is something to move:
 * its own outgoing stream is non-empty or the slave's READY input (GPIO10) is
 * high. A probe chunk every 500 ms keeps the link alive if READY is not wired.
 *
 * Each full-duplex DMA transfer has its own chip-select frame; bytes that
 * arrive before either side has frames to send are 0x00 delimiters, which the
 * shared COBS decoder ignores, so the link behaves as a bidirectional stream.
 *
 * The bridge task calls poll() to collect completed transfers, publish their
 * received bytes and queue more only while the bus should be clocked. The clock
 * rate is fixed, so set_baud() is refused.
 */
class SpiLink {
public:
    /** @brief The SCK rate is a constant of this transport. */
    static constexpr bool kRateSwitchable = false;

    /** @brief SCK (C3 master output). */
    static constexpr int kSckPin = 4;
    /** @brief MOSI (C3 -> STM32 PC3). */
    static constexpr int kMosiPin = 3;
    /** @brief MISO (C3 <- STM32 PB14). */
    static constexpr int kMisoPin = 2;
    /** @brief Chip select, one frame per transfer. */
    static constexpr int kCsPin = 5;
    /** @brief READY input from the STM32; high while its TX is pending. */
    static constexpr int kReadyPin = 10;

    /** @brief Transport name for boot logs. */
    static constexpr const char* name() noexcept { return "SPI2"; }

    /**
     * @brief Install the SPI2 master and queue the first idle transfers.
     * @return false when the bus or the device could not be set up.
     */
    bool init(uint32_t sck_hz) noexcept;

    /**
     * @brief Allow or stop new transfers (probes and TX).
     *
     * When disabled, poll() still collects completed DMA slots so the driver
     * does not stall, but no new clocking is started. Used when the bridge
     * locks onto UART as the active PHY.
     */
    void set_enabled(bool on) noexcept;

    /** @brief true while new transfers are allowed. */
    bool enabled() const noexcept { return enabled_; }

    /** @brief true while a DMA chunk is still on the wire. */
    bool busy() const noexcept { return outstanding_ != 0; }

    /** @brief Collect completed transfers, publish RX, refill and requeue TX. */
    void poll() noexcept;

    /** @brief Read buffered bytes; never waits. */
    size_t read(uint8_t* out, size_t cap) noexcept;

    /** @brief Queue @p len bytes; false when the outgoing stream is full. */
    bool write(const uint8_t* data, size_t len) noexcept;

    /** @brief Drop pending TX/RX rings (after PHY unlock / switch). */
    void flush() noexcept;

    /** @brief Refused: the master owns the fixed clock. */
    bool set_baud(uint32_t) noexcept { return false; }

    /** @brief Current SCK rate in bit/s. */
    uint32_t baud() const noexcept { return sck_hz_; }

private:
    static constexpr int    kSlots = 4;
    static constexpr size_t kChunk = 1024;
    static constexpr size_t kRing  = 16384;
    static constexpr size_t kMask  = kRing - 1;

    /** @brief Clock one chunk at this interval when otherwise idle. */
    static constexpr uint32_t kProbeMs = 500;

    void service(spi_transaction_t* t) noexcept;
    void pump(uint32_t now) noexcept;
    bool queue_one() noexcept;
    /** @brief Bytes the RX ring can still accept, including chunks already on the wire. */
    uint32_t rx_room() const noexcept;

    spi_device_handle_t dev_ = nullptr;
    uint32_t sck_hz_ = 0;
    bool     enabled_ = true;

    spi_transaction_t trans_[kSlots]{};
    uint8_t tx_buf_[kSlots][kChunk]{};
    uint8_t rx_buf_[kSlots][kChunk]{};
    bool busy_[kSlots]{};
    uint32_t outstanding_ = 0;
    uint32_t last_probe_ms_ = 0;

    uint8_t tx_ring_[kRing]{};
    uint8_t rx_ring_[kRing]{};
    uint32_t tx_head_ = 0;
    uint32_t tx_tail_ = 0;
    uint32_t rx_head_ = 0;
    uint32_t rx_tail_ = 0;
    uint32_t rx_dropped_ = 0;
};

#endif // SPI_LINK_H
