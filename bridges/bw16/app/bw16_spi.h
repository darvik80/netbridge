#ifndef BW16_SPI_H
#define BW16_SPI_H

#include <cstddef>
#include <cstdint>

#include "FreeRTOS.h"
#include "gpio_api.h"
#include "net_link_config.h"
#include "semphr.h"
#include "spi_api.h"
#include "spi_ex_api.h"

/**
 * @brief SPI1 master byte pipe towards the ESP/STM32 netlink slave.
 *
 * The master owns the clock and runs one full-duplex 1 KiB chunk per
 * transfer, with the SSI hardware driving CS0 for the duration of the chunk.
 * The chunk moves through the FIFO-interrupt stream path: the GDMA variant of
 * this HAL completes its RX half before any byte is clocked and then wedges.
 * A chunk is clocked when the outgoing stream has bytes, when the slave READY
 * input is high, or as a keepalive probe when the bus has been idle. Unused
 * transmit bytes are 0x00 delimiters that the peer's COBS decoder ignores.
 *
 * SCK comes from netlink::kSpiClockHz (override NETLINK_SPI_CLOCK_HZ /
 * BW16_SPI_CLOCK_HZ at build). Must match the host CONFIG_NETBRIDGE_SPI_CLOCK_HZ.
 *
 * GPIO wiring on the BW16-Kit: PA12 MOSI, PA13 MISO, PA14 SCK, PA15 CS,
 * PA26 READY input (ESP32-S3 host GPIO10).
 */
class Bw16Spi {
public:
    static constexpr uint32_t kSckHz   = netlink::kSpiClockHz;
    static constexpr size_t   kChunk   = 1024u;
    static constexpr size_t   kRing    = 16384u;
    static constexpr uint32_t kProbeMs = 500u;

    /** @brief Transport name and rate for the boot log. */
    static constexpr const char* kName = "SPI1";
    // Stringify the compile-time Hz for Phy::kRateText (same surface as UART).
#define BW16_SPI_HZ_STR_(x) #x
#define BW16_SPI_HZ_STR(x) BW16_SPI_HZ_STR_(x)
    static constexpr const char* kRateText = BW16_SPI_HZ_STR(NETLINK_SPI_CLOCK_HZ) " Hz";
#undef BW16_SPI_HZ_STR
#undef BW16_SPI_HZ_STR_
    /** @brief Install SPI1, the READY input and the completion semaphore. */
    bool init() noexcept;

    /** @brief Queue encoded bytes; false when the transmit ring is full. */
    bool write(const uint8_t* data, size_t len) noexcept;

    /** @brief Bytes waiting in the transmit ring. */
    bool pending() const noexcept { return tx_head_ != tx_tail_; }

    /** @brief READY input is high while the STM32 still has bytes to move. */
    bool ready_line() const noexcept { return gpio_read(&ready_) != 0; }

    /** @brief True when the idle probe interval has elapsed. */
    bool probe_due(uint32_t now_ms) const noexcept
    {
        return now_ms - last_probe_ms_ >= kProbeMs;
    }

    void probe_done(uint32_t now_ms) noexcept { last_probe_ms_ = now_ms; }

    /**
     * @brief Clock one full chunk and wait for its completion.
     * @param[out] rx   Start of the received bytes on success.
     * @param[out] len  Number of received bytes (always kChunk on success).
     * @return false when the bus did not complete; the HAL is re-armed then.
     */
    bool transfer(const uint8_t*& rx, size_t& len) noexcept;

    /** @brief Transport errors since boot (DMA start or completion failure). */
    uint32_t errors() const noexcept { return errors_; }

private:
    static void irq_hook(uint32_t id, SpiIrq event);
    bool init_hal() noexcept;
    void recover() noexcept;
    size_t take_tx(uint8_t* dst, size_t cap) noexcept;

    spi_t             spi_{};
    mutable gpio_t    ready_{};
    SemaphoreHandle_t done_ = nullptr;

    alignas(32) uint8_t tx_chunk_[kChunk]{};
    alignas(32) uint8_t rx_chunk_[kChunk]{};

    uint8_t  tx_ring_[kRing]{};
    uint32_t tx_head_ = 0;
    uint32_t tx_tail_ = 0;
    uint32_t errors_  = 0;
    uint32_t last_probe_ms_ = 0;
    bool     initialized_ = false;
};

#endif // BW16_SPI_H
