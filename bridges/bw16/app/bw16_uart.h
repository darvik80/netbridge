#ifndef BW16_UART_H
#define BW16_UART_H

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "FreeRTOS.h"
#include "PinNames.h"
#include "serial_api.h"

/**
 * @brief UART3 byte pipe towards the STM32 netlink port.
 *
 * PB_1 (TX) / PB_2 (RX), AF, 8N1 at a fixed 115200 bit/s, which is the STM32
 * boot rate; this bridge does not implement the Baud request, so the link stays
 * at that rate. UART0 stays with the SDK console, so the SPI1 pins (PA12..PA15,
 * PA30) remain free when this transport is selected.
 *
 * RX runs from the UART interrupt into an 8 KiB ring, so a blocking transmit
 * of a full 1520-byte frame cannot overflow the hardware FIFO. TX is polled
 * through the SDK's serial_putc(), which waits for FIFO space.
 */
class Bw16Uart {
public:
    static constexpr size_t   kChunk = 1024u;
    static constexpr uint32_t kBaud  = 115200u;

    /** @brief Transport name and rate for the boot log. */
    static constexpr const char* kName     = "UART3";
    static constexpr const char* kRateText = "115200 bit/s";

    /** @brief Route PB_1/PB_2, apply 8N1 at kBaud and arm the RX interrupt. */
    bool init() noexcept;

    /** @brief Transmit @p len bytes; blocks while the FIFO is full. */
    bool write(const uint8_t* data, size_t len) noexcept;

    /** @brief No transmit ring: frames leave synchronously. */
    bool pending() const noexcept { return false; }

    /** @brief Bytes buffered by the RX interrupt are waiting. */
    bool ready_line() const noexcept;

    /** @brief UART needs no idle probe; the RX interrupt already wakes the pump. */
    bool probe_due(uint32_t now_ms) const noexcept
    {
        (void)now_ms;
        return false;
    }

    void probe_done(uint32_t now_ms) noexcept { (void)now_ms; }

    /**
     * @brief Take one chunk out of the RX ring.
     * @param[out] rx   Start of the copied bytes.
     * @param[out] len  Number of bytes, 0 when the ring is empty.
     * @return false only when the transport cannot make progress.
     */
    bool transfer(const uint8_t*& rx, size_t& len) noexcept;

    /** @brief Bytes the ring dropped because the consumer fell behind. */
    uint32_t errors() const noexcept { return drops_; }

private:
    static constexpr size_t   kRingSize = 16384u;
    static constexpr uint32_t kRingMask = kRingSize - 1u;

    static void irq_entry(uint32_t id, SerialIrq event);
    void on_rx_irq() noexcept;

    serial_t serial_{};

    std::atomic<uint32_t> head_{0};
    std::atomic<uint32_t> tail_{0};
    volatile uint32_t     drops_ = 0;

    uint8_t ring_[kRingSize]{};
    uint8_t rx_[kChunk]{};
};

#endif // BW16_UART_H
