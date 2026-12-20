#ifndef UART_LINK_H
#define UART_LINK_H

#include <cstddef>
#include <cstdint>

/**
 * @brief UART1 byte pipe to the STM32 netlink port.
 *
 * TX is blocking and waits for the shifter to drain, which is what the baud
 * switch relies on; RX is polled from the driver ring and never blocks.
 */
class UartLink {
public:
    /** @brief The line rate is negotiated over the Baud request. */
    static constexpr bool kRateSwitchable = true;

    // Harness: C3 GPIO7 → STM32 PB11 (RX), GPIO6 ← STM32 PB10 (TX).
    /** @brief TX pin (C3 -> STM32 RX, PB11). */
    static constexpr int kTxPin = 7;
    /** @brief RX pin (C3 <- STM32 TX, PB10). */
    static constexpr int kRxPin = 6;

    /** @brief Transport name for boot logs. */
    static constexpr const char* name() noexcept { return "UART1"; }

    /**
     * @brief Install the driver and start at @p baud.
     * @return false when the UART driver could not be installed.
     */
    bool init(uint32_t baud) noexcept;

    /** @brief Service the transport; the UART is interrupt driven, so no-op. */
    void poll() noexcept {}

    /** @brief Read whatever the driver has buffered; never waits. */
    size_t read(uint8_t* out, size_t cap) noexcept;

    /** @brief Queue @p len bytes in the TX ring. The shifter drains in the background. */
    bool write(const uint8_t* data, size_t len) noexcept;

    /** @brief True when the RX ring already holds bytes for the bridge loop. */
    bool pending() const noexcept;

    /** @brief Drain the transmitter, then apply @p baud and flush stale RX. */
    bool set_baud(uint32_t baud) noexcept;

    /** @brief Discard buffered RX (after PHY unlock / switch). */
    void flush() noexcept;

    /** @brief Current line rate in bit/s. */
    uint32_t baud() const noexcept { return baud_; }

private:
    uint32_t baud_ = 0;
};

#endif // UART_LINK_H
