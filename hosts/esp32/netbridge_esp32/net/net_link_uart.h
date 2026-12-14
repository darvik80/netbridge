#ifndef NETBRIDGE_NET_LINK_UART_H
#define NETBRIDGE_NET_LINK_UART_H

#include <cstddef>
#include <cstdint>

/**
 * @brief UART transport of the ESP32 host netlink.
 *
 * The IDF driver owns the RX ring (Kconfig NETBRIDGE_UART_RX_RING_BYTES);
 * read() never waits. TX is blocking and waits for the shifter to drain, which
 * the baud switch relies on: no byte may still be in flight when the divisor
 * changes.
 */
class NetLinkUart {
public:
    /** @brief The line rate is negotiated over the Baud request. */
    static constexpr bool kRateSwitchable = true;

    /** @brief Transport name for logs. */
    static constexpr const char* name() noexcept { return "uart"; }

    NetLinkUart() noexcept = default;

    /**
     * @brief Install the driver and configure the pins.
     * @return false when the UART driver could not be installed.
     */
    bool init(uint32_t baud) noexcept;

    /** @brief Read whatever the driver has buffered; never waits. */
    size_t read(uint8_t* out, size_t cap) noexcept;

    /** @brief Transmit @p len bytes and wait until they leave the shifter. */
    bool write(const uint8_t* data, size_t len) noexcept;

    /** @brief Discard buffered bytes. */
    void flush_rx() noexcept;

    /** @brief Drain the transmitter, then apply @p baud and flush stale RX. */
    bool set_baud(uint32_t baud) noexcept;

    /** @brief Current line rate in bit/s. */
    uint32_t baud() const noexcept { return baud_; }

private:
    uint32_t baud_ = 0;
};

#endif
