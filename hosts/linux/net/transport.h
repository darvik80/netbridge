#ifndef NETBRIDGE_LINUX_TRANSPORT_H
#define NETBRIDGE_LINUX_TRANSPORT_H

#include <cstdint>

namespace netbridge {

/**
 * @brief Physical link below the netlink engine.
 *
 * The engine only moves bytes: one implementation drives a termios UART, the
 * other a spidev device in slave mode. Implementations are cheap to poll and
 * never block the caller for longer than one line-rate burst.
 */
class Transport {
public:
    virtual ~Transport() = default;

    /** @brief Open the device and start any I/O helper. */
    virtual bool open() = 0;

    /** @brief Release the device. */
    virtual void close() = 0;

    /** @brief false once the device reported an unrecoverable error. */
    virtual bool healthy() const noexcept = 0;

    /** @brief Move pending bytes from the device into the receive ring. */
    virtual void poll_rx() = 0;

    /** @brief Pop one received byte. */
    virtual bool getc(uint8_t& out) noexcept = 0;

    /** @brief Queue bytes for transmission; false when the ring is full. */
    virtual bool write(const uint8_t* data, uint16_t len) noexcept = 0;

    /** @brief Drop every buffered byte in both directions. */
    virtual void flush_rx() noexcept = 0;

    /** @brief Change the line rate; false when the OS rejects it. */
    virtual bool set_baud(uint32_t rate) noexcept = 0;

    /** @brief Current line rate in bit/s (SPI: the nominal SCK rate). */
    virtual uint32_t baud() const noexcept = 0;

    /** @brief true when the Baud control request can change the rate. */
    virtual bool rate_switchable() const noexcept = 0;

    /** @brief true for the SPI link, which sets the Spi feature bit. */
    virtual bool spi_link() const noexcept = 0;

    /** @brief Short name used in diagnostics: "UART" or "SPI". */
    virtual const char* name() const noexcept = 0;

    /** @brief Bytes overwritten in the receive ring since boot. */
    virtual uint32_t rx_dropped() const noexcept { return 0; }
};

} // namespace netbridge

#endif
