#ifndef NETBRIDGE_LINUX_UART_TRANSPORT_H
#define NETBRIDGE_LINUX_UART_TRANSPORT_H

#include <cstddef>
#include <cstdint>
#include <string>

#include "net/transport.h"

namespace netbridge {

/**
 * @brief termios UART transport with arbitrary line rates (BOTHER).
 *
 * The port is raw 8N1 without flow control. Both directions are software
 * rings fed by non-blocking read()/write(), so the engine never waits on the
 * tty: the daemon loop drains and refills them every pass. Rates outside the
 * standard set are programmed with termios2/BOTHER, which every mainline tty
 * driver accepts when its clock divider can produce the rate.
 */
class UartTransport final : public Transport {
public:
    explicit UartTransport(std::string path, uint32_t initial_baud) noexcept;

    bool open() override;
    void close() override;
    bool healthy() const noexcept override { return fd_ >= 0 && !dead_; }

    void poll_rx() override;
    bool getc(uint8_t& out) noexcept override;
    bool write(const uint8_t* data, uint16_t len) noexcept override;
    void flush_rx() noexcept override;
    bool set_baud(uint32_t rate) noexcept override;
    uint32_t baud() const noexcept override { return baud_; }
    bool rate_switchable() const noexcept override { return true; }
    bool spi_link() const noexcept override { return false; }
    const char* name() const noexcept override { return "UART"; }
    uint32_t rx_dropped() const noexcept override { return dropped_; }

private:
    static constexpr size_t kRxCap = 16 * 1024;
    static constexpr size_t kTxCap = 8 * 1024;

    bool configure() noexcept;
    void flush_tx() noexcept;

    std::string path_;
    int      fd_ = -1;
    bool     dead_ = false;
    uint32_t baud_;
    uint32_t dropped_ = 0;

    uint8_t  rx_[kRxCap]{};
    size_t   rx_head_ = 0;
    size_t   rx_tail_ = 0;

    uint8_t  tx_[kTxCap]{};
    size_t   tx_head_ = 0;
    size_t   tx_tail_ = 0;
};

} // namespace netbridge

#endif
