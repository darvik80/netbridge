#ifndef NETBRIDGE_LINUX_SPI_TRANSPORT_H
#define NETBRIDGE_LINUX_SPI_TRANSPORT_H

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string>
#include <thread>

#include "net/transport.h"

namespace netbridge {

/**
 * @brief spidev transport on a controller configured as an SPI slave.
 *
 * The ESP32-C3 bridge owns the clock and opens one chip-select frame per fixed
 * chunk (1 KiB by default). A helper thread runs one full-duplex chunk
 * transfer at a time: it takes queued bytes from the transmit ring, pads the
 * rest with 0x00, and hands the received bytes to the decoder. That thread
 * blocks until the master clocks, which is why the protocol engine lives on
 * the main thread and only ever touches the rings.
 *
 * The kernel and device tree must put the controller in target mode
 * (`spi-slave;`) and expose a slave protocol handler, e.g. the generic one via
 * /sys/class/spi_slave/spiN/slave. Where the board needs the READY line, pass
 * its sysfs GPIO number; it goes high whenever bytes are waiting.
 */
class SpiTransport final : public Transport {
public:
    static constexpr uint32_t kChunkBytes = 1024u;
    static constexpr uint32_t kSckHz = 5000000u;

    SpiTransport(std::string path, uint32_t chunk, int ready_gpio) noexcept;
    ~SpiTransport() override;

    bool open() override;
    void close() override;
    bool healthy() const noexcept override { return fd_ >= 0 && !dead_; }

    void poll_rx() override {}
    bool getc(uint8_t& out) noexcept override;
    bool write(const uint8_t* data, uint16_t len) noexcept override;
    void flush_rx() noexcept override;
    bool set_baud(uint32_t) noexcept override { return false; }
    uint32_t baud() const noexcept override { return kSckHz; }
    bool rate_switchable() const noexcept override { return false; }
    bool spi_link() const noexcept override { return true; }
    const char* name() const noexcept override { return "SPI"; }
    uint32_t rx_dropped() const noexcept override { return rx_dropped_.load(); }

private:
    class Ring {
    public:
        explicit Ring(size_t cap) noexcept : cap_(cap), mask_(cap - 1)
        {
            data_ = new uint8_t[cap];
        }
        ~Ring() { delete[] data_; }
        Ring(const Ring&) = delete;
        Ring& operator=(const Ring&) = delete;

        size_t space() const noexcept
        {
            return cap_ - ((head_.load(std::memory_order_relaxed) - tail_.load(std::memory_order_acquire)) & mask_);
        }
        size_t size() const noexcept
        {
            return (head_.load(std::memory_order_acquire) - tail_.load(std::memory_order_relaxed)) & mask_;
        }
        size_t push(const uint8_t* src, size_t n) noexcept;
        size_t pop(uint8_t* dst, size_t n) noexcept;
        bool pop(uint8_t& out) noexcept;

    private:
        size_t cap_;
        size_t mask_;
        uint8_t* data_;
        std::atomic<size_t> head_{0};
        std::atomic<size_t> tail_{0};
    };

    void run() noexcept;
    void apply_ready(bool high) noexcept;
    void open_ready() noexcept;

    std::string path_;
    uint32_t    chunk_;
    int         ready_gpio_;
    int         ready_fd_ = -1;
    int         fd_ = -1;
    bool        started_ = false;
    std::atomic<bool> run_{false};
    std::atomic<bool> dead_{false};

    Ring rx_{32768};
    Ring tx_{16384};
    std::atomic<uint32_t> rx_dropped_{0};

    std::thread thread_;
};

} // namespace netbridge

#endif
