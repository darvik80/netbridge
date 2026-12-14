#include "net/spi_transport.h"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <utility>

#include <fcntl.h>
#include <linux/spi/spidev.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <vector>

#include "net/log.h"

namespace netbridge {
namespace {

bool write_text_file(const char* path, const char* text) noexcept
{
    const int fd = ::open(path, O_WRONLY | O_CLOEXEC);
    if (fd < 0) return false;
    const ssize_t n = ::write(fd, text, std::strlen(text));
    ::close(fd);
    return n == static_cast<ssize_t>(std::strlen(text));
}

} // namespace

size_t SpiTransport::Ring::push(const uint8_t* src, size_t n) noexcept
{
    const size_t free = space();
    if (n > free) n = free;
    size_t head = head_.load(std::memory_order_relaxed);
    for (size_t i = 0; i < n; ++i) {
        data_[(head + i) & mask_] = src[i];
    }
    head_.store(head + n, std::memory_order_release);
    return n;
}

size_t SpiTransport::Ring::pop(uint8_t* dst, size_t n) noexcept
{
    const size_t have = size();
    if (n > have) n = have;
    size_t tail = tail_.load(std::memory_order_relaxed);
    for (size_t i = 0; i < n; ++i) {
        dst[i] = data_[(tail + i) & mask_];
    }
    tail_.store(tail + n, std::memory_order_release);
    return n;
}

bool SpiTransport::Ring::pop(uint8_t& out) noexcept
{
    const size_t tail = tail_.load(std::memory_order_relaxed);
    if (tail == head_.load(std::memory_order_acquire)) return false;
    out = data_[tail & mask_];
    tail_.store(tail + 1, std::memory_order_release);
    return true;
}

SpiTransport::SpiTransport(std::string path, uint32_t chunk, int ready_gpio) noexcept
    : path_(std::move(path)),
      chunk_(chunk ? chunk : kChunkBytes),
      ready_gpio_(ready_gpio)
{
}

SpiTransport::~SpiTransport()
{
    close();
}

bool SpiTransport::open()
{
    if (started_) return healthy();

    fd_ = ::open(path_.c_str(), O_RDWR | O_CLOEXEC);
    if (fd_ < 0) {
        NB_LOGW("spi: cannot open %s: %s", path_.c_str(), std::strerror(errno));
        return false;
    }

    uint8_t mode = SPI_MODE_0;
    uint8_t bits = 8;
    uint32_t speed = kSckHz;
    if (ioctl(fd_, SPI_IOC_WR_MODE, &mode) < 0 ||
        ioctl(fd_, SPI_IOC_WR_BITS_PER_WORD, &bits) < 0 ||
        ioctl(fd_, SPI_IOC_WR_MAX_SPEED_HZ, &speed) < 0) {
        NB_LOGE("spi: %s rejected the mode: %s (the controller must run in target "
                "mode with a slave protocol handler)", path_.c_str(), std::strerror(errno));
        ::close(fd_);
        fd_ = -1;
        return false;
    }

    open_ready();
    started_ = true;
    run_.store(true);
    thread_ = std::thread(&SpiTransport::run, this);
    thread_.detach();

    NB_LOGI("spi: %s open, %u-byte chunks", path_.c_str(),
            static_cast<unsigned>(chunk_));
    return true;
}

void SpiTransport::open_ready() noexcept
{
    if (ready_gpio_ < 0) return;

    char path[64];
    char text[16];
    std::snprintf(path, sizeof path, "/sys/class/gpio/gpio%d/direction", ready_gpio_);
    if (!write_text_file(path, "out\n")) {
        std::snprintf(text, sizeof text, "%d", ready_gpio_);
        if (!write_text_file("/sys/class/gpio/export", text)) {
            NB_LOGW("spi: cannot export GPIO %d for READY", ready_gpio_);
            return;
        }
        std::snprintf(path, sizeof path, "/sys/class/gpio/gpio%d/direction", ready_gpio_);
        if (!write_text_file(path, "out\n")) {
            NB_LOGW("spi: GPIO %d is not usable as READY", ready_gpio_);
            return;
        }
    }
    std::snprintf(path, sizeof path, "/sys/class/gpio/gpio%d/value", ready_gpio_);
    ready_fd_ = ::open(path, O_WRONLY | O_CLOEXEC);
    if (ready_fd_ < 0) {
        NB_LOGW("spi: cannot open GPIO %d value: %s", ready_gpio_, std::strerror(errno));
        return;
    }
    apply_ready(false);
}

void SpiTransport::apply_ready(bool high) noexcept
{
    if (ready_fd_ < 0) return;
    const char v = high ? '1' : '0';
    if (::pwrite(ready_fd_, &v, 1, 0) != 1) {
        NB_LOGW("spi: READY write failed: %s", std::strerror(errno));
    }
}

void SpiTransport::run() noexcept
{
    std::vector<uint8_t> tx(chunk_);
    std::vector<uint8_t> rx(chunk_);

    while (run_.load()) {
        const size_t n = tx_.pop(tx.data(), tx.size());
        if (n < tx.size()) {
            std::memset(tx.data() + n, 0, tx.size() - n);
        }

        struct spi_ioc_transfer tr {};
        tr.tx_buf = reinterpret_cast<unsigned long>(tx.data());
        tr.rx_buf = reinterpret_cast<unsigned long>(rx.data());
        tr.len = static_cast<uint32_t>(rx.size());
        tr.speed_hz = kSckHz;
        tr.bits_per_word = 8;

        const int rc = ioctl(fd_, SPI_IOC_MESSAGE(1), &tr);
        if (rc < 0) {
            if (errno == EINTR) continue;
            NB_LOGW("spi: chunk transfer failed: %s", std::strerror(errno));
            if (errno == ENOTTY || errno == EINVAL || errno == ENODEV) {
                NB_LOGE("spi: %s is not in slave mode or has no handler; check the "
                        "device tree (spi-slave) and /sys/class/spi_slave", path_.c_str());
                dead_.store(true);
                break;
            }
            ::usleep(100 * 1000);
            continue;
        }

        const size_t pushed = rx_.push(rx.data(), rx.size());
        if (pushed < rx.size()) {
            rx_dropped_.fetch_add(static_cast<uint32_t>(rx.size() - pushed));
        }

        apply_ready(tx_.size() > 0);
    }
}

void SpiTransport::close()
{
    // A slave transfer blocks until the master clocks; the thread may stay
    // there after run_ drops. Detached, it ends with the process.
    run_.store(false);
    if (ready_fd_ >= 0) {
        ::close(ready_fd_);
        ready_fd_ = -1;
    }
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

bool SpiTransport::getc(uint8_t& out) noexcept
{
    return rx_.pop(out);
}

bool SpiTransport::write(const uint8_t* data, uint16_t len) noexcept
{
    if (dead_.load() || fd_ < 0) return false;
    return tx_.push(data, len) == len;
}

void SpiTransport::flush_rx() noexcept
{
    uint8_t sink[256];
    while (rx_.pop(sink, sizeof sink) > 0) {
    }
}

} // namespace netbridge
