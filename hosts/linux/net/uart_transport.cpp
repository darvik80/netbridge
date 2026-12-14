#include "net/uart_transport.h"

#include <cerrno>
#include <cstring>
#include <utility>

#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>

// asm/termbits.h provides struct termios2 and BOTHER; including <termios.h>
// as well would clash on the struct name, so this file uses only the kernel
// interface (TCFLSH replaces tcflush for the same reason).
#include <asm/ioctls.h>
#include <asm/termbits.h>

#include "net/log.h"

namespace netbridge {
namespace {

constexpr uint32_t kBootBaud = 115200u;

} // namespace

UartTransport::UartTransport(std::string path, uint32_t initial_baud) noexcept
    : path_(std::move(path)), baud_(initial_baud ? initial_baud : kBootBaud)
{
}

bool UartTransport::open()
{
    close();
    dead_ = false;

    fd_ = ::open(path_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) {
        NB_LOGW("uart: cannot open %s: %s", path_.c_str(), std::strerror(errno));
        return false;
    }
    if (!configure()) {
        ::close(fd_);
        fd_ = -1;
        return false;
    }

    rx_head_ = rx_tail_ = 0;
    tx_head_ = tx_tail_ = 0;
    NB_LOGI("uart: %s open at %u bit/s", path_.c_str(),
            static_cast<unsigned>(baud_));
    return true;
}

bool UartTransport::configure() noexcept
{
    struct termios2 tio {};
    if (ioctl(fd_, TCGETS2, &tio) < 0) {
        NB_LOGW("uart: %s is not a tty: %s", path_.c_str(), std::strerror(errno));
        return false;
    }

    tio.c_iflag = 0;
    tio.c_oflag = 0;
    tio.c_lflag = 0;
    tio.c_cflag = CS8 | CREAD | CLOCAL;
    tio.c_cc[VMIN]  = 0;
    tio.c_cc[VTIME] = 0;

    tio.c_cflag &= ~CBAUD;
    tio.c_cflag |= BOTHER;
    tio.c_ispeed = baud_;
    tio.c_ospeed = baud_;

    if (ioctl(fd_, TCSETS2, &tio) < 0) {
        NB_LOGW("uart: cannot set %u bit/s on %s: %s", static_cast<unsigned>(baud_),
                path_.c_str(), std::strerror(errno));
        return false;
    }
    return true;
}

void UartTransport::close()
{
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

void UartTransport::poll_rx()
{
    if (fd_ < 0) return;

    uint8_t buf[1024];
    for (;;) {
        const ssize_t n = ::read(fd_, buf, sizeof buf);
        if (n > 0) {
            for (ssize_t i = 0; i < n; ++i) {
                const size_t next = (rx_head_ + 1) % kRxCap;
                if (next == rx_tail_) {
                    dropped_ += static_cast<uint32_t>(n - i);
                    break;
                }
                rx_[rx_head_] = buf[i];
                rx_head_ = next;
            }
            continue;
        }
        if (n == 0) break;
        if (errno == EAGAIN || errno == EWOULDBLOCK) break;
        if (errno == EINTR) continue;
        NB_LOGW("uart: read failed: %s", std::strerror(errno));
        dead_ = true;
        break;
    }

    flush_tx();
}

void UartTransport::flush_tx() noexcept
{
    if (fd_ < 0) return;

    while (tx_head_ != tx_tail_) {
        const size_t chunk = tx_head_ > tx_tail_
                                 ? tx_head_ - tx_tail_
                                 : kTxCap - tx_tail_;
        const ssize_t n = ::write(fd_, tx_ + tx_tail_, chunk);
        if (n > 0) {
            tx_tail_ = (tx_tail_ + static_cast<size_t>(n)) % kTxCap;
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return;
        if (n < 0 && errno == EINTR) continue;
        NB_LOGW("uart: write failed: %s", n < 0 ? std::strerror(errno) : "short write");
        dead_ = true;
        return;
    }
}

bool UartTransport::getc(uint8_t& out) noexcept
{
    if (rx_tail_ == rx_head_) return false;
    out = rx_[rx_tail_];
    rx_tail_ = (rx_tail_ + 1) % kRxCap;
    return true;
}

bool UartTransport::write(const uint8_t* data, uint16_t len) noexcept
{
    if (fd_ < 0 || dead_ || len == 0) return false;

    const size_t used = (tx_head_ + kTxCap - tx_tail_) % kTxCap;
    if (kTxCap - 1 - used < len) {
        flush_tx();
        if (kTxCap - 1 - ((tx_head_ + kTxCap - tx_tail_) % kTxCap) < len) return false;
    }

    for (uint16_t i = 0; i < len; ++i) {
        tx_[tx_head_] = data[i];
        tx_head_ = (tx_head_ + 1) % kTxCap;
    }
    flush_tx();
    return true;
}

void UartTransport::flush_rx() noexcept
{
    if (fd_ >= 0) {
        (void)ioctl(fd_, TCFLSH, TCIFLUSH);
    }
    rx_head_ = rx_tail_ = 0;
}

bool UartTransport::set_baud(uint32_t rate) noexcept
{
    if (fd_ < 0) return false;

    struct termios2 tio {};
    if (ioctl(fd_, TCGETS2, &tio) < 0) return false;

    tio.c_cflag &= ~CBAUD;
    tio.c_cflag |= BOTHER;
    tio.c_ispeed = rate;
    tio.c_ospeed = rate;

    if (ioctl(fd_, TCSETS2, &tio) < 0) {
        NB_LOGW("uart: rate %u bit/s refused: %s", static_cast<unsigned>(rate),
                std::strerror(errno));
        return false;
    }
    baud_ = rate;
    return true;
}

} // namespace netbridge
