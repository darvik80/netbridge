#include "net/tap_device.h"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <utility>

#include <fcntl.h>
#include <linux/if_ether.h>
#include <linux/if_tun.h>
#include <net/if.h>
#include <net/if_arp.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include "net/log.h"

namespace netbridge {
namespace {

bool parse_mac(const char* text, uint8_t out[6]) noexcept
{
    unsigned v[6];
    if (std::sscanf(text, "%x:%x:%x:%x:%x:%x", &v[0], &v[1], &v[2],
                    &v[3], &v[4], &v[5]) != 6) {
        return false;
    }
    for (int i = 0; i < 6; ++i) {
        if (v[i] > 0xFFu) return false;
        out[i] = static_cast<uint8_t>(v[i]);
    }
    return true;
}

} // namespace

TapDevice::TapDevice(std::string name, std::string mac, int mtu) noexcept
    : name_(std::move(name)), mac_text_(std::move(mac)), mtu_(mtu)
{
    if (name_.empty()) name_ = "nb0";
}

TapDevice::~TapDevice()
{
    close();
}

bool TapDevice::open()
{
    close();

    fd_ = ::open("/dev/net/tun", O_RDWR | O_CLOEXEC | O_NONBLOCK);
    if (fd_ < 0) {
        NB_LOGW("tap: cannot open /dev/net/tun: %s", std::strerror(errno));
        return false;
    }

    struct ifreq ifr {};
    ifr.ifr_flags = IFF_TAP | IFF_NO_PI;
    std::snprintf(ifr.ifr_name, IFNAMSIZ, "%s", name_.c_str());
    if (ioctl(fd_, TUNSETIFF, &ifr) < 0) {
        NB_LOGW("tap: TUNSETIFF %s failed: %s (CAP_NET_ADMIN required)",
                name_.c_str(), std::strerror(errno));
        close();
        return false;
    }
    name_ = ifr.ifr_name;

    ctl_ = ::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (ctl_ < 0) {
        NB_LOGW("tap: control socket failed: %s", std::strerror(errno));
        close();
        return false;
    }

    (void)set_mtu(mtu_);

    uint8_t mac[6];
    if (!mac_text_.empty()) {
        if (!parse_mac(mac_text_.c_str(), mac)) {
            NB_LOGW("tap: bad MAC %s", mac_text_.c_str());
            close();
            return false;
        }
        if (!adopt_mac(mac)) {
            NB_LOGW("tap: cannot apply MAC %s; using the kernel default",
                    mac_text_.c_str());
        }
    }

    NB_LOGI("tap: %s created (MTU %d)", name_.c_str(), mtu_);
    return true;
}

void TapDevice::close()
{
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    if (ctl_ >= 0) {
        ::close(ctl_);
        ctl_ = -1;
    }
    up_ = false;
}

int TapDevice::read_frame(uint8_t* dst, size_t cap) noexcept
{
    if (fd_ < 0) {
        errno = EBADF;
        return -1;
    }
    return static_cast<int>(::read(fd_, dst, cap));
}

bool TapDevice::write_frame(const uint8_t* frame, size_t len) noexcept
{
    if (fd_ < 0) return false;
    const ssize_t n = ::write(fd_, frame, len);
    return n == static_cast<ssize_t>(len);
}

bool TapDevice::set_mtu(int mtu)
{
    if (ctl_ < 0) return false;
    struct ifreq ifr {};
    std::snprintf(ifr.ifr_name, IFNAMSIZ, "%s", name_.c_str());
    ifr.ifr_mtu = mtu;
    if (ioctl(ctl_, SIOCSIFMTU, &ifr) < 0) {
        NB_LOGW("tap: cannot set MTU %d on %s: %s", mtu, name_.c_str(),
                std::strerror(errno));
        return false;
    }
    return true;
}

bool TapDevice::set_mac(const uint8_t mac[6])
{
    if (ctl_ < 0) return false;
    struct ifreq ifr {};
    std::snprintf(ifr.ifr_name, IFNAMSIZ, "%s", name_.c_str());
    ifr.ifr_hwaddr.sa_family = ARPHRD_ETHER;
    std::memcpy(ifr.ifr_hwaddr.sa_data, mac, 6);
    if (ioctl(ctl_, SIOCSIFHWADDR, &ifr) < 0) return false;
    return true;
}

bool TapDevice::bring_up()
{
    if (ctl_ < 0) return false;
    if (up_) return true;

    struct ifreq ifr {};
    std::snprintf(ifr.ifr_name, IFNAMSIZ, "%s", name_.c_str());
    if (ioctl(ctl_, SIOCGIFFLAGS, &ifr) < 0) return false;
    ifr.ifr_flags = static_cast<short>(ifr.ifr_flags | IFF_UP | IFF_RUNNING);
    if (ioctl(ctl_, SIOCSIFFLAGS, &ifr) < 0) {
        NB_LOGW("tap: cannot bring %s up: %s", name_.c_str(), std::strerror(errno));
        return false;
    }
    up_ = true;
    NB_LOGI("tap: %s up", name_.c_str());
    return true;
}

bool TapDevice::adopt_mac(const uint8_t mac[6])
{
    const unsigned or_all = mac[0] | mac[1] | mac[2] | mac[3] | mac[4] | mac[5];
    if (or_all == 0 || (mac[0] & 0x01u) != 0) return false;   // not a station address

    if (!set_mac(mac)) {
        if (!mac_logged_) {
            mac_logged_ = true;
            NB_LOGW("tap: cannot adopt %02x:%02x:%02x:%02x:%02x:%02x: %s",
                    mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
                    std::strerror(errno));
        }
        return bring_up();
    }

    NB_LOGI("tap: adopted station address %02x:%02x:%02x:%02x:%02x:%02x",
            mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    return bring_up();
}

} // namespace netbridge
