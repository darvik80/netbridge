#ifndef NETBRIDGE_LINUX_TAP_DEVICE_H
#define NETBRIDGE_LINUX_TAP_DEVICE_H

#include <cstddef>
#include <cstdint>
#include <string>

namespace netbridge {

/**
 * @brief TAP interface carrying bridged 802.3 frames to the local IP stack.
 *
 * The daemon writes every frame received from the bridge to the TAP fd and
 * reads the frames the kernel wants to send. The interface is kept down until
 * the bridge reports association, because the AP only accepts the station
 * address of the C3: the daemon adopts that address before bringing the link
 * up. A MAC given on the command line is applied immediately instead.
 */
class TapDevice {
public:
    TapDevice(std::string name, std::string mac, int mtu) noexcept;
    ~TapDevice();

    bool open();
    void close();

    /** @brief true once the interface exists. */
    bool is_open() const noexcept { return fd_ >= 0; }

    /** @brief TAP file descriptor for read(). */
    int fd() const noexcept { return fd_; }

    /** @brief Interface name, as created. */
    const char* name() const noexcept { return name_.c_str(); }

    /** @brief Read one frame; -1 with errno == EAGAIN when none is queued. */
    int read_frame(uint8_t* dst, size_t cap) noexcept;

    /** @brief Write one frame; false when the kernel queue is full. */
    bool write_frame(const uint8_t* frame, size_t len) noexcept;

    /** @brief Apply the bridge station address and bring the link up. */
    bool adopt_mac(const uint8_t mac[6]);

    /** @brief Bring the interface up with its current address. */
    bool bring_up();

private:
    bool set_mac(const uint8_t mac[6]);
    bool set_mtu(int mtu);

    std::string name_;
    std::string mac_text_;
    int         mtu_;
    int         fd_ = -1;
    int         ctl_ = -1;
    bool        up_ = false;
    bool        mac_logged_ = false;
};

} // namespace netbridge

#endif
