#ifndef NET_NET_IF_SELECT_H
#define NET_NET_IF_SELECT_H

/**
 * @file net_if_select.h
 * @brief Pure default-netif policy for the two lwIP interfaces.
 *
 * Ethernet is preferred; Wi-Fi is the fallback. The function is hardware-free so
 * the policy is unit-tested on the host, while the net thread feeds it live
 * link/address states. With the Ethernet port stubbed (link always down) the
 * result is always Wi-Fi, which keeps the failover logic exercised by tests
 * without real PHY hardware.
 */

#include <stdint.h>

namespace kernel::net {

/** @brief Link and address state of one interface, as lwIP sees it. */
struct IfState {
    bool link;  ///< Carrier / association up.
    bool addr;  ///< A usable IPv4 address is bound.
};

constexpr bool usable(IfState s) noexcept { return s.link && s.addr; }

/** @brief Interfaces known to the default-route policy. */
enum class IfIndex : int8_t {
    None = -1,
    Eth  = 0,
    Wifi = 1,
};

/** @brief Ethernet if usable, else Wi-Fi, else none. */
constexpr IfIndex select_default(IfState eth, IfState wifi) noexcept
{
    if (usable(eth)) return IfIndex::Eth;
    if (usable(wifi)) return IfIndex::Wifi;
    return IfIndex::None;
}

/** @brief lwIP netif name for an interface index. */
constexpr const char* if_name(IfIndex i) noexcept
{
    return i == IfIndex::Eth ? "eth0" : (i == IfIndex::Wifi ? "wl0" : "");
}

} // namespace kernel::net

#endif // NET_NET_IF_SELECT_H
