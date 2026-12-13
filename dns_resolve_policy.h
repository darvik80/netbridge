#ifndef NET_DNS_RESOLVE_POLICY_H
#define NET_DNS_RESOLVE_POLICY_H

/**
 * @file dns_resolve_policy.h
 * @brief Pure DNS watchdog policy: the lookup deadline and why it expired.
 *
 * Hardware-free like net_if_select.h, so every branch is covered by host tests;
 * the net thread feeds it the live wl0 and DNS-server state.
 */

#include <stdint.h>

namespace net {

/**
 * @brief Upper bound on one host lookup.
 *
 * lwIP resends a pending query at roughly 2/4/8 s; the former 10 s deadline cut
 * the last retry's reply window short, so a single lost exchange during a
 * netlink flap surfaced as a failed resolve.
 */
constexpr uint32_t kDnsResolveDeadlineMs = 15000u;

/** @brief Why resolve() gave up before an answer arrived. */
enum class DnsFail : uint8_t {
    None = 0,
    NoServer,  ///< DHCP supplied no DNS server, so no query is ever sent.
    LinkDown,  ///< wl0 had no carrier when the lookup was started.
    Timeout,   ///< No answer within the deadline; the link stayed up.
    LinkLost,  ///< The link dropped while the query was pending.
};

/** @brief Failure to report before enqueueing the query, or None. */
constexpr DnsFail dns_start_fail(bool link_up, bool server_configured) noexcept
{
    if (!server_configured) return DnsFail::NoServer;
    if (!link_up) return DnsFail::LinkDown;
    return DnsFail::None;
}

/** @brief Failure to report when the deadline expires. */
constexpr DnsFail dns_deadline_fail(bool link_lost_during_wait) noexcept
{
    return link_lost_during_wait ? DnsFail::LinkLost : DnsFail::Timeout;
}

} // namespace net

#endif // NET_DNS_RESOLVE_POLICY_H
