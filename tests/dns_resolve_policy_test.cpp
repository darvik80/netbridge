#include "doctest.h"

#include "net/dns_resolve_policy.h"

using namespace net;

TEST_CASE("DNS deadline outlives the retry window that used to be cut short")
{
    // lwIP resends at roughly 2/4/8 s; the former 10 s deadline discarded the
    // answer to the last retry, which looked like a broken name during flaps.
    CHECK(kDnsResolveDeadlineMs > 10000u);
}

TEST_CASE("a lookup is refused with a specific reason before it is sent")
{
    CHECK(dns_start_fail(true, true) == DnsFail::None);
    CHECK(dns_start_fail(true, false) == DnsFail::NoServer);
    CHECK(dns_start_fail(false, true) == DnsFail::LinkDown);
    CHECK(dns_start_fail(false, false) == DnsFail::NoServer);
}

TEST_CASE("an expired deadline distinguishes a lost link from silence")
{
    CHECK(dns_deadline_fail(false) == DnsFail::Timeout);
    CHECK(dns_deadline_fail(true) == DnsFail::LinkLost);
}
