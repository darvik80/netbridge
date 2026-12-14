#include "doctest.h"

#include <cstring>

#include "net/net_if_select.h"

using namespace kernel::net;

TEST_CASE("wifi is used while the ethernet stub is down")
{
    CHECK(select_default({false, false}, {true, true}) == IfIndex::Wifi);
    CHECK(select_default({true, false}, {true, true}) == IfIndex::Wifi);
}

TEST_CASE("ethernet wins when it has an address")
{
    CHECK(select_default({true, true}, {true, true}) == IfIndex::Eth);
    CHECK(select_default({true, true}, {false, false}) == IfIndex::Eth);
}

TEST_CASE("no default when nothing is usable")
{
    CHECK(select_default({false, false}, {false, false}) == IfIndex::None);
    CHECK(select_default({true, false}, {true, false}) == IfIndex::None);
    CHECK(select_default({false, true}, {false, true}) == IfIndex::None);
}

TEST_CASE("interface names match the netif registration")
{
    CHECK(std::strcmp(if_name(IfIndex::Eth), "eth0") == 0);
    CHECK(std::strcmp(if_name(IfIndex::Wifi), "wl0") == 0);
    CHECK(if_name(IfIndex::None)[0] == '\0');
}
