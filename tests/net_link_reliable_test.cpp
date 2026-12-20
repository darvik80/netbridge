#include "doctest.h"

#include <cstdint>
#include <cstring>
#include <vector>

#include "netlink/net_link_reliable.h"

TEST_CASE("data sequence skips zero and wraps")
{
    CHECK(netlink::next_data_seq(1) == 2);
    CHECK(netlink::next_data_seq(0xFFFFu) == 1);
}

TEST_CASE("cumulative ack covers wrapped sequences")
{
    CHECK(netlink::seq_acked(4, 4));
    CHECK(netlink::seq_acked(4, 3));
    CHECK_FALSE(netlink::seq_acked(4, 5));
    CHECK_FALSE(netlink::seq_acked(0, 1));
    CHECK(netlink::seq_acked(1, 0xFFFFu));
    CHECK_FALSE(netlink::seq_acked(0xFFFFu, 1));
}

TEST_CASE("receiver accepts only the next sequence")
{
    netlink::ReliableRx rx;
    CHECK(rx.ack() == 0);
    CHECK(rx.is_next(1));
    CHECK_FALSE(rx.is_next(2));
    rx.accept(1);
    CHECK(rx.ack() == 1);
    CHECK(rx.is_next(2));
    CHECK_FALSE(rx.is_next(1));
}

TEST_CASE("retransmit window holds payloads until the cumulative ack")
{
    netlink::ReliableTx tx;
    const uint8_t a[] = {1, 2, 3};
    const uint8_t b[] = {4, 5};
    REQUIRE(tx.push(a, sizeof a, 10) == 1);
    REQUIRE(tx.push(b, sizeof b, 11) == 2);
    CHECK(tx.count() == 2);
    CHECK_FALSE(tx.due(40));
    CHECK(tx.due(50));

    netlink::ReliableTx::View view{};
    REQUIRE(tx.at(0, view));
    CHECK(view.seq == 1);
    CHECK(view.len == 3);
    CHECK(std::memcmp(view.data, a, 3) == 0);

    tx.ack(1);
    CHECK(tx.count() == 1);
    REQUIRE(tx.at(0, view));
    CHECK(view.seq == 2);
    CHECK(std::memcmp(view.data, b, 2) == 0);

    tx.pop_tail();
    CHECK(tx.count() == 0);
    CHECK(tx.next_seq() == 2);
}

TEST_CASE("retransmit window refuses more bytes than the credit window")
{
    netlink::ReliableTx tx;
    std::vector<uint8_t> chunk(netlink::kMaxPayload, 0x5A);
    uint32_t stored = 0;
    while (tx.can_push(static_cast<uint16_t>(chunk.size()))) {
        REQUIRE(tx.push(chunk.data(), static_cast<uint16_t>(chunk.size()), 0) != 0);
        stored += chunk.size();
    }
    CHECK(stored <= netlink::kRxWindowBytes);
    CHECK(stored + chunk.size() > netlink::kRxWindowBytes);
}
