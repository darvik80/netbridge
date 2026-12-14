#include "doctest.h"

#include <algorithm>
#include <cstring>
#include <vector>

#include "netlink/net_link_codec.h"

using namespace netlink;

namespace {

struct Collector {
    FrameType type{};
    uint8_t   chan = 0;
    uint8_t   flags = 0;
    uint16_t  req_id = 0;
    std::vector<uint8_t> payload;
    int count = 0;

    static void on_frame(const FrameView& f, void* ctx)
    {
        auto* self = static_cast<Collector*>(ctx);
        self->type   = f.type;
        self->chan   = f.chan;
        self->flags  = f.flags;
        self->req_id = f.req_id;
        self->payload.assign(f.payload, f.payload + f.len);
        ++self->count;
    }
};

std::vector<uint8_t> make_frame(FrameType type, uint8_t chan, uint8_t flags,
                                uint16_t req_id, const std::vector<uint8_t>& payload)
{
    std::vector<uint8_t> out(kMaxEncodedWire);
    const size_t n = encode_frame(type, chan, flags, req_id, payload.data(),
                                  static_cast<uint16_t>(payload.size()), out.data(), out.size());
    REQUIRE(n > 0);
    out.resize(n);
    return out;
}

uint32_t lcg(uint32_t& s)
{
    s = s * 1664525u + 1013904223u;
    return s;
}

} // namespace

TEST_CASE("link baud whitelist accepts the ladder and the default rate")
{
    CHECK(kDefaultBaud == 115200u);          // the boot rate
    CHECK(kBaudLadder[0] >= 4000000u);       // the ladder reaches ~4 Mbaud
    CHECK(is_link_baud(kDefaultBaud));
    for (size_t i = 0; i < kBaudLadderCount; ++i) CHECK(is_link_baud(kBaudLadder[i]));

    CHECK(!is_link_baud(0));
    CHECK(!is_link_baud(460800));   // the old boot rate, no longer allowed
    CHECK(!is_link_baud(5000000));
    CHECK(!is_link_baud(kBaudLadder[0] + 1u));
    CHECK(!is_link_baud(kDefaultBaud - 1u));
}

TEST_CASE("crc32c known vector")
{
    const uint8_t data[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    CHECK(crc32c(data, sizeof data) == 0xE3069283u);
}

TEST_CASE("cobs roundtrip incl. zeros and escapes")
{
    const uint8_t src[] = {0x11, 0x00, 0x22, 0x00, 0x00, 0xFF, 0x33};
    uint8_t enc[64];
    uint8_t dec[64];
    size_t out = 0;

    const size_t n = cobs_encode(src, sizeof src, enc, sizeof enc);
    REQUIRE(n > 0);
    REQUIRE(cobs_decode(enc, n, dec, sizeof dec, out));
    CHECK(out == sizeof src);
    CHECK(std::memcmp(src, dec, sizeof src) == 0);

    std::vector<uint8_t> zeros(600, 0);
    std::vector<uint8_t> zenc(kMaxEncodedWire);
    REQUIRE(cobs_encode(zeros.data(), zeros.size(), zenc.data(), zenc.size()) > 0);
    const size_t zn = cobs_encode(zeros.data(), zeros.size(), zenc.data(), zenc.size());
    std::vector<uint8_t> zdec(zeros.size());
    REQUIRE(cobs_decode(zenc.data(), zn, zdec.data(), zdec.size(), out));
    CHECK(out == zeros.size());
    CHECK(zdec == zeros);
}

TEST_CASE("frame roundtrip preserves header and payload")
{
    std::vector<uint8_t> payload(kMaxPayload);
    for (size_t i = 0; i < payload.size(); ++i) payload[i] = static_cast<uint8_t>(i * 7u);

    const auto wire = make_frame(FrameType::Data, 1, 0x5A, 0x1234, payload);
    CHECK(wire.back() == 0x00);

    Collector c;
    Decoder d;
    d.set_handler(&Collector::on_frame, &c);
    d.feed(wire.data(), wire.size());

    CHECK(c.count == 1);
    CHECK(c.type == FrameType::Data);
    CHECK(c.chan == 1);
    CHECK(c.flags == 0x5A);
    CHECK(c.req_id == 0x1234);
    CHECK(c.payload == payload);
    CHECK(d.frames() == 1);
    CHECK(d.crc_errors() == 0);
}

TEST_CASE("decoder resynchronises after garbage")
{
    const std::vector<uint8_t> payload = {1, 2, 3, 4};
    const auto wire = make_frame(FrameType::Ping, 0, 0, 77, payload);

    const uint8_t noise[] = {0xAA, 0xBB, 0x00, 0xCC, 0x00};
    Collector c;
    Decoder d;
    d.set_handler(&Collector::on_frame, &c);

    d.feed(noise, sizeof noise);
    d.feed(wire.data(), wire.size());
    CHECK(c.count == 1);
    CHECK(c.req_id == 77);
    CHECK(d.crc_errors() == 2); // the two noise fragments before the first delimiter
}

TEST_CASE("corrupted frame is rejected and the next one decodes")
{
    auto bad = make_frame(FrameType::Req, 0, 0, 1, {1, 2, 3, 4, 5});
    bad[3] ^= 0x40; // flip a byte inside the COBS body
    const auto good = make_frame(FrameType::Resp, 0, 0, 1, {9});

    Collector c;
    Decoder d;
    d.set_handler(&Collector::on_frame, &c);
    d.feed(bad.data(), bad.size());
    d.feed(good.data(), good.size());

    CHECK(c.count == 1);
    CHECK(c.type == FrameType::Resp);
    CHECK(d.crc_errors() == 1);
}

TEST_CASE("oversized frame is dropped without wedging the decoder")
{
    std::vector<uint8_t> big(kMaxEncodedWire + 100, 0x41);
    big.push_back(0x00);
    const auto good = make_frame(FrameType::Pong, 0, 0, 2, {});

    Collector c;
    Decoder d;
    d.set_handler(&Collector::on_frame, &c);
    d.feed(big.data(), big.size());
    d.feed(good.data(), good.size());

    CHECK(c.count == 1);
    CHECK(d.oversize() == 1);
}

TEST_CASE("byte-by-byte feeding delivers the same frame")
{
    const std::vector<uint8_t> payload = {0xDE, 0xAD, 0x00, 0xBE, 0xEF};
    const auto wire = make_frame(FrameType::Data, 1, 0, 5, payload);

    Collector c;
    Decoder d;
    d.set_handler(&Collector::on_frame, &c);
    for (uint8_t b : wire) d.feed(&b, 1);

    CHECK(c.count == 1);
    CHECK(c.payload == payload);
}

TEST_CASE("idle delimiter padding of a byte-pipe link is ignored")
{
    // The SPI transport keeps the clock running and pads idle time with 0x00.
    // Those extra delimiters must not create frames or error counters.
    const auto first  = make_frame(FrameType::Ping, 0, 0, 11, {0x10, 0x20});
    const auto second = make_frame(FrameType::Data, 1, 0, 12, {0x30});

    Collector c;
    Decoder d;
    d.set_handler(&Collector::on_frame, &c);

    std::vector<uint8_t> padding(3000, kDelimiter);
    d.feed(padding.data(), padding.size());
    d.feed(first.data(), first.size());
    d.feed(padding.data(), padding.size());
    d.feed(second.data(), second.size());
    d.feed(padding.data(), padding.size());

    CHECK(c.count == 2);
    CHECK(c.type == FrameType::Data);
    CHECK(c.payload == std::vector<uint8_t>{0x30});
    CHECK(d.frames() == 2);
    CHECK(d.crc_errors() == 0);
    CHECK(d.oversize() == 0);
}

TEST_CASE("frames survive transfer-sized chunk boundaries")
{
    // The SPI master feeds the stream in fixed chunks; a frame may straddle any
    // number of them.
    std::vector<uint8_t> stream;
    for (uint16_t i = 0; i < 20; ++i) {
        const auto wire = make_frame(FrameType::Data, 1, 0, i,
                                     {static_cast<uint8_t>(i), 0, 0xFF});
        stream.insert(stream.end(), wire.begin(), wire.end());
        stream.insert(stream.end(), 37, kDelimiter);   // idle padding
    }

    Collector c;
    Decoder d;
    d.set_handler(&Collector::on_frame, &c);

    constexpr size_t kChunk = 13;
    for (size_t off = 0; off < stream.size(); off += kChunk) {
        const size_t n = std::min(kChunk, stream.size() - off);
        d.feed(stream.data() + off, n);
    }

    CHECK(c.count == 20);
    CHECK(c.req_id == 19);
    CHECK(d.frames() == 20);
    CHECK(d.crc_errors() == 0);
}

TEST_CASE("random byte fuzz never crashes and recovers")
{
    Collector c;
    Decoder d;
    d.set_handler(&Collector::on_frame, &c);

    uint32_t seed = 0x12345678u;
    uint8_t chunk[97];
    for (int round = 0; round < 20000; ++round) {
        for (uint8_t& b : chunk) b = static_cast<uint8_t>(lcg(seed));
        d.feed(chunk, sizeof chunk);
    }

    // A delimiter flushes the partial garbage frame the fuzz left pending.
    const uint8_t resync = kDelimiter;
    d.feed(&resync, 1);
    const auto wire = make_frame(FrameType::Hello, 0, 0, 42, {1, 2, 3});
    d.feed(wire.data(), wire.size());
    CHECK(c.count == 1);
}

TEST_CASE("writer and reader enforce bounds")
{
    uint8_t buf[8];
    Writer w(buf, sizeof buf);
    CHECK(w.put_u8(1));
    CHECK(w.put_u16(0x2233));
    CHECK(w.put_u32(0x44556677u));
    CHECK(w.size() == 7);
    CHECK(!w.put_u16(0xAABB)); // no room
    CHECK(!w.ok());

    Reader r(buf, 7);
    uint8_t a = 0;
    uint16_t b = 0;
    uint32_t d = 0;
    CHECK(r.u8(a));
    CHECK(r.u16(b));
    CHECK(r.u32(d));
    CHECK(a == 1);
    CHECK(b == 0x2233);
    CHECK(d == 0x44556677u);

    uint8_t lenbuf[4] = {3, 'a', 'b', 'c'};
    Reader s(lenbuf, sizeof lenbuf);
    char text[8];
    CHECK(s.str(text, sizeof text));
    CHECK(std::strcmp(text, "abc") == 0);

    uint8_t shortbuf[1] = {5};
    Reader t(shortbuf, sizeof shortbuf);
    CHECK(!t.str(text, sizeof text));
}
