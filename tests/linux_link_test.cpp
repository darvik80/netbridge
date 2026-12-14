#include "doctest.h"

#include <cstring>
#include <deque>
#include <vector>

#include "net/link_engine.h"
#include "net/transport.h"
#include "netlink/net_link_codec.h"

namespace {

class FakeTransport final : public netbridge::Transport {
public:
    struct Seen {
        netlink::FrameType type;
        uint16_t req_id;
        std::vector<uint8_t> payload;
    };

    FakeTransport() { decoder_.set_handler(&FakeTransport::on_frame, this); }

    std::deque<uint8_t> rx;
    std::vector<Seen> seen;
    uint16_t features = netlink::kFeatureLog | netlink::kFeatureStats;
    uint32_t rate = netlink::kDefaultBaud;

    void deliver(netlink::FrameType type, uint16_t req_id,
                 const uint8_t* payload, uint16_t len)
    {
        const uint8_t chan = type == netlink::FrameType::Data
                                 ? static_cast<uint8_t>(netlink::Chan::Data) : 0;
        uint8_t buf[netlink::kMaxEncodedWire];
        const size_t n = netlink::encode_frame(type, chan, 0, req_id, payload, len,
                                               buf, sizeof buf);
        for (size_t i = 0; i < n; ++i) rx.push_back(buf[i]);
    }

    void deliver_hello_ack()
    {
        netlink::HelloAck ack{};
        ack.version = netlink::kVersion;
        ack.max_frame = netlink::kDefaultMaxFrame;
        ack.features = features;
        ack.fw_major = 1;
        ack.fw_minor = 2;
        ack.fw_patch = 3;
        deliver(netlink::FrameType::HelloAck, 0,
                reinterpret_cast<const uint8_t*>(&ack), sizeof ack);
    }

    bool open() override { return true; }
    void close() override {}
    bool healthy() const noexcept override { return true; }
    void poll_rx() override {}
    bool getc(uint8_t& out) noexcept override
    {
        if (rx.empty()) return false;
        out = rx.front();
        rx.pop_front();
        return true;
    }
    bool write(const uint8_t* data, uint16_t len) noexcept override
    {
        decoder_.feed(data, len);
        return true;
    }
    void flush_rx() noexcept override { rx.clear(); }
    bool set_baud(uint32_t baud) noexcept override
    {
        rate = baud;
        return true;
    }
    uint32_t baud() const noexcept override { return rate; }
    bool rate_switchable() const noexcept override { return true; }
    bool spi_link() const noexcept override { return false; }
    const char* name() const noexcept override { return "FAKE"; }

private:
    static void on_frame(const netlink::FrameView& f, void* ctx)
    {
        auto* self = static_cast<FakeTransport*>(ctx);
        const bool hello = f.type == netlink::FrameType::Hello;
        const bool stats = f.type == netlink::FrameType::Req && f.len >= 1 &&
                           f.payload[0] == static_cast<uint8_t>(netlink::CtrlOp::Stats);

        self->seen.push_back(Seen{f.type, f.req_id,
                                  std::vector<uint8_t>(f.payload, f.payload + f.len)});

        if (hello) {
            self->deliver_hello_ack();
        } else if (stats) {
            netlink::LinkStats st{};
            st.frames = 7;
            st.crc_errors = 1;
            st.heap_free = 100000;
            st.heap_min_free = 90000;
            uint8_t body[1 + sizeof st];
            body[0] = static_cast<uint8_t>(netlink::Status::Ok);
            std::memcpy(body + 1, &st, sizeof st);
            self->deliver(netlink::FrameType::Resp, f.req_id, body, sizeof body);
        }
    }

    netlink::Decoder decoder_;
};

struct SinkLog {
    std::vector<std::vector<uint8_t>> frames;
};

void sink(const uint8_t* frame, uint32_t len, void* ctx)
{
    static_cast<SinkLog*>(ctx)->frames.emplace_back(frame, frame + len);
}

std::vector<uint8_t> sample_frame()
{
    std::vector<uint8_t> frame(60);
    for (size_t i = 0; i < frame.size(); ++i) frame[i] = static_cast<uint8_t>(i);
    return frame;
}

} // namespace

TEST_CASE("linux engine completes the handshake and forwards frames")
{
    FakeTransport phy;
    netbridge::LinkEngine engine(phy);
    SinkLog sink_log;

    engine.init(1000, &sink, &sink_log);
    CHECK_FALSE(engine.ready());

    engine.tick(1000);
    CHECK_FALSE(phy.seen.empty());
    CHECK(phy.seen.front().type == netlink::FrameType::Hello);

    CHECK(engine.poll());
    CHECK(engine.ready());
    CHECK(engine.peer_version() == 0x010203u);
    CHECK(engine.baud() == netlink::kDefaultBaud);

    const std::vector<uint8_t> frame = sample_frame();
    CHECK(engine.send_data(frame.data(), static_cast<uint32_t>(frame.size())));

    const auto& data = phy.seen.back();
    CHECK(data.type == netlink::FrameType::Data);
    CHECK(data.payload == frame);

    // A bridged frame from the peer reaches the sink.
    phy.deliver(netlink::FrameType::Data, 0, frame.data(),
                static_cast<uint16_t>(frame.size()));
    CHECK(engine.poll());
    REQUIRE(sink_log.frames.size() == 1);
    CHECK(sink_log.frames[0] == frame);
}

TEST_CASE("linux engine honours peer credit windows")
{
    FakeTransport phy;
    netbridge::LinkEngine engine(phy);

    engine.init(1000, nullptr, nullptr);
    engine.tick(1000);
    CHECK(engine.poll());
    REQUIRE(engine.ready());
    CHECK(engine.tx_credit() == netlink::kRxWindowBytes);

    uint8_t window[2];
    netlink::put_u16(window, 800);
    phy.deliver(netlink::FrameType::Window, 0, window, sizeof window);
    CHECK(engine.poll());
    CHECK(engine.tx_credit() == 800);

    std::vector<uint8_t> frame = sample_frame();
    CHECK(engine.send_data(frame.data(), static_cast<uint32_t>(frame.size())));
    CHECK(engine.tx_credit() == 800 - frame.size());
}

TEST_CASE("linux engine drops the link after three silent seconds")
{
    FakeTransport phy;
    netbridge::LinkEngine engine(phy);

    engine.init(1000, nullptr, nullptr);
    engine.tick(1000);
    CHECK(engine.poll());
    REQUIRE(engine.ready());

    engine.tick(3999);
    CHECK(engine.ready());
    engine.tick(4001);
    CHECK_FALSE(engine.ready());
}

TEST_CASE("linux engine queues peer logs and wifi reports")
{
    FakeTransport phy;
    netbridge::LinkEngine engine(phy);

    engine.init(1000, nullptr, nullptr);
    engine.tick(1000);
    CHECK(engine.poll());
    REQUIRE(engine.ready());

    uint8_t log[6] = {2, 'h', 'e', 'l', 'l', 'o'};
    phy.deliver(netlink::FrameType::Log, 0, log, sizeof log);
    CHECK(engine.poll());

    char text[netbridge::LinkEngine::kPeerLogTextMax + 1] = {};
    uint8_t level = 0;
    uint32_t len = 0;
    REQUIRE(engine.pop_peer_log(level, text, netbridge::LinkEngine::kPeerLogTextMax, len));
    CHECK(level == 2);
    CHECK(len == 5);
    CHECK(std::strcmp(text, "hello") == 0);

    netlink::EvtUp up{};
    up.rssi = -50;
    up.channel = 6;
    up.ssid_len = 4;
    std::memcpy(up.ssid, "test", 4);
    up.sta_mac[0] = 0x02;
    up.sta_mac[5] = 0x42;
    uint8_t body[1 + sizeof up];
    body[0] = static_cast<uint8_t>(netlink::Evt::Up);
    std::memcpy(body + 1, &up, sizeof up);
    phy.deliver(netlink::FrameType::Evt, 0, body, sizeof body);
    CHECK(engine.poll());

    CHECK(std::strcmp(engine.wifi_up().ssid, "test") == 0);
    CHECK(engine.wifi_up().channel == 6);
    CHECK(engine.wifi_up().sta_mac[5] == 0x42);
}

TEST_CASE("linux engine answers a peer-initiated handshake and flags restarts")
{
    FakeTransport phy;
    netbridge::LinkEngine engine(phy);

    engine.init(1000, nullptr, nullptr);

    netlink::Hello hello{};
    hello.version = netlink::kVersion;
    hello.max_frame = netlink::kDefaultMaxFrame;
    hello.features = netlink::kFeatureLog;
    phy.deliver(netlink::FrameType::Hello, 0,
                reinterpret_cast<const uint8_t*>(&hello), sizeof hello);

    CHECK(engine.poll());
    CHECK(engine.ready());

    bool saw_ack = false;
    for (const auto& f : phy.seen) saw_ack |= f.type == netlink::FrameType::HelloAck;
    CHECK(saw_ack);

    // A second HELLO under a live link means the peer lost its RAM state.
    phy.deliver(netlink::FrameType::Hello, 0,
                reinterpret_cast<const uint8_t*>(&hello), sizeof hello);
    CHECK(engine.poll());
    CHECK(engine.take_peer_restart());
    CHECK_FALSE(engine.take_peer_restart());
}

TEST_CASE("linux engine returns peer statistics")
{
    FakeTransport phy;
    netbridge::LinkEngine engine(phy);

    engine.init(1000, nullptr, nullptr);
    engine.tick(1000);
    CHECK(engine.poll());
    REQUIRE(engine.ready());

    netlink::LinkStats st{};
    CHECK(engine.stats(st) == netlink::Status::Ok);
    CHECK(st.frames == 7);
    CHECK(st.crc_errors == 1);
    CHECK(st.heap_free == 100000);
}
