#include "bw16_link.h"

#include <cstdio>
#include <cstring>

#include "task.h"

namespace {

uint32_t now_ms() noexcept { return xTaskGetTickCount() * portTICK_PERIOD_MS; }

constexpr uint8_t kFwMajor = 0;
constexpr uint8_t kFwMinor = 1;
constexpr uint8_t kFwPatch = 0;

// A few chunks per pass keep the protocol timers running while the STM32
// backlogs several frames; the transport rings absorb the rest.
constexpr int kChunksPerPass = 8;

} // namespace

bool Bw16Link::init() noexcept
{
    decoder_.set_handler(&Bw16Link::on_frame, this);
    decoder_.reset();
    if (!spi_.init()) return false;
    last_rx_ms_ = now_ms();
    return true;
}

void Bw16Link::task_entry(void* arg) noexcept
{
    static_cast<Bw16Link*>(arg)->run();
}

void Bw16Link::run() noexcept
{
    for (;;) {
        pump();
        const uint32_t now = now_ms();
        timers(now);
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

void Bw16Link::pump() noexcept
{
    for (int i = 0; i < kChunksPerPass; ++i) {
        const uint32_t now = now_ms();
        const bool need = spi_.pending() || spi_.ready_line();
        if (!need) {
            if (!spi_.probe_due(now)) return;
            spi_.probe_done(now);
        }

        const uint8_t* rx = nullptr;
        if (!spi_.transfer(rx)) return;
        decoder_.feed(rx, Bw16Spi::kChunk);
    }
}

void Bw16Link::timers(uint32_t now) noexcept
{
    if (ready_) {
        if (now - last_rx_ms_ >= kSilenceMs) {
            printf("[bw16] stm32 silent, dropping the link\n");
            reset_link();
            return;
        }
        if (now - last_ping_ms_ >= kPingPeriodMs) {
            last_ping_ms_ = now;
            uint8_t token[4];
            netlink::put_u32(token, now);
            send_frame(netlink::FrameType::Ping, netlink::Chan::Control, 0, 0, token, 4);
        }
        if (now - last_window_ms_ >= kWindowRefreshMs) {
            last_window_ms_ = now;
            rx_allowance_ = netlink::kRxWindowBytes;
            send_window(rx_allowance_);
        }
        return;
    }

    if (now - last_hello_ms_ >= kHelloPeriodMs) send_hello();
}

void Bw16Link::on_frame(const netlink::FrameView& f, void* ctx) noexcept
{
    static_cast<Bw16Link*>(ctx)->handle_frame(f);
}

void Bw16Link::handle_frame(const netlink::FrameView& f) noexcept
{
    last_rx_ms_ = now_ms();

    switch (f.type) {
    case netlink::FrameType::Hello:
        handle_hello(f.payload, f.len);
        break;
    case netlink::FrameType::HelloAck:
        handle_hello_ack(f.payload, f.len);
        break;
    case netlink::FrameType::Window:
        if (f.len >= 2) tx_credit_ = netlink::get_u16(f.payload);
        ++windows_;
        break;
    case netlink::FrameType::Ping:
        send_pong(f.req_id, f.payload, f.len);
        break;
    case netlink::FrameType::Reset:
        reset_link();
        send_hello();
        break;
    case netlink::FrameType::Req:
        if (ready_) reply(f.req_id, netlink::Status::Unsupported);
        break;
    default:
        break;
    }
}

void Bw16Link::handle_hello(const uint8_t* p, uint16_t len) noexcept
{
    if (len < sizeof(netlink::Hello)) return;
    netlink::Hello hello{};
    std::memcpy(&hello, p, sizeof hello);
    if (hello.version != netlink::kVersion) return;

    netlink::HelloAck ack{};
    ack.version            = netlink::kVersion;
    ack.max_frame          = netlink::kDefaultMaxFrame;
    ack.features           = kFeatures;
    ack.fw_major           = kFwMajor;
    ack.fw_minor           = kFwMinor;
    ack.fw_patch           = kFwPatch;
    ack.reset_reason       = 0xFF;
    ack.needs_provisioning = 0;
    send_frame(netlink::FrameType::HelloAck, netlink::Chan::Control, 0, 0,
               reinterpret_cast<const uint8_t*>(&ack), sizeof ack);

    if (!ready_) enter_ready();
}

void Bw16Link::handle_hello_ack(const uint8_t* p, uint16_t len) noexcept
{
    if (len < sizeof(netlink::HelloAck)) return;
    netlink::HelloAck ack{};
    std::memcpy(&ack, p, sizeof ack);
    if (ack.version != netlink::kVersion) return;
    if (!ready_) enter_ready();
}

void Bw16Link::enter_ready() noexcept
{
    ready_ = true;
    last_ping_ms_ = now_ms();
    last_window_ms_ = last_ping_ms_;
    tx_credit_ = netlink::kRxWindowBytes;
    rx_allowance_ = netlink::kRxWindowBytes;
    send_window(rx_allowance_);
    printf("[bw16] link ready (SPI %lu Hz)\n",
           static_cast<unsigned long>(Bw16Spi::kSckHz));
}

void Bw16Link::reset_link() noexcept
{
    ready_ = false;
    ++resets_;
    tx_credit_ = netlink::kRxWindowBytes;
    rx_allowance_ = netlink::kRxWindowBytes;
    decoder_.reset();
    last_hello_ms_ = 0;
}

bool Bw16Link::send_frame(netlink::FrameType type, netlink::Chan chan, uint8_t flags,
                          uint16_t req_id, const uint8_t* payload, uint16_t len) noexcept
{
    if (len > netlink::kMaxPayload) return false;
    const size_t n = netlink::encode_frame(type, static_cast<uint8_t>(chan), flags, req_id,
                                           payload, len, tx_buf_, sizeof tx_buf_);
    if (n == 0) return false;
    return spi_.write(tx_buf_, n);
}

void Bw16Link::send_hello() noexcept
{
    last_hello_ms_ = now_ms();

    netlink::Hello hello{};
    hello.version   = netlink::kVersion;
    hello.max_frame = netlink::kDefaultMaxFrame;
    hello.features  = kFeatures;
    send_frame(netlink::FrameType::Hello, netlink::Chan::Control, 0, 0,
               reinterpret_cast<const uint8_t*>(&hello), sizeof hello);
}

void Bw16Link::send_window(uint16_t bytes) noexcept
{
    uint8_t p[2];
    netlink::put_u16(p, bytes);
    send_frame(netlink::FrameType::Window, netlink::Chan::Control, 0, 0, p, sizeof p);
}

void Bw16Link::send_pong(uint16_t req_id, const uint8_t* payload, uint16_t len) noexcept
{
    send_frame(netlink::FrameType::Pong, netlink::Chan::Control, 0, req_id, payload, len);
}

void Bw16Link::reply(uint16_t req_id, netlink::Status st) noexcept
{
    uint8_t body[1];
    body[0] = static_cast<uint8_t>(st);
    send_frame(netlink::FrameType::Resp, netlink::Chan::Control, 0, req_id, body, sizeof body);
}

extern "C" void bw16_app_start(void)
{
    static Bw16Link link;

    if (!link.init()) {
        printf("[bw16] SPI1 init failed\n");
        return;
    }
    printf("[bw16] netlink peer on SPI1, SCK %lu Hz\n",
           static_cast<unsigned long>(Bw16Spi::kSckHz));

    const BaseType_t rc =
        xTaskCreate(&Bw16Link::task_entry, "netlink", 1024, &link, tskIDLE_PRIORITY + 3, nullptr);
    if (rc != pdPASS) printf("[bw16] netlink task create failed\n");
}
