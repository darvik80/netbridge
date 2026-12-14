#include "net/link_engine.h"

#include <chrono>
#include <cstring>
#include <thread>

#include <time.h>

#include "net/log.h"

namespace netbridge {
namespace {

uint32_t clock_ms() noexcept
{
    struct timespec ts {};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint32_t>(static_cast<uint64_t>(ts.tv_sec) * 1000u +
                                 static_cast<uint64_t>(ts.tv_nsec) / 1000000u);
}

void sleep_ms(unsigned ms) noexcept
{
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

void wipe(void* p, size_t n) noexcept
{
    volatile uint8_t* b = static_cast<volatile uint8_t*>(p);
    while (n-- > 0) *b++ = 0;
}

} // namespace

LinkEngine::LinkEngine(Transport& phy) noexcept : phy_(phy)
{
    features_ = static_cast<uint16_t>(netlink::kFeatureLog | netlink::kFeatureStats);
    if (phy_.rate_switchable()) features_ |= netlink::kFeatureBaud;
    if (phy_.spi_link()) features_ |= netlink::kFeatureSpi;
}

void LinkEngine::init(uint32_t now_ms, DataSink sink, void* sink_ctx) noexcept
{
    sink_ = sink;
    sink_ctx_ = sink_ctx;
    now_ms_ = now_ms;

    decoder_.set_handler(&LinkEngine::on_frame, this);
    decoder_.reset();
    resp_cap_ = sizeof resp_buf_;
    phy_.flush_rx();

    ready_ = false;
    peer_features_ = 0;
    peer_mismatch_logged_ = 0;
    last_rx_ms_ = now_ms;
    last_hello_ms_ = now_ms - kHelloPeriodMs;   // first tick() sends HELLO
}

bool LinkEngine::poll() noexcept
{
    phy_.poll_rx();

    for (;;) {
        uint8_t buf[128];
        size_t n = 0;
        uint8_t b = 0;
        while (n < sizeof buf && phy_.getc(b)) {
            buf[n++] = b;
        }
        if (n == 0) break;
        decoder_.feed(buf, n);
    }

    const uint32_t ce = decoder_.crc_errors();
    const uint32_t ov = decoder_.oversize();
    if ((ce != crc_errors_ || ov != oversize_) &&
        now_ms_ - last_err_log_ms_ >= kErrLogPeriodMs) {
        last_err_log_ms_ = now_ms_;
        if (ce != crc_errors_) {
            NB_LOGW("netlink: %u bad frames (total %u)",
                    static_cast<unsigned>(ce - crc_errors_), static_cast<unsigned>(ce));
        }
        if (ov != oversize_) {
            NB_LOGW("netlink: %u oversize frames",
                    static_cast<unsigned>(ov - oversize_));
        }
        crc_errors_ = ce;
        oversize_ = ov;
    }

    return phy_.healthy();
}

void LinkEngine::tick(uint32_t now_ms) noexcept
{
    now_ms_ = now_ms;

    if (ready_) {
        if (now_ms - last_rx_ms_ >= kSilenceMs) {
            link_lost();
            return;
        }
        if (now_ms - last_ping_ms_ >= kPingPeriodMs) {
            last_ping_ms_ = now_ms;
            uint8_t token[4];
            netlink::put_u32(token, now_ms);
            send_frame(netlink::FrameType::Ping, netlink::Chan::Control, 0, 0, token, 4);
        }
        if (now_ms - last_window_ms_ >= kWindowRefreshMs) {
            last_window_ms_ = now_ms;
            rx_outstanding_ = netlink::kRxWindowBytes;
            send_window(rx_outstanding_);
        }
        return;
    }

    if (now_ms - last_hello_ms_ >= kHelloPeriodMs) {
        send_hello();
    }
}

bool LinkEngine::wait_ready(uint32_t timeout_ms) noexcept
{
    const uint32_t start = clock_ms();
    while (!ready_) {
        now_ms_ = clock_ms();
        if (!poll()) return false;
        if (clock_ms() - start >= timeout_ms) return false;
        sleep_ms(5);
    }
    return true;
}

bool LinkEngine::pop_peer_log(uint8_t& level, char* dst, uint32_t cap, uint32_t& len) noexcept
{
    if (peer_log_tail_ == peer_log_head_ || !dst) return false;
    const PeerLogLine& line = peer_logs_[peer_log_tail_ % kPeerLogSlots];
    len   = line.len < cap ? line.len : cap;
    level = line.level;
    std::memcpy(dst, line.text, len);
    ++peer_log_tail_;
    return true;
}

void LinkEngine::link_lost() noexcept
{
    NB_LOGW("netlink: peer silent for %u ms", static_cast<unsigned>(kSilenceMs));
    ready_ = false;
    resp_pending_ = false;
    tx_credit_ = netlink::kRxWindowBytes;
    rx_outstanding_ = netlink::kRxWindowBytes;
    last_hello_ms_ = 0;
    last_window_ms_ = 0;
    if (phy_.rate_switchable() && phy_.baud() != netlink::kDefaultBaud) {
        phy_.flush_rx();
        (void)phy_.set_baud(netlink::kDefaultBaud);
    }
    if (wifi_cb_) wifi_cb_(false, wifi_cb_ctx_);
}

bool LinkEngine::send_frame(netlink::FrameType type, netlink::Chan chan, uint8_t flags,
                            uint16_t req_id, const uint8_t* payload, uint16_t len) noexcept
{
    if (len > netlink::kMaxPayload) return false;
    const size_t n = netlink::encode_frame(type, static_cast<uint8_t>(chan), flags, req_id,
                                           payload, len, tx_buf_, sizeof tx_buf_);
    if (n == 0) return false;
    if (!phy_.write(tx_buf_, static_cast<uint16_t>(n))) return false;
    ++tx_frames_;
    return true;
}

void LinkEngine::send_hello() noexcept
{
    last_hello_ms_ = now_ms_;

    netlink::Hello hello{};
    hello.version = netlink::kVersion;
    hello.max_frame = netlink::kDefaultMaxFrame;
    hello.features = features_;
    send_frame(netlink::FrameType::Hello, netlink::Chan::Control, 0, 0,
               reinterpret_cast<const uint8_t*>(&hello), sizeof hello);
}

void LinkEngine::send_window(uint16_t bytes) noexcept
{
    uint8_t p[2];
    netlink::put_u16(p, bytes);
    send_frame(netlink::FrameType::Window, netlink::Chan::Control, 0, 0, p, sizeof p);
}

void LinkEngine::send_pong(uint16_t req_id, const uint8_t* payload, uint16_t len) noexcept
{
    send_frame(netlink::FrameType::Pong, netlink::Chan::Control, 0, req_id, payload, len);
}

void LinkEngine::on_frame(const netlink::FrameView& f, void* ctx) noexcept
{
    static_cast<LinkEngine*>(ctx)->handle_frame(f);
}

void LinkEngine::handle_frame(const netlink::FrameView& f) noexcept
{
    last_rx_ms_ = now_ms_;
    ++rx_frames_;

    switch (f.type) {
    case netlink::FrameType::Hello:
        handle_hello(f.payload, f.len);
        break;
    case netlink::FrameType::HelloAck:
        handle_hello_ack(f.payload, f.len);
        break;
    case netlink::FrameType::Data:
        if (f.chan == static_cast<uint8_t>(netlink::Chan::Data)) {
            rx_outstanding_ = static_cast<uint16_t>(rx_outstanding_ > f.len
                                                        ? rx_outstanding_ - f.len : 0u);
            if (rx_outstanding_ <= netlink::kRxWindowBytes / 2u) {
                rx_outstanding_ = netlink::kRxWindowBytes;
                send_window(rx_outstanding_);
            }
            if (sink_) sink_(f.payload, f.len, sink_ctx_);
        }
        break;
    case netlink::FrameType::Window:
        if (f.len >= 2) tx_credit_ = netlink::get_u16(f.payload);
        break;
    case netlink::FrameType::Ping:
        send_pong(f.req_id, f.payload, f.len);
        break;
    case netlink::FrameType::Pong:
        ++pongs_;
        break;
    case netlink::FrameType::Reset:
        NB_LOGW("netlink: peer requested reset");
        ready_ = false;
        resp_pending_ = false;
        phy_.flush_rx();
        if (phy_.rate_switchable()) (void)phy_.set_baud(netlink::kDefaultBaud);
        send_hello();
        break;
    case netlink::FrameType::Req:
    case netlink::FrameType::Resp:
    case netlink::FrameType::Evt:
    case netlink::FrameType::Log:
        handle_control(f);
        break;
    default:
        break;
    }
}

void LinkEngine::handle_hello(const uint8_t* p, uint8_t len) noexcept
{
    if (len < sizeof(netlink::Hello)) return;
    netlink::Hello hello{};
    std::memcpy(&hello, p, sizeof hello);
    if (hello.version != netlink::kVersion) {
        NB_LOGW("netlink: peer version %u, expected %u",
                static_cast<unsigned>(hello.version),
                static_cast<unsigned>(netlink::kVersion));
        return;
    }
    if (((hello.features & netlink::kFeatureSpi) != 0) != phy_.spi_link() &&
        !peer_mismatch_logged_) {
        peer_mismatch_logged_ = 1;
        NB_LOGW("netlink: peer is built for the other physical link, this build uses %s",
                phy_.name());
    }

    netlink::HelloAck ack{};
    ack.version    = netlink::kVersion;
    ack.max_frame  = netlink::kDefaultMaxFrame;
    ack.features   = features_;
    ack.fw_major   = 0;
    ack.fw_minor   = 2;
    ack.fw_patch   = 0;
    ack.reset_reason = 0xFF;
    ack.needs_provisioning = 0;
    send_frame(netlink::FrameType::HelloAck, netlink::Chan::Control, 0, 0,
               reinterpret_cast<const uint8_t*>(&ack), sizeof ack);

    if (!ready_) {
        ready_ = true;
        last_ping_ms_ = now_ms_;
        last_window_ms_ = now_ms_;
        rx_outstanding_ = netlink::kRxWindowBytes;
        send_window(rx_outstanding_);
        NB_LOGI("netlink: peer ready (peer-initiated hello) over %s", phy_.name());
    } else {
        peer_restarted_ = 1;
    }
}

void LinkEngine::handle_hello_ack(const uint8_t* p, uint8_t len) noexcept
{
    if (len < sizeof(netlink::HelloAck)) return;
    netlink::HelloAck ack{};
    std::memcpy(&ack, p, sizeof ack);
    if (ack.version != netlink::kVersion) {
        NB_LOGW("netlink: HELLO_ACK version %u", static_cast<unsigned>(ack.version));
        return;
    }
    if (((ack.features & netlink::kFeatureSpi) != 0) != phy_.spi_link() &&
        !peer_mismatch_logged_) {
        peer_mismatch_logged_ = 1;
        NB_LOGW("netlink: bridge is built for the other physical link, this build uses %s",
                phy_.name());
    }

    peer_version_ = (static_cast<uint32_t>(ack.fw_major) << 16) |
                    (static_cast<uint32_t>(ack.fw_minor) << 8) |
                    ack.fw_patch;
    peer_features_ = ack.features;
    needs_provisioning_ = ack.needs_provisioning;

    if (!ready_) {
        ready_ = true;
        last_ping_ms_ = now_ms_;
        last_window_ms_ = last_ping_ms_;
        rx_outstanding_ = netlink::kRxWindowBytes;
        send_window(rx_outstanding_);
        NB_LOGI("netlink: bridge fw %u.%u.%u, peer ready over %s",
                static_cast<unsigned>(ack.fw_major), static_cast<unsigned>(ack.fw_minor),
                static_cast<unsigned>(ack.fw_patch), phy_.name());
    }
}

void LinkEngine::handle_control(const netlink::FrameView& f) noexcept
{
    switch (f.type) {
    case netlink::FrameType::Resp:
        if (!resp_pending_ || f.req_id != pending_req_id_ || f.len < 1) return;
        resp_status_ = static_cast<netlink::Status>(f.payload[0]);
        resp_len_ = static_cast<uint16_t>(f.len - 1);
        if (resp_len_ > resp_cap_) resp_len_ = resp_cap_;
        if (resp_len_ > 0) std::memcpy(resp_buf_, f.payload + 1, resp_len_);
        resp_pending_ = false;
        break;

    case netlink::FrameType::Evt:
        if (f.len < 1) return;
        switch (static_cast<netlink::Evt>(f.payload[0])) {
        case netlink::Evt::Up:
            if (f.len >= 1 + sizeof(netlink::EvtUp)) {
                netlink::EvtUp up{};
                std::memcpy(&up, f.payload + 1, sizeof up);
                uint8_t n = up.ssid_len > sizeof wifi_up_.ssid ? sizeof wifi_up_.ssid
                                                              : up.ssid_len;
                std::memcpy(wifi_up_.ssid, up.ssid, n);
                wifi_up_.ssid[n] = '\0';
                wifi_up_.rssi = up.rssi;
                wifi_up_.channel = up.channel;
                std::memcpy(wifi_up_.bssid, up.bssid, sizeof wifi_up_.bssid);
                std::memcpy(wifi_up_.sta_mac, up.sta_mac, sizeof wifi_up_.sta_mac);
                NB_LOGI("wifi up: %s ch %u rssi %d dBm", wifi_up_.ssid,
                        static_cast<unsigned>(wifi_up_.channel),
                        static_cast<int>(wifi_up_.rssi));
                if (wifi_cb_) wifi_cb_(true, wifi_cb_ctx_);
            }
            break;
        case netlink::Evt::Down:
            NB_LOGW("wifi down (reason %u)",
                    f.len >= 2 ? static_cast<unsigned>(f.payload[1]) : 0u);
            if (wifi_cb_) wifi_cb_(false, wifi_cb_ctx_);
            break;
        case netlink::Evt::LogDrop:
            if (f.len >= 3) {
                NB_LOGW("bridge dropped %u log lines",
                        static_cast<unsigned>(netlink::get_u16(f.payload + 1)));
            }
            break;
        }
        break;

    case netlink::FrameType::Log:
        if (f.len >= 1) {
            uint32_t n = f.len - 1u;
            if (n > kPeerLogTextMax) n = kPeerLogTextMax;
            if (static_cast<uint8_t>(peer_log_head_ - peer_log_tail_) < kPeerLogSlots) {
                PeerLogLine& line = peer_logs_[peer_log_head_ % kPeerLogSlots];
                line.level = f.payload[0];
                line.len   = static_cast<uint8_t>(n);
                std::memcpy(line.text, f.payload + 1, n);
                ++peer_log_head_;
            }
        }
        break;

    default:
        break;
    }
}

bool LinkEngine::wait_tx_credit(uint16_t bytes) noexcept
{
    const uint32_t start = clock_ms();
    while (tx_credit_ < bytes) {
        if (!ready_) return false;
        now_ms_ = clock_ms();
        if (!poll()) return false;
        if (clock_ms() - start >= 500u) return false;
        sleep_ms(2);
    }
    return true;
}

bool LinkEngine::send_data(const uint8_t* frame, uint32_t len) noexcept
{
    if (!ready_ || !frame || len == 0 || len > netlink::kMaxPayload) return false;
    if (!wait_tx_credit(static_cast<uint16_t>(len))) {
        ++credit_drops_;
        return false;
    }
    tx_credit_ = static_cast<uint16_t>(tx_credit_ - len);
    if (!send_frame(netlink::FrameType::Data, netlink::Chan::Data, 0, 0,
                    frame, static_cast<uint16_t>(len))) {
        ++fifo_drops_;
        return false;
    }
    return true;
}

netlink::Status LinkEngine::request(netlink::CtrlOp op, const uint8_t* payload,
                                    uint16_t len) noexcept
{
    return request_frame(netlink::FrameType::Req, static_cast<uint8_t>(op), payload, len);
}

netlink::Status LinkEngine::request_frame(netlink::FrameType type, uint8_t op,
                                          const uint8_t* payload, uint16_t len) noexcept
{
    if (!ready_) return netlink::Status::NoLink;
    if (len > sizeof resp_buf_) return netlink::Status::Invalid;

    uint8_t body[192];
    if (static_cast<size_t>(len) + 1u > sizeof body) return netlink::Status::Invalid;
    body[0] = op;
    if (len > 0 && payload) std::memcpy(body + 1, payload, len);

    const uint16_t req_id = next_req_id_++;
    if (next_req_id_ == 0) next_req_id_ = 1;

    resp_pending_ = true;
    pending_req_id_ = req_id;
    resp_len_ = 0;
    resp_status_ = netlink::Status::Timeout;

    if (!send_frame(type, netlink::Chan::Control, 0, req_id, body,
                    static_cast<uint16_t>(len + 1u))) {
        resp_pending_ = false;
        return netlink::Status::NoLink;
    }

    const uint32_t start = clock_ms();
    while (resp_pending_) {
        now_ms_ = clock_ms();
        if (!poll()) {
            resp_pending_ = false;
            return netlink::Status::NoLink;
        }
        if (clock_ms() - start >= 3000u) {
            resp_pending_ = false;
            return netlink::Status::Timeout;
        }
        sleep_ms(2);
    }
    return resp_status_;
}

netlink::Status LinkEngine::wifi_config(const char* ssid, const char* pass,
                                        bool save) noexcept
{
    const size_t ssid_len = ssid ? std::strlen(ssid) : 0u;
    const size_t pass_len = pass ? std::strlen(pass) : 0u;
    if (ssid_len == 0 || ssid_len > 32 || pass_len > 64) return netlink::Status::Invalid;

    uint8_t body[128];
    body[0] = static_cast<uint8_t>(ssid_len);
    std::memcpy(body + 1, ssid, ssid_len);
    body[1 + ssid_len] = static_cast<uint8_t>(pass_len);
    if (pass_len > 0) std::memcpy(body + 2 + ssid_len, pass, pass_len);
    body[2 + ssid_len + pass_len] = save ? static_cast<uint8_t>(netlink::kWifiSave) : 0u;

    const netlink::Status st = request(netlink::CtrlOp::WifiConfig, body,
                                       static_cast<uint16_t>(3 + ssid_len + pass_len));
    wipe(body, sizeof body);
    return st;
}

netlink::Status LinkEngine::wifi_connect() noexcept
{
    return request(netlink::CtrlOp::WifiConnect, nullptr, 0);
}

netlink::Status LinkEngine::wifi_disconnect() noexcept
{
    return request(netlink::CtrlOp::WifiDisconnect, nullptr, 0);
}

netlink::Status LinkEngine::stats(netlink::LinkStats& out) noexcept
{
    resp_cap_ = sizeof out;
    const netlink::Status st = request(netlink::CtrlOp::Stats, nullptr, 0);
    if (st == netlink::Status::Ok && resp_len_ == sizeof out) {
        std::memcpy(&out, resp_buf_, sizeof out);
    }
    resp_cap_ = sizeof resp_buf_;
    return st;
}

bool LinkEngine::upgrade_baud() noexcept
{
    if (!phy_.rate_switchable()) return false;
    if (!ready_) return false;
    if ((peer_features_ & netlink::kFeatureBaud) == 0) return false;

    for (uint8_t i = baud_next_; i < netlink::kBaudLadderCount; ++i) {
        const uint32_t rate = netlink::kBaudLadder[i];

        switch (switch_baud(rate, kHandshakeMs)) {
        case BaudSwitch::Refused:
            // The peer stayed on the current rate: skip this tier and try the
            // next one, unless the request itself never came back.
            NB_LOGW("netlink: peer refused %u baud", static_cast<unsigned>(rate));
            baud_next_ = static_cast<uint8_t>(i + 1);
            if (ready_) continue;
            if (!recover_default()) {
                NB_LOGW("netlink: link lost while recovering to %u",
                        static_cast<unsigned>(netlink::kDefaultBaud));
                return false;
            }
            continue;
        case BaudSwitch::Ready:
            if (probe_rate(rate)) {
                baud_next_ = i;
                NB_LOGI("netlink: %u baud verified", static_cast<unsigned>(rate));
                return true;
            }
            NB_LOGW("netlink: %u baud failed the integrity probe",
                    static_cast<unsigned>(rate));
            break;
        case BaudSwitch::Lost:
            NB_LOGW("netlink: %u baud handshake failed", static_cast<unsigned>(rate));
            break;
        }

        baud_next_ = static_cast<uint8_t>(i + 1);
        if (!recover_default()) {
            NB_LOGW("netlink: link lost while recovering to %u",
                    static_cast<unsigned>(netlink::kDefaultBaud));
            return false;
        }
    }
    return false;
}

void LinkEngine::demote_baud() noexcept
{
    if (!phy_.rate_switchable()) return;
    if (baud_next_ < netlink::kBaudLadderCount) ++baud_next_;
    if (!ready_) return;   // silence handling already parked the line at the boot rate

    ready_ = false;
    resp_pending_ = false;
    phy_.flush_rx();
    (void)phy_.set_baud(netlink::kDefaultBaud);
    last_hello_ms_ = 0;
}

LinkEngine::BaudSwitch LinkEngine::switch_baud(uint32_t rate, uint32_t handshake_ms) noexcept
{
    uint8_t req[4];
    netlink::put_u32(req, rate);
    if (request_frame(netlink::FrameType::Baud, 0, req, sizeof req) != netlink::Status::Ok)
        return BaudSwitch::Refused;

    // The bridge has fully transmitted its Resp before switching (polled TX),
    // so both sides change the rate now and meet in a fresh HELLO handshake.
    sleep_ms(10);
    ready_ = false;
    resp_pending_ = false;
    phy_.flush_rx();
    if (!phy_.set_baud(rate)) {
        last_hello_ms_ = 0;
        (void)recover_default();
        return BaudSwitch::Lost;
    }
    last_hello_ms_ = 0;
    return wait_ready(handshake_ms) ? BaudSwitch::Ready : BaudSwitch::Lost;
}

bool LinkEngine::probe_rate(uint32_t rate) noexcept
{
    // A burst of large PING/PONG roundtrips: every lost or corrupted frame in
    // either direction shows up as a missing PONG, so this tests the actual
    // signal path instead of just the idle heartbeat.
    static constexpr uint16_t kPayloadBytes = 256u;
    static constexpr uint8_t  kFrames       = 64u;

    const uint32_t crc0   = crc_errors_;
    const uint32_t over0  = oversize_;
    const uint32_t pongs0 = pongs_;

    uint8_t payload[kPayloadBytes];
    for (uint16_t i = 0; i < kPayloadBytes; ++i)
        payload[i] = static_cast<uint8_t>(i * 31u + 7u);

    uint8_t sent = 0;
    for (uint8_t i = 0; i < kFrames && ready_; ++i) {
        if (send_frame(netlink::FrameType::Ping, netlink::Chan::Control, 0, i, payload,
                       kPayloadBytes))
            ++sent;
        const uint32_t slot = clock_ms();
        while (clock_ms() - slot < 15u) {
            now_ms_ = clock_ms();
            if (!poll()) return false;
            sleep_ms(1);
        }
    }

    const uint32_t tail = clock_ms();
    while (clock_ms() - tail < 300u && (pongs_ - pongs0) < sent) {
        now_ms_ = clock_ms();
        if (!poll()) return false;
        sleep_ms(2);
    }

    const uint32_t acked     = pongs_ - pongs0;
    const uint32_t crc_delta = crc_errors_ - crc0;
    const bool quiet  = crc_errors_ == crc0 && oversize_ == over0;
    const bool enough = sent >= static_cast<uint8_t>(kFrames * 3u / 4u) &&
                        acked * 10u >= static_cast<uint32_t>(sent) * 9u;
    if (!ready_ || !quiet || !enough) {
        NB_LOGW("netlink: %u baud probe: %u/%u pongs, %u crc, %s",
                static_cast<unsigned>(rate), static_cast<unsigned>(acked),
                static_cast<unsigned>(sent), static_cast<unsigned>(crc_delta),
                quiet ? "quiet" : "noisy");
    }
    return ready_ && quiet && enough;
}

bool LinkEngine::recover_default() noexcept
{
    ready_ = false;
    resp_pending_ = false;
    phy_.flush_rx();
    if (!phy_.set_baud(netlink::kDefaultBaud)) return false;
    last_hello_ms_ = 0;
    // The peer still sits on the failed rate and hears only noise here; its own
    // timers bring it back to the default rate.
    return wait_ready(kRecoverMs);
}

} // namespace netbridge
