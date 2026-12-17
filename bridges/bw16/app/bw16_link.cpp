#include "bw16_link.h"
#include "bw16_log.h"

#include <cstdarg>
#include <cstdio>
#include <cstring>

#include "task.h"

namespace {

Bw16Link* g_link = nullptr;

uint32_t now_ms() noexcept { return xTaskGetTickCount() * portTICK_PERIOD_MS; }

constexpr uint8_t kFwMajor = 0;
constexpr uint8_t kFwMinor = 3;
constexpr uint8_t kFwPatch = 0;

// A few chunks per pass keep the protocol timers running while the STM32
// backlogs several frames; the transport rings absorb the rest.
constexpr int kChunksPerPass = 8;

} // namespace

// Not declared by a public SDK header (only defined in the heap port).
extern "C" size_t xPortGetMinimumEverFreeHeapSize(void);

bool Bw16Link::init() noexcept
{
    g_link = this;
    decoder_.set_handler(&Bw16Link::on_frame, this);
    decoder_.reset();

    if (!phy_.init()) return false;

    // configSUPPORT_STATIC_ALLOCATION=0 in this FreeRTOS build: the two pool
    // index queues are the only heap users and are allocated once at boot.
    free_q_ = xQueueCreate(kPoolFrames, sizeof(uint8_t));
    ready_q_ = xQueueCreate(kPoolFrames, sizeof(uint8_t));
    if (free_q_ == nullptr || ready_q_ == nullptr) return false;
    for (uint8_t i = 0; i < kPoolFrames; ++i) xQueueSend(free_q_, &i, 0);

    if (!wifi_.init()) return false;
    if (!ble_.init()) return false;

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
        drain_wifi_rx();
        drain_ble_evt();
        const uint32_t now = now_ms();
        poll_wifi(now);
        timers(now);
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

void Bw16Link::pump() noexcept
{
    if (!hooked_ && wifi_.stack_ready()) hook_netif();

    for (int i = 0; i < kChunksPerPass; ++i) {
        const uint32_t now = now_ms();
        const bool need = phy_.pending() || phy_.ready_line();
        if (!need) {
            if (!phy_.probe_due(now)) return;
            phy_.probe_done(now);
        }

        const uint8_t* rx = nullptr;
        size_t rx_len = 0;
        if (!phy_.transfer(rx, rx_len)) return;
        if (rx_len == 0) return;
        decoder_.feed(rx, rx_len);
    }
}

void Bw16Link::hook_netif() noexcept
{
    // The AmebaD stack wires wlan0 to tcpip_input once in its init thread and
    // never touches it again, so a single hook survives every re-association.
    xnetif[0].input = &Bw16Link::s_eth_input;

    // LwIP_Init() gives wlan0 a static 192.168.1.80, and the driver RX path
    // (netif_is_valid_IP in rltk_netif_rx) silently drops every IPv4 frame
    // whose destination is not that address. A transparent bridge must not own
    // an IP: 0.0.0.0 disables the check, so all IPv4 traffic reaches the hook.
    ip4_addr_t any;
    IP4_ADDR(&any, 0, 0, 0, 0);
    netif_set_ipaddr(&xnetif[0], &any);
    netif_set_netmask(&xnetif[0], &any);
    netif_set_gw(&xnetif[0], &any);

    hooked_ = true;
    BW16_LOGI("bw16", "bridged RX on wlan0");
}

void Bw16Link::drain_wifi_rx() noexcept
{
    uint8_t idx = 0;
    while (xQueueReceive(ready_q_, &idx, 0) == pdTRUE) {
        const PoolSlot& slot = pool_[idx];
        (void)send_data(slot.data, slot.len);
        xQueueSend(free_q_, &idx, 0);
    }
}

void Bw16Link::poll_wifi(uint32_t now) noexcept
{
    if (now - last_wifi_poll_ms_ < kWifiPollMs) return;
    last_wifi_poll_ms_ = now;

    const Bw16Wifi::Snapshot s = wifi_.snapshot();
    const bool up = s.state == netlink::WifiState::Connected;
    if (up != wifi_up_) {
        wifi_up_ = up;
        wifi_reason_ = s.last_reason;
        BW16_LOGI("bw16", "wifi %s", up ? "up" : "down");
    }

    if (ready_ && wifi_reported_ != wifi_up_) {
        report_wifi(wifi_up_, wifi_reason_);
        wifi_reported_ = wifi_up_;
    }
}

void Bw16Link::timers(uint32_t now) noexcept
{
    if (ready_) {
        if (now - last_rx_ms_ >= kSilenceMs) {
            BW16_LOGW("bw16", "peer silent, dropping the link");
            reset_link();
            return;
        }
        if (now - last_ping_ms_ >= kPingPeriodMs) {
            last_ping_ms_ = now;
            last_ping_token_ = now;
            uint8_t token[4];
            netlink::put_u32(token, last_ping_token_);
            send_frame(netlink::FrameType::Ping, netlink::Chan::Control, 0, 0, token, 4);
        }
        if (now - last_window_ms_ >= kWindowRefreshMs) {
            last_window_ms_ = now;
            rx_allowance_ = netlink::kRxWindowBytes;
            send_window(rx_allowance_);
        }
        if (scan_req_id_ != 0) {
            uint16_t len = 0;
            const int r = wifi_.take_scan(scan_buf_, sizeof scan_buf_, len);
            if (r != 0) {
                reply(scan_req_id_, r > 0 ? netlink::Status::Ok : netlink::Status::Busy,
                      r > 0 ? scan_buf_ : nullptr, r > 0 ? len : 0u);
                scan_req_id_ = 0;
            }
        }
        if (ble_adv_req_id_ != 0) {
            netlink::Status st{};
            if (ble_.take_adv_result(st)) {
                reply(ble_adv_req_id_, st, nullptr, 0);
                ble_adv_req_id_ = 0;
            }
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
    case netlink::FrameType::Data:
        if (f.chan == static_cast<uint8_t>(netlink::Chan::Data)) {
            handle_bridge_data(f.payload, f.len);
        }
        break;
    case netlink::FrameType::Window:
        if (f.len >= 2) {
            tx_credit_ = netlink::get_u16(f.payload);
            ++windows_;
        }
        break;
    case netlink::FrameType::Ping:
        send_pong(f.req_id, f.payload, f.len);
        break;
    case netlink::FrameType::Pong:
        if (f.len >= 4 && netlink::get_u32(f.payload) == last_ping_token_) {
            rtt_us_ = (now_ms() - last_ping_token_) * 1000u;
        }
        break;
    case netlink::FrameType::Reset:
        reset_link();
        send_hello();
        break;
    case netlink::FrameType::Baud:
        reply(f.req_id, netlink::Status::Unsupported, nullptr, 0);
        break;
    case netlink::FrameType::Req:
        if (ready_) handle_req(f);
        break;
    default:
        break;
    }
}

void Bw16Link::handle_bridge_data(const uint8_t* p, uint16_t len) noexcept
{
    if (len == 0 || len > netlink::kMaxPayload) return;

    ++frames_;
    rx_bytes_ += len;
    rx_allowance_ = static_cast<uint16_t>(rx_allowance_ > len ? rx_allowance_ - len : 0u);
    if (rx_allowance_ <= netlink::kRxWindowBytes / 2u) {
        rx_allowance_ = netlink::kRxWindowBytes;
        send_window(rx_allowance_);
    }

    struct eth_drv_sg sg;
    sg.buf = reinterpret_cast<unsigned int>(const_cast<uint8_t*>(p));
    sg.len = len;
    const int rc = rltk_wlan_send(0, &sg, 1, len);
    if (rc != RTW_SUCCESS) ++wifi_drops_;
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
    ack.needs_provisioning = wifi_.configured() ? 0u : 1u;
    send_frame(netlink::FrameType::HelloAck, netlink::Chan::Control, 0, 0,
               reinterpret_cast<const uint8_t*>(&ack), sizeof ack);

    if (!ready_) {
        enter_ready();
    } else {
        // The STM32 rebooted without tripping the silence timer, so it knows
        // nothing about the association we already have. Re-announce it on the
        // next poll and restart the peer-scoped framing state.
        decoder_.reset();
        tx_credit_ = netlink::kRxWindowBytes;
        rx_allowance_ = netlink::kRxWindowBytes;
        scan_req_id_ = 0;
        ble_adv_req_id_ = 0;
        wifi_reported_ = !wifi_up_;
        BW16_LOGI("bw16", "peer restarted, re-announcing Wi-Fi");
    }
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
    wifi_reported_ = !wifi_up_;
    BW16_LOGI("bw16", "link ready (%s %s)", Phy::kName, Phy::kRateText);
    logf(2, "bridge ready (%s %s)", Phy::kName, Phy::kRateText);
}

void Bw16Link::reset_link() noexcept
{
    ready_ = false;
    ++resets_;
    tx_credit_ = netlink::kRxWindowBytes;
    rx_allowance_ = netlink::kRxWindowBytes;
    decoder_.reset();
    wifi_reported_ = !wifi_up_;
    last_hello_ms_ = 0;
    scan_req_id_ = 0;
    ble_adv_req_id_ = 0;
}

bool Bw16Link::send_frame(netlink::FrameType type, netlink::Chan chan, uint8_t flags,
                          uint16_t req_id, const uint8_t* payload, uint16_t len) noexcept
{
    if (len > netlink::kMaxPayload) return false;
    const size_t n = netlink::encode_frame(type, static_cast<uint8_t>(chan), flags, req_id,
                                           payload, len, tx_buf_, sizeof tx_buf_);
    if (n == 0) return false;
    return phy_.write(tx_buf_, n);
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
    ++windows_;
    send_frame(netlink::FrameType::Window, netlink::Chan::Control, 0, 0, p, sizeof p);
}

void Bw16Link::send_pong(uint16_t req_id, const uint8_t* payload, uint16_t len) noexcept
{
    send_frame(netlink::FrameType::Pong, netlink::Chan::Control, 0, req_id, payload, len);
}

void Bw16Link::reply(uint16_t req_id, netlink::Status st,
                     const uint8_t* data, uint16_t len) noexcept
{
    if (len > netlink::kMaxPayload - 1) len = netlink::kMaxPayload - 1;
    reply_buf_[0] = static_cast<uint8_t>(st);
    if (len > 0 && data != nullptr) std::memcpy(reply_buf_ + 1, data, len);
    send_frame(netlink::FrameType::Resp, netlink::Chan::Control, 0, req_id, reply_buf_,
               static_cast<uint16_t>(len + 1));
}

void Bw16Link::logf(uint8_t level, const char* fmt, ...) noexcept
{
    if (!ready_ || fmt == nullptr) return;
    char text[120];
    va_list ap;
    va_start(ap, fmt);
    const int n = std::vsnprintf(text, sizeof text, fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    const size_t len = static_cast<size_t>(n) < sizeof text ? static_cast<size_t>(n)
                                                            : sizeof text - 1u;
    uint8_t body[1 + sizeof text];
    body[0] = level;
    std::memcpy(body + 1, text, len);
    send_frame(netlink::FrameType::Log, netlink::Chan::Log, 0, 0, body,
               static_cast<uint16_t>(len + 1u));
}

void Bw16Link::report_wifi(bool up, uint8_t reason) noexcept
{
    uint8_t body[1 + sizeof(netlink::EvtUp)] = {};
    if (up) {
        const Bw16Wifi::Snapshot s = wifi_.snapshot();
        netlink::EvtUp e{};
        e.rssi    = s.rssi;
        e.channel = s.channel;
        std::memcpy(e.bssid, s.bssid, sizeof e.bssid);
        e.ssid_len = s.ssid_len;
        std::memcpy(e.ssid, s.ssid, s.ssid_len);
        std::memcpy(e.sta_mac, xnetif[0].hwaddr, sizeof e.sta_mac);
        body[0] = static_cast<uint8_t>(netlink::Evt::Up);
        std::memcpy(body + 1, &e, sizeof e);
        send_frame(netlink::FrameType::Evt, netlink::Chan::Control, 0, 0, body,
                   static_cast<uint16_t>(1 + sizeof e));
    } else {
        body[0] = static_cast<uint8_t>(netlink::Evt::Down);
        body[1] = reason;
        send_frame(netlink::FrameType::Evt, netlink::Chan::Control, 0, 0, body, 2);
    }
}

bool Bw16Link::wait_tx_credit(uint16_t bytes) noexcept
{
    const uint32_t start = now_ms();
    while (tx_credit_ < bytes) {
        if (!ready_) return false;
        pump();
        if (now_ms() - start >= 500u) return false;
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    return true;
}

bool Bw16Link::send_data(const uint8_t* data, uint16_t len) noexcept
{
    if (!ready_ || data == nullptr || len == 0 || len > netlink::kMaxPayload) return false;
    if (!wait_tx_credit(len)) return false;
    tx_credit_ = static_cast<uint16_t>(tx_credit_ - len);
    tx_bytes_ += len;
    return send_frame(netlink::FrameType::Data, netlink::Chan::Data, 0, 0, data, len);
}

void Bw16Link::handle_req(const netlink::FrameView& f) noexcept
{
    if (f.len < 1) {
        reply(f.req_id, netlink::Status::Invalid, nullptr, 0);
        return;
    }
    const auto op = static_cast<netlink::CtrlOp>(f.payload[0]);
    const uint8_t* body = f.payload + 1;
    const uint16_t blen = static_cast<uint16_t>(f.len - 1);

    switch (op) {
    case netlink::CtrlOp::WifiConfig:
        op_wifi_config(f.req_id, body, blen);
        break;
    case netlink::CtrlOp::WifiConnect:
        if (!wifi_.configured()) {
            reply(f.req_id, netlink::Status::Invalid, nullptr, 0);
        } else {
            wifi_.request_connect();
            reply(f.req_id, netlink::Status::Ok, nullptr, 0);
        }
        break;
    case netlink::CtrlOp::WifiDisconnect:
        wifi_.request_disconnect();
        reply(f.req_id, netlink::Status::Ok, nullptr, 0);
        break;
    case netlink::CtrlOp::WifiStatus:
        op_wifi_status(f.req_id);
        break;
    case netlink::CtrlOp::WifiScan:
        op_wifi_scan(f.req_id);
        break;
    case netlink::CtrlOp::Stats:
        op_stats(f.req_id);
        break;
    case netlink::CtrlOp::IfInfo:
        op_if_info(f.req_id);
        break;
    case netlink::CtrlOp::OtaBegin:
    case netlink::CtrlOp::OtaEnd:
    case netlink::CtrlOp::OtaAbort:
        // The AmebaD image format is signed and packed by Realtek's OTA
        // tooling; the bridge does not advertise kFeatureOta.
        reply(f.req_id, netlink::Status::Unsupported, nullptr, 0);
        break;
    case netlink::CtrlOp::BleEnable:
    case netlink::CtrlOp::BleDisable:
    case netlink::CtrlOp::BleAdvStart:
    case netlink::CtrlOp::BleAdvStop:
    case netlink::CtrlOp::BleGattClear:
    case netlink::CtrlOp::BleGattAddService:
    case netlink::CtrlOp::BleGattAddChar:
    case netlink::CtrlOp::BleGattSetValue:
    case netlink::CtrlOp::BleNotify:
    case netlink::CtrlOp::BleDisconnect:
    case netlink::CtrlOp::BleStatus:
        op_ble(op, f.req_id, body, blen);
        break;
    default:
        reply(f.req_id, netlink::Status::Unsupported, nullptr, 0);
        break;
    }
}

void Bw16Link::op_wifi_config(uint16_t req_id, const uint8_t* body, uint16_t len) noexcept
{
    if (len < 2) {
        reply(req_id, netlink::Status::Invalid, nullptr, 0);
        return;
    }
    const uint8_t ssid_len = body[0];
    if (ssid_len == 0 || ssid_len > 32 || len < 2u + ssid_len) {
        reply(req_id, netlink::Status::Invalid, nullptr, 0);
        return;
    }
    const uint8_t pass_len = body[1 + ssid_len];
    if (pass_len > 64 || len < 3u + ssid_len + pass_len) {
        reply(req_id, netlink::Status::Invalid, nullptr, 0);
        return;
    }

    char ssid[33];
    char pass[65];
    std::memcpy(ssid, body + 1, ssid_len);
    ssid[ssid_len] = '\0';
    if (pass_len > 0) std::memcpy(pass, body + 2 + ssid_len, pass_len);
    pass[pass_len] = '\0';

    // The save flag is ignored: the AmebaD driver always persists the last
    // successful join in its own flash partition.
    const bool ok = wifi_.configure(ssid, pass);
    reply(req_id, ok ? netlink::Status::Ok : netlink::Status::Invalid, nullptr, 0);
}

void Bw16Link::op_wifi_status(uint16_t req_id) noexcept
{
    const Bw16Wifi::Snapshot s = wifi_.snapshot();
    netlink::WifiStatusReply r{};
    r.state = static_cast<uint8_t>(s.state);
    r.rssi  = s.rssi;
    uint8_t gw[16];
    uint8_t mask[16];
    wifi_.ifinfo(r.ip, gw, mask);
    r.ssid_len = s.ssid_len;
    std::memcpy(r.ssid, s.ssid, s.ssid_len);
    std::memcpy(r.bssid, s.bssid, sizeof r.bssid);
    r.channel = s.channel;
    std::memcpy(r.sta_mac, xnetif[0].hwaddr, sizeof r.sta_mac);
    reply(req_id, netlink::Status::Ok, reinterpret_cast<const uint8_t*>(&r), sizeof r);
}

void Bw16Link::op_wifi_scan(uint16_t req_id) noexcept
{
    if (scan_req_id_ != 0) {
        reply(req_id, netlink::Status::Busy, nullptr, 0);
        return;
    }
    // The scan blocks the Wi-Fi worker for seconds; the reply is emitted from
    // timers() once take_scan() has the packed result.
    wifi_.request_scan();
    scan_req_id_ = req_id;
}

void Bw16Link::op_stats(uint16_t req_id) noexcept
{
    netlink::LinkStats st{};
    st.frames        = frames_;
    st.crc_errors    = decoder_.crc_errors();
    st.oversize      = decoder_.oversize();
    st.rx_bytes      = rx_bytes_;
    st.tx_bytes      = tx_bytes_;
    st.windows       = windows_;
    st.resets        = resets_;
    st.rtt_us        = rtt_us_;
    st.uptime_s      = now_ms() / 1000u;
    st.tx_credit     = tx_credit_;
    st.heap_free     = static_cast<uint32_t>(xPortGetFreeHeapSize());
    st.heap_min_free = static_cast<uint32_t>(xPortGetMinimumEverFreeHeapSize());
    reply(req_id, netlink::Status::Ok, reinterpret_cast<const uint8_t*>(&st), sizeof st);
}

void Bw16Link::op_if_info(uint16_t req_id) noexcept
{
    const Bw16Wifi::Snapshot s = wifi_.snapshot();
    netlink::IfInfoReply r{};
    r.state = static_cast<uint8_t>(s.state);
    wifi_.ifinfo(r.ip, r.gw, r.netmask);
    reply(req_id, netlink::Status::Ok, reinterpret_cast<const uint8_t*>(&r), sizeof r);
}

err_t Bw16Link::s_eth_input(struct pbuf* p, struct netif* netif) noexcept
{
    (void)netif;
    Bw16Link* self = g_link;
    if (self == nullptr || p == nullptr) {
        if (p != nullptr) pbuf_free(p);
        return ERR_OK;
    }

    const uint16_t len = static_cast<uint16_t>(p->tot_len);
    if (len == 0 || len > netlink::kMaxPayload) {
        pbuf_free(p);
        ++self->wifi_drops_;
        return ERR_OK;
    }

    uint8_t idx = 0;
    if (xQueueReceive(self->free_q_, &idx, 0) == pdTRUE) {
        PoolSlot& slot = self->pool_[idx];
        slot.len = len;
        (void)pbuf_copy_partial(p, slot.data, len, 0);
        if (xQueueSend(self->ready_q_, &idx, 0) != pdTRUE) {
            xQueueSend(self->free_q_, &idx, 0);
            ++self->wifi_drops_;
        }
    } else {
        ++self->wifi_drops_;
    }

    pbuf_free(p);
    return ERR_OK;
}

bool Bw16Link::parse_uuid(const uint8_t* body, uint16_t len, uint16_t& consumed,
                          const uint8_t*& uuid, uint8_t& uuid_len) noexcept
{
    consumed = 0;
    uuid = nullptr;
    uuid_len = 0;
    if (!body || len < 1) return false;
    uuid_len = body[0];
    if (uuid_len != netlink::kBleUuid16 && uuid_len != netlink::kBleUuid128) return false;
    if (len < static_cast<uint16_t>(1 + uuid_len)) return false;
    uuid = body + 1;
    consumed = static_cast<uint16_t>(1 + uuid_len);
    return true;
}

void Bw16Link::drain_ble_evt() noexcept
{
    Bw16Ble::EvtMsg msg{};
    while (ble_.take_evt(msg)) {
        uint8_t buf[8 + Bw16Ble::kMaxValue]{};
        uint16_t n = 0;
        switch (msg.type) {
        case Bw16Ble::HostEvt::Connected:
            buf[n++] = static_cast<uint8_t>(netlink::Evt::BleConnected);
            std::memcpy(buf + n, msg.addr, 6);
            n = static_cast<uint16_t>(n + 6);
            buf[n++] = msg.addr_type;
            break;
        case Bw16Ble::HostEvt::Disconnected:
            buf[n++] = static_cast<uint8_t>(netlink::Evt::BleDisconnected);
            buf[n++] = msg.data_len > 0 ? msg.data[0] : 0;
            break;
        case Bw16Ble::HostEvt::Write:
            buf[n++] = static_cast<uint8_t>(netlink::Evt::BleWrite);
            netlink::put_u16(buf + n, msg.handle);
            n = static_cast<uint16_t>(n + 2);
            if (msg.data_len > 0) {
                std::memcpy(buf + n, msg.data, msg.data_len);
                n = static_cast<uint16_t>(n + msg.data_len);
            }
            break;
        case Bw16Ble::HostEvt::Cccd:
            buf[n++] = static_cast<uint8_t>(netlink::Evt::BleCccd);
            netlink::put_u16(buf + n, msg.handle);
            n = static_cast<uint16_t>(n + 2);
            netlink::put_u16(buf + n, msg.cccd);
            n = static_cast<uint16_t>(n + 2);
            break;
        }
        if (n > 0 && ready_) {
            send_frame(netlink::FrameType::Evt, netlink::Chan::Control, 0, 0, buf, n);
        }
    }
}

void Bw16Link::op_ble(netlink::CtrlOp op, uint16_t req_id, const uint8_t* body,
                      uint16_t len) noexcept
{
    switch (op) {
    case netlink::CtrlOp::BleEnable:
        reply(req_id, ble_.enable(), nullptr, 0);
        break;
    case netlink::CtrlOp::BleDisable:
        reply(req_id, ble_.disable(), nullptr, 0);
        break;
    case netlink::CtrlOp::BleAdvStop:
        reply(req_id, ble_.adv_stop(), nullptr, 0);
        break;
    case netlink::CtrlOp::BleGattClear:
        reply(req_id, ble_.gatt_clear(), nullptr, 0);
        break;
    case netlink::CtrlOp::BleDisconnect:
        reply(req_id, ble_.disconnect(), nullptr, 0);
        break;
    case netlink::CtrlOp::BleStatus: {
        netlink::BleStatusReply st{};
        ble_.status(st);
        reply(req_id, netlink::Status::Ok, reinterpret_cast<const uint8_t*>(&st), sizeof st);
        break;
    }
    case netlink::CtrlOp::BleAdvStart: {
        if (ble_adv_req_id_ != 0) {
            reply(req_id, netlink::Status::Busy, nullptr, 0);
            break;
        }
        if (len < 1) {
            reply(req_id, netlink::Status::Invalid, nullptr, 0);
            break;
        }
        const uint8_t name_len = body[0];
        if (len < static_cast<uint16_t>(1 + name_len + 1)) {
            reply(req_id, netlink::Status::Invalid, nullptr, 0);
            break;
        }
        const uint8_t* name = body + 1;
        const uint8_t flags = body[1 + name_len];
        // Stack bring-up blocks for seconds; run on the BLE worker so the
        // netlink pump keeps answering PING (same pattern as WifiScan).
        if (!ble_.request_adv_start(name, name_len, flags)) {
            reply(req_id, netlink::Status::Busy, nullptr, 0);
            break;
        }
        ble_adv_req_id_ = req_id;
        break;
    }
    case netlink::CtrlOp::BleGattAddService: {
        const uint8_t* uuid = nullptr;
        uint8_t uuid_len = 0;
        uint16_t consumed = 0;
        if (!parse_uuid(body, len, consumed, uuid, uuid_len)) {
            reply(req_id, netlink::Status::Invalid, nullptr, 0);
            break;
        }
        reply(req_id, ble_.gatt_add_service(uuid, uuid_len), nullptr, 0);
        break;
    }
    case netlink::CtrlOp::BleGattAddChar: {
        const uint8_t* uuid = nullptr;
        uint8_t uuid_len = 0;
        uint16_t consumed = 0;
        if (!parse_uuid(body, len, consumed, uuid, uuid_len) ||
            len < static_cast<uint16_t>(consumed + 1 + 2)) {
            reply(req_id, netlink::Status::Invalid, nullptr, 0);
            break;
        }
        const uint8_t props = body[consumed];
        const uint16_t max_len = netlink::get_u16(body + consumed + 1);
        uint16_t handle = 0;
        const netlink::Status st =
            ble_.gatt_add_char(uuid, uuid_len, props, max_len, handle);
        if (st != netlink::Status::Ok) {
            reply(req_id, st, nullptr, 0);
            break;
        }
        uint8_t out[2];
        netlink::put_u16(out, handle);
        reply(req_id, netlink::Status::Ok, out, sizeof out);
        break;
    }
    case netlink::CtrlOp::BleGattSetValue: {
        if (len < 2) {
            reply(req_id, netlink::Status::Invalid, nullptr, 0);
            break;
        }
        const uint16_t handle = netlink::get_u16(body);
        reply(req_id,
              ble_.gatt_set_value(handle, body + 2, static_cast<uint16_t>(len - 2)),
              nullptr, 0);
        break;
    }
    case netlink::CtrlOp::BleNotify: {
        if (len < 2) {
            reply(req_id, netlink::Status::Invalid, nullptr, 0);
            break;
        }
        const uint16_t handle = netlink::get_u16(body);
        reply(req_id,
              ble_.notify(handle, body + 2, static_cast<uint16_t>(len - 2)),
              nullptr, 0);
        break;
    }
    default:
        reply(req_id, netlink::Status::Unsupported, nullptr, 0);
        break;
    }
}

extern "C" void bw16_app_start(void)
{
    static Bw16Link link;

    if (!link.init()) {
        BW16_LOGE("bw16", "transport/Wi-Fi init failed");
        return;
    }
    BW16_LOGI("bw16", "netlink bridge on %s, %s (ble feature)",
              Bw16Link::Phy::kName, Bw16Link::Phy::kRateText);

    const BaseType_t rc =
        xTaskCreate(&Bw16Link::task_entry, "netlink", 1536, &link, tskIDLE_PRIORITY + 3, nullptr);
    if (rc != pdPASS) {
        BW16_LOGE("bw16", "netlink task create failed");
    }
}
