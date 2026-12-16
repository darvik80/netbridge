#include "net/net_link.h"

#include <cstring>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace net {

namespace {

constexpr const char* kTag = "netlink";
constexpr int kPeerLogTextMax = 120;

uint32_t ticks() noexcept
{
    return static_cast<uint32_t>(esp_timer_get_time() / 1000);
}

void sleep_ms(uint32_t ms) noexcept
{
    const TickType_t tick = pdMS_TO_TICKS(ms);
    vTaskDelay(tick ? tick : 1);
}

bool peer_link_matches(uint16_t features) noexcept
{
    return ((features & netlink::kFeatureSpi) != 0) == (NETLINK_TRANSPORT_SPI != 0);
}

} // namespace

void NetLink::init(DataSink sink, void* sink_ctx) noexcept
{
    sink_ = sink;
    sink_ctx_ = sink_ctx;

    decoder_.set_handler(&NetLink::on_frame, this);
    decoder_.reset();
    resp_cap_ = sizeof resp_buf_;

    if (!phy_.init(netlink::kDefaultBaud)) {
        ESP_LOGE(kTag, "cannot start the %s transport", transport_name());
    }
    phy_.flush_rx();

    last_rx_ms_ = ticks();
    last_hello_ms_ = 0;   // send the first HELLO on the first tick()
}

void NetLink::poll() noexcept
{
    // Cap work per call so a flooded SPI RX ring (READY stuck / master probing
    // hard) cannot starve IDLE and trip the task WDT before vTaskDelay.
    constexpr size_t kBudget = 2048;
    size_t spent = 0;
    for (;;) {
        uint8_t buf[256];
        const size_t n = phy_.read(buf, sizeof buf);
        if (n == 0) break;
        decoder_.feed(buf, n);
        spent += n;
        if (spent >= kBudget) break;
    }

    // A burst of bad frames must not turn into a burst of blocking log writes
    // that causes even more of them.
    const uint32_t ce = decoder_.crc_errors();
    const uint32_t ov = decoder_.oversize();
    if (ce != crc_errors_ || ov != oversize_) {
        const uint32_t now = ticks();
        if (now - last_err_log_ms_ >= kErrLogPeriodMs) {
            last_err_log_ms_ = now;
            if (ce != crc_errors_) {
                ESP_LOGW(kTag, "%lu bad frames (total %lu)",
                         static_cast<unsigned long>(ce - crc_errors_),
                         static_cast<unsigned long>(ce));
            }
            if (ov != oversize_) {
                ESP_LOGW(kTag, "%lu oversize frames",
                         static_cast<unsigned long>(ov - oversize_));
            }
            crc_errors_ = ce;
            oversize_ = ov;
        }
    }
}

void NetLink::tick(uint32_t now_ms) noexcept
{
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

void NetLink::link_lost() noexcept
{
    ESP_LOGW(kTag, "peer silent for %lu ms", static_cast<unsigned long>(kSilenceMs));
    ready_ = false;
    resp_pending_ = false;
    tx_credit_ = netlink::kRxWindowBytes;
    rx_outstanding_ = netlink::kRxWindowBytes;
    last_hello_ms_ = 0;
    last_window_ms_ = 0;
    if (Phy::kRateSwitchable && phy_.baud() != netlink::kDefaultBaud) {
        phy_.flush_rx();
        phy_.set_baud(netlink::kDefaultBaud);
    }
    if (wifi_cb_) wifi_cb_(false, wifi_cb_ctx_);
}

bool NetLink::wait_ready(uint32_t timeout_ms) noexcept
{
    const uint32_t start = ticks();
    while (!ready_) {
        poll();
        if (ticks() - start >= timeout_ms) return false;
        sleep_ms(5);
    }
    return true;
}

bool NetLink::send_frame(netlink::FrameType type, netlink::Chan chan, uint8_t flags,
                         uint16_t req_id, const uint8_t* payload, uint16_t len) noexcept
{
    if (len > netlink::kMaxPayload) return false;
    const size_t n = netlink::encode_frame(type, static_cast<uint8_t>(chan), flags, req_id,
                                           payload, len, tx_buf_, sizeof tx_buf_);
    if (n == 0) return false;
    if (!phy_.write(tx_buf_, n)) return false;
    ++tx_frames_;
    return true;
}

void NetLink::send_hello() noexcept
{
    last_hello_ms_ = ticks();

    netlink::Hello hello{};
    hello.version = netlink::kVersion;
    hello.max_frame = netlink::kDefaultMaxFrame;
    hello.features = kFeatures;
    send_frame(netlink::FrameType::Hello, netlink::Chan::Control, 0, 0,
               reinterpret_cast<const uint8_t*>(&hello), sizeof hello);
}

void NetLink::send_window(uint16_t bytes) noexcept
{
    uint8_t p[2];
    netlink::put_u16(p, bytes);
    send_frame(netlink::FrameType::Window, netlink::Chan::Control, 0, 0, p, sizeof p);
}

void NetLink::send_pong(uint16_t req_id, const uint8_t* payload, uint16_t len) noexcept
{
    send_frame(netlink::FrameType::Pong, netlink::Chan::Control, 0, req_id, payload, len);
}

void NetLink::on_frame(const netlink::FrameView& f, void* ctx) noexcept
{
    static_cast<NetLink*>(ctx)->handle_frame(f);
}

void NetLink::handle_frame(const netlink::FrameView& f) noexcept
{
    last_rx_ms_ = ticks();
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
        ESP_LOGW(kTag, "peer requested reset");
        ready_ = false;
        resp_pending_ = false;
        phy_.flush_rx();
        if (Phy::kRateSwitchable) phy_.set_baud(netlink::kDefaultBaud);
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

void NetLink::handle_hello(const uint8_t* p, uint16_t len) noexcept
{
    if (len < sizeof(netlink::Hello)) return;
    netlink::Hello hello{};
    std::memcpy(&hello, p, sizeof hello);
    if (hello.version != netlink::kVersion) {
        ESP_LOGW(kTag, "peer version %u, expected %u",
                 static_cast<unsigned>(hello.version), static_cast<unsigned>(netlink::kVersion));
        return;
    }
    if (!peer_link_matches(hello.features) && !peer_mismatch_logged_) {
        peer_mismatch_logged_ = 1;
        ESP_LOGW(kTag, "peer runs the other physical link, this build uses %s", transport_name());
    }

    // SPI BW16 initiates HELLO; feature bits live on that frame (no HELLO_ACK
    // from the peer on this path). Capture them the same way as handle_hello_ack.
    peer_features_ = hello.features;

    netlink::HelloAck ack{};
    ack.version    = netlink::kVersion;
    ack.max_frame  = netlink::kDefaultMaxFrame;
    ack.features   = kFeatures;
    ack.fw_major   = 0;
    ack.fw_minor   = 1;
    ack.fw_patch   = 0;
    ack.reset_reason = 0xFF;
    ack.needs_provisioning = 0;
    send_frame(netlink::FrameType::HelloAck, netlink::Chan::Control, 0, 0,
               reinterpret_cast<const uint8_t*>(&ack), sizeof ack);

    if (!ready_) {
        ready_ = true;
        last_ping_ms_ = ticks();
        rx_outstanding_ = netlink::kRxWindowBytes;
        send_window(rx_outstanding_);
        ESP_LOGI(kTag, "bridge ready (peer-initiated hello) features=0x%04x",
                 static_cast<unsigned>(peer_features_));
    } else {
        // A second HELLO under a live link means the peer rebooted faster than
        // the silence timer and lost its RAM state with it.
        peer_restarted_ = 1;
    }
}

void NetLink::handle_hello_ack(const uint8_t* p, uint16_t len) noexcept
{
    if (len < sizeof(netlink::HelloAck)) return;
    netlink::HelloAck ack{};
    std::memcpy(&ack, p, sizeof ack);
    if (ack.version != netlink::kVersion) {
        ESP_LOGW(kTag, "HELLO_ACK version %u", static_cast<unsigned>(ack.version));
        return;
    }
    if (!peer_link_matches(ack.features) && !peer_mismatch_logged_) {
        peer_mismatch_logged_ = 1;
        ESP_LOGW(kTag, "bridge runs the other physical link, this build uses %s",
                 transport_name());
    }

    peer_version_ = (static_cast<uint32_t>(ack.fw_major) << 16) |
                    (static_cast<uint32_t>(ack.fw_minor) << 8) |
                    ack.fw_patch;
    peer_features_ = ack.features;
    needs_provisioning_ = ack.needs_provisioning;

    if (!ready_) {
        ready_ = true;
        last_ping_ms_ = ticks();
        last_window_ms_ = last_ping_ms_;
        rx_outstanding_ = netlink::kRxWindowBytes;
        send_window(rx_outstanding_);
        ESP_LOGI(kTag, "bridge fw %u.%u.%u, ready",
                 static_cast<unsigned>(ack.fw_major), static_cast<unsigned>(ack.fw_minor),
                 static_cast<unsigned>(ack.fw_patch));
    }
}

void NetLink::handle_control(const netlink::FrameView& f) noexcept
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
                uint8_t n = up.ssid_len > sizeof wifi_up_.ssid ? sizeof wifi_up_.ssid : up.ssid_len;
                std::memcpy(wifi_up_.ssid, up.ssid, n);
                wifi_up_.ssid[n] = '\0';
                wifi_up_.rssi = up.rssi;
                wifi_up_.channel = up.channel;
                std::memcpy(wifi_up_.bssid, up.bssid, sizeof wifi_up_.bssid);
                std::memcpy(wifi_up_.sta_mac, up.sta_mac, sizeof wifi_up_.sta_mac);
                ESP_LOGI(kTag, "wifi up: %s ch %u rssi %d dBm", wifi_up_.ssid,
                         static_cast<unsigned>(wifi_up_.channel),
                         static_cast<int>(wifi_up_.rssi));
                if (wifi_cb_) wifi_cb_(true, wifi_cb_ctx_);
            }
            break;
        case netlink::Evt::Down:
            ESP_LOGW(kTag, "wifi down (reason %u)",
                     f.len >= 2 ? static_cast<unsigned>(f.payload[1]) : 0u);
            if (wifi_cb_) wifi_cb_(false, wifi_cb_ctx_);
            break;
        case netlink::Evt::LogDrop:
            if (f.len >= 3) {
                ESP_LOGW(kTag, "bridge dropped %u log lines",
                         static_cast<unsigned>(netlink::get_u16(f.payload + 1)));
            }
            break;
        case netlink::Evt::BleConnected:
            if (f.len >= 1 + sizeof(netlink::EvtBleConnected) && ble_cb_) {
                netlink::EvtBleConnected c{};
                std::memcpy(&c, f.payload + 1, sizeof c);
                BleEvt ev{};
                ev.kind = BleEvtKind::Connected;
                ev.addr_type = c.addr_type;
                std::memcpy(ev.addr, c.addr, 6);
                ble_cb_(ev, ble_cb_ctx_);
            }
            break;
        case netlink::Evt::BleDisconnected:
            if (ble_cb_) {
                BleEvt ev{};
                ev.kind = BleEvtKind::Disconnected;
                ev.reason = f.len >= 2 ? f.payload[1] : 0;
                ble_cb_(ev, ble_cb_ctx_);
            }
            break;
        case netlink::Evt::BleWrite:
            if (f.len >= 3 && ble_cb_) {
                BleEvt ev{};
                ev.kind = BleEvtKind::Write;
                ev.handle = netlink::get_u16(f.payload + 1);
                ev.data_len = static_cast<uint16_t>(f.len - 3);
                ev.data = f.payload + 3;
                ble_cb_(ev, ble_cb_ctx_);
            }
            break;
        case netlink::Evt::BleCccd:
            if (f.len >= 5 && ble_cb_) {
                BleEvt ev{};
                ev.kind = BleEvtKind::Cccd;
                ev.handle = netlink::get_u16(f.payload + 1);
                ev.cccd = netlink::get_u16(f.payload + 3);
                ble_cb_(ev, ble_cb_ctx_);
            }
            break;
        }
        break;

    case netlink::FrameType::Log:
        if (f.len >= 1) {
            uint32_t n = f.len - 1u;
            if (n > kPeerLogTextMax) n = kPeerLogTextMax;
            char text[kPeerLogTextMax + 1];
            std::memcpy(text, f.payload + 1, n);
            text[n] = '\0';
            if (f.payload[0] <= 1) {
                ESP_LOGW("bridge", "%s", text);
            } else {
                ESP_LOGI("bridge", "%s", text);
            }
        }
        break;

    default:
        break;
    }
}

bool NetLink::wait_tx_credit(uint16_t bytes) noexcept
{
    const uint32_t start = ticks();
    while (tx_credit_ < bytes) {
        if (!ready_) return false;
        poll();
        if (ticks() - start >= 500u) return false;
        sleep_ms(2);
    }
    return true;
}

bool NetLink::send_data(const uint8_t* frame, uint32_t len) noexcept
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

netlink::Status NetLink::request(netlink::CtrlOp op, const uint8_t* payload, uint16_t len) noexcept
{
    return request_frame(netlink::FrameType::Req, static_cast<uint8_t>(op), payload, len);
}

netlink::Status NetLink::request_frame(netlink::FrameType type, uint8_t op,
                                       const uint8_t* payload, uint16_t len) noexcept
{
    if (!ready_) return netlink::Status::NoLink;
    if (len > sizeof resp_buf_) return netlink::Status::Invalid;

    uint8_t body[280];
    if (static_cast<size_t>(len) + 1u > sizeof body) return netlink::Status::Invalid;
    body[0] = op;
    if (len > 0 && payload) std::memcpy(body + 1, payload, len);

    const uint16_t req_id = next_req_id_++;
    if (next_req_id_ == 0) next_req_id_ = 1;

    resp_pending_ = true;
    pending_req_id_ = req_id;
    resp_len_ = 0;
    resp_status_ = netlink::Status::Timeout;

    if (!send_frame(type, netlink::Chan::Control, 0, req_id,
                    body, static_cast<uint16_t>(len + 1u))) {
        resp_pending_ = false;
        return netlink::Status::NoLink;
    }

    const uint32_t start = ticks();
    while (resp_pending_) {
        poll();
        if (ticks() - start >= 3000u) {
            resp_pending_ = false;
            return netlink::Status::Timeout;
        }
        sleep_ms(2);
    }
    return resp_status_;
}

netlink::Status NetLink::wifi_config(const char* ssid, const char* pass, bool save) noexcept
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

    return request(netlink::CtrlOp::WifiConfig, body,
                   static_cast<uint16_t>(3 + ssid_len + pass_len));
}

netlink::Status NetLink::wifi_connect() noexcept
{
    return request(netlink::CtrlOp::WifiConnect, nullptr, 0);
}

netlink::Status NetLink::wifi_disconnect() noexcept
{
    return request(netlink::CtrlOp::WifiDisconnect, nullptr, 0);
}

netlink::Status NetLink::ble_enable() noexcept
{
    if (!peer_has_ble()) return netlink::Status::Unsupported;
    return request(netlink::CtrlOp::BleEnable, nullptr, 0);
}

netlink::Status NetLink::ble_disable() noexcept
{
    if (!peer_has_ble()) return netlink::Status::Unsupported;
    return request(netlink::CtrlOp::BleDisable, nullptr, 0);
}

netlink::Status NetLink::ble_adv_start(const char* name, uint8_t flags) noexcept
{
    if (!peer_has_ble()) return netlink::Status::Unsupported;
    const size_t name_len = name ? std::strlen(name) : 0u;
    if (name_len > 20) return netlink::Status::Invalid;
    uint8_t body[22];
    body[0] = static_cast<uint8_t>(name_len);
    if (name_len > 0) std::memcpy(body + 1, name, name_len);
    body[1 + name_len] = flags;
    return request(netlink::CtrlOp::BleAdvStart, body,
                   static_cast<uint16_t>(2 + name_len));
}

netlink::Status NetLink::ble_adv_stop() noexcept
{
    if (!peer_has_ble()) return netlink::Status::Unsupported;
    return request(netlink::CtrlOp::BleAdvStop, nullptr, 0);
}

netlink::Status NetLink::ble_gatt_clear() noexcept
{
    if (!peer_has_ble()) return netlink::Status::Unsupported;
    return request(netlink::CtrlOp::BleGattClear, nullptr, 0);
}

netlink::Status NetLink::ble_gatt_add_service(const uint8_t* uuid, uint8_t uuid_len) noexcept
{
    if (!peer_has_ble()) return netlink::Status::Unsupported;
    if (!uuid || (uuid_len != netlink::kBleUuid16 && uuid_len != netlink::kBleUuid128)) {
        return netlink::Status::Invalid;
    }
    uint8_t body[17];
    body[0] = uuid_len;
    std::memcpy(body + 1, uuid, uuid_len);
    return request(netlink::CtrlOp::BleGattAddService, body,
                   static_cast<uint16_t>(1 + uuid_len));
}

netlink::Status NetLink::ble_gatt_add_char(const uint8_t* uuid, uint8_t uuid_len, uint8_t props,
                                           uint16_t max_len, uint16_t& handle_out) noexcept
{
    handle_out = 0;
    if (!peer_has_ble()) return netlink::Status::Unsupported;
    if (!uuid || (uuid_len != netlink::kBleUuid16 && uuid_len != netlink::kBleUuid128)) {
        return netlink::Status::Invalid;
    }
    uint8_t body[20];
    body[0] = uuid_len;
    std::memcpy(body + 1, uuid, uuid_len);
    body[1 + uuid_len] = props;
    netlink::put_u16(body + 2 + uuid_len, max_len);
    resp_cap_ = 2;
    // uuid_len u8 + uuid + props u8 + max_len u16
    const netlink::Status st =
        request(netlink::CtrlOp::BleGattAddChar, body,
                static_cast<uint16_t>(4 + uuid_len));
    if (st == netlink::Status::Ok && resp_len_ >= 2) {
        handle_out = netlink::get_u16(resp_buf_);
    }
    resp_cap_ = sizeof resp_buf_;
    return st;
}

netlink::Status NetLink::ble_gatt_set_value(uint16_t handle, const uint8_t* data,
                                            uint16_t len) noexcept
{
    if (!peer_has_ble()) return netlink::Status::Unsupported;
    if (len > 244) return netlink::Status::Invalid;
    uint8_t body[246];
    netlink::put_u16(body, handle);
    if (len > 0 && data) std::memcpy(body + 2, data, len);
    return request(netlink::CtrlOp::BleGattSetValue, body,
                   static_cast<uint16_t>(2 + len));
}

netlink::Status NetLink::ble_notify(uint16_t handle, const uint8_t* data, uint16_t len) noexcept
{
    if (!peer_has_ble()) return netlink::Status::Unsupported;
    if (len > 244) return netlink::Status::Invalid;
    uint8_t body[246];
    netlink::put_u16(body, handle);
    if (len > 0 && data) std::memcpy(body + 2, data, len);
    return request(netlink::CtrlOp::BleNotify, body, static_cast<uint16_t>(2 + len));
}

netlink::Status NetLink::ble_disconnect() noexcept
{
    if (!peer_has_ble()) return netlink::Status::Unsupported;
    return request(netlink::CtrlOp::BleDisconnect, nullptr, 0);
}

netlink::Status NetLink::ble_status(netlink::BleStatusReply& out) noexcept
{
    if (!peer_has_ble()) return netlink::Status::Unsupported;
    resp_cap_ = sizeof out;
    const netlink::Status st = request(netlink::CtrlOp::BleStatus, nullptr, 0);
    if (st == netlink::Status::Ok && resp_len_ == sizeof out) {
        std::memcpy(&out, resp_buf_, sizeof out);
    }
    resp_cap_ = sizeof resp_buf_;
    return st;
}

netlink::Status NetLink::stats(netlink::LinkStats& out) noexcept
{
    resp_cap_ = sizeof out;
    const netlink::Status st = request(netlink::CtrlOp::Stats, nullptr, 0);
    if (st == netlink::Status::Ok && resp_len_ == sizeof out) {
        std::memcpy(&out, resp_buf_, sizeof out);
    }
    resp_cap_ = sizeof resp_buf_;
    return st;
}

netlink::Status NetLink::ota_begin(uint32_t size, const uint8_t* sha256) noexcept
{
    netlink::OtaBegin begin{};
    begin.size = size;
    std::memcpy(begin.sha256, sha256, sizeof begin.sha256);
    return request(netlink::CtrlOp::OtaBegin,
                   reinterpret_cast<const uint8_t*>(&begin), sizeof begin);
}

bool NetLink::ota_write(const uint8_t* data, uint16_t len) noexcept
{
    return send_data(data, len);
}

netlink::Status NetLink::ota_end() noexcept
{
    return request(netlink::CtrlOp::OtaEnd, nullptr, 0);
}

netlink::Status NetLink::ota_abort() noexcept
{
    return request(netlink::CtrlOp::OtaAbort, nullptr, 0);
}

bool NetLink::upgrade_baud() noexcept
{
    if constexpr (!Phy::kRateSwitchable) return false;
    if (!ready_) return false;
    if ((peer_features_ & netlink::kFeatureBaud) == 0) return false;

    for (uint8_t i = baud_next_; i < netlink::kBaudLadderCount; ++i) {
        const uint32_t rate = netlink::kBaudLadder[i];

        switch (switch_baud(rate, kHandshakeMs)) {
        case BaudSwitch::Refused:
            // The peer stayed on the current rate: skip this tier and try the
            // next one, unless the request itself never came back.
            ESP_LOGW(kTag, "peer refused %lu baud", static_cast<unsigned long>(rate));
            baud_next_ = static_cast<uint8_t>(i + 1);
            if (ready_) continue;
            if (!recover_default()) {
                ESP_LOGW(kTag, "link lost while recovering to %lu",
                         static_cast<unsigned long>(netlink::kDefaultBaud));
                return false;
            }
            continue;
        case BaudSwitch::Ready:
            if (probe_rate(rate)) {
                baud_next_ = i;
                ESP_LOGI(kTag, "%lu baud verified", static_cast<unsigned long>(rate));
                return true;
            }
            ESP_LOGW(kTag, "%lu baud failed the integrity probe",
                     static_cast<unsigned long>(rate));
            break;
        case BaudSwitch::Lost:
            ESP_LOGW(kTag, "%lu baud handshake failed", static_cast<unsigned long>(rate));
            break;
        }

        // This tier is out for the rest of the boot; the next attempt starts lower.
        baud_next_ = static_cast<uint8_t>(i + 1);
        if (!recover_default()) {
            ESP_LOGW(kTag, "link lost while recovering to %lu",
                     static_cast<unsigned long>(netlink::kDefaultBaud));
            return false;
        }
    }
    return false;
}

void NetLink::demote_baud() noexcept
{
    if constexpr (!Phy::kRateSwitchable) return;
    if (baud_next_ < netlink::kBaudLadderCount) ++baud_next_;
    if (!ready_) return;   // silence handling already parked the UART on the default rate

    ready_ = false;
    resp_pending_ = false;
    phy_.flush_rx();
    phy_.set_baud(netlink::kDefaultBaud);
    last_hello_ms_ = 0;
}

NetLink::BaudSwitch NetLink::switch_baud(uint32_t rate, uint32_t handshake_ms) noexcept
{
    uint8_t req[4];
    netlink::put_u32(req, rate);
    if (request_frame(netlink::FrameType::Baud, 0, req, sizeof req) != netlink::Status::Ok)
        return BaudSwitch::Refused;

    // The bridge has fully transmitted its Resp before switching (blocking TX),
    // so both sides change the divisor now and meet again in a fresh handshake.
    sleep_ms(10);
    ready_ = false;
    resp_pending_ = false;
    phy_.flush_rx();
    phy_.set_baud(rate);
    last_hello_ms_ = 0;
    return wait_ready(handshake_ms) ? BaudSwitch::Ready : BaudSwitch::Lost;
}

bool NetLink::probe_rate(uint32_t rate) noexcept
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
        const uint32_t slot = ticks();
        while (ticks() - slot < 15u) {
            poll();
            sleep_ms(1);
        }
    }

    const uint32_t tail = ticks();
    while (ticks() - tail < 300u && (pongs_ - pongs0) < sent) {
        poll();
        sleep_ms(2);
    }

    const uint32_t acked     = pongs_ - pongs0;
    const uint32_t crc_delta = crc_errors_ - crc0;
    const bool quiet  = crc_errors_ == crc0 && oversize_ == over0;
    const bool enough = sent >= static_cast<uint8_t>(kFrames * 3u / 4u) &&
                        acked * 10u >= static_cast<uint32_t>(sent) * 9u;
    if (!ready_ || !quiet || !enough) {
        ESP_LOGW(kTag, "%lu baud probe: %lu/%u pongs, %lu crc, %s",
                 static_cast<unsigned long>(rate), static_cast<unsigned long>(acked),
                 static_cast<unsigned>(sent), static_cast<unsigned long>(crc_delta),
                 quiet ? "quiet" : "noisy");
    }
    return ready_ && quiet && enough;
}

bool NetLink::recover_default() noexcept
{
    ready_ = false;
    resp_pending_ = false;
    phy_.flush_rx();
    phy_.set_baud(netlink::kDefaultBaud);
    last_hello_ms_ = 0;
    // The peer still sits on the failed rate and hears only noise here; its own
    // timers (handshake grace or silence) bring it back to the default rate.
    return wait_ready(kRecoverMs);
}

} // namespace net
