#include "bridge.h"

#include <cstring>

#include "esp_err.h"
#include "esp_log.h"
#include "esp_private/wifi.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "log_forward.h"
#include "link.h"
#include "wifi_sta.h"

namespace {

constexpr const char* kTag = "netlink";
constexpr uint8_t     kFwMajor = 0;
constexpr uint8_t     kFwMinor = 2;
constexpr uint8_t     kFwPatch = 0;

Bridge* g_bridge = nullptr;

uint32_t now_ms() noexcept
{
    return static_cast<uint32_t>(esp_timer_get_time() / 1000);
}

} // namespace

void Bridge::init(WifiSta* wifi) noexcept
{
    wifi_ = wifi;
    g_bridge = this;

    uart_dec_.set_handler(&Bridge::s_on_frame, this);
    spi_dec_.set_handler(&Bridge::s_on_frame, this);
    uart_dec_.reset();
    spi_dec_.reset();

    free_q_ = xQueueCreateStatic(kPoolFrames, sizeof(uint8_t), free_q_store_, &free_q_buf_);
    ready_q_ = xQueueCreateStatic(kPoolFrames, sizeof(uint8_t), ready_q_store_, &ready_q_buf_);
    for (uint8_t i = 0; i < kPoolFrames; ++i) xQueueSend(free_q_, &i, 0);

#if NETBRIDGE_BLE
    if (!ble_.init()) {
        ESP_LOGE(kTag, "BLE init failed");
    }
#endif

    if (!spi_.init(netlink::kSpiClockHz)) {
        ESP_LOGE(kTag, "%s init failed", SpiLink::name());
    }
    if (!uart_.init(netlink::kDefaultBaud)) {
        ESP_LOGE(kTag, "%s init failed", UartLink::name());
    }

    begin_listen();
    hook_sta_rx();
    // Reclaim RX from the Wi-Fi event task as soon as STA_CONNECTED fires
    // (esp_netif registers its own cb first; we register WifiSta after it).
    wifi_->set_rx_hook(&Bridge::s_rx_hook, this);
    const uint32_t now = now_ms();
    last_rx_ms_ = now;
    last_ping_ms_ = now;
    last_wifi_poll_ms_ = now;
}

[[noreturn]] void Bridge::run() noexcept
{
    for (;;) {
        pump_links();
        drain_wifi_rx();
#if NETBRIDGE_BLE
        drain_ble_evt();
#endif

        const uint32_t now = now_ms();
        poll_wifi(now);
        timers(now);
        drain_logs();

        // UART RX and a pending Wi-Fi retry must not sit behind a sleep.
        // An idle loop still yields for 1 ms so the Wi-Fi task can run.
        const bool uart_hot = (active_ == Phy::Uart || active_ == Phy::None) && uart_.pending();
        const bool hot = wifi_hold_n_ != 0 || spi_.busy() || uart_hot;
        if (hot) taskYIELD();
        else vTaskDelay(pdMS_TO_TICKS(1));
    }
}

void Bridge::log_line(const char* text, size_t len) noexcept
{
    if (!ready_ || !text || len == 0) return;
    if (len > kLogTextMax) len = kLogTextMax;

    // ESP-IDF lines look like "I (123) tag: …" (optional ANSI). Map to netlink
    // levels: 1=debug 2=info 3=warn 4=crit — heartbeats use D and stay quiet
    // on the host when its console filter is INFO+.
    size_t i = 0;
    while (i < len) {
        if (text[i] != '\033') break;
        while (i < len && text[i] != 'm') ++i;
        if (i < len) ++i;
    }
    uint8_t level = 2;
    if (i < len) {
        switch (text[i]) {
        case 'E': case 'e': level = 4; break;
        case 'W': case 'w': level = 3; break;
        case 'I': case 'i': level = 2; break;
        case 'D': case 'd':
        case 'V': case 'v':
        case 'T': case 't': level = 1; break;
        default: break;
        }
    }

    uint8_t body[kLogTextMax + 1];
    body[0] = level;
    std::memcpy(body + 1, text, len);
    send_frame(netlink::FrameType::Log, netlink::Chan::Log, 0, 0, body,
               static_cast<uint16_t>(len + 1));
}

bool Bridge::flush_wifi_pending() noexcept
{
    while (wifi_hold_n_ != 0) {
        if (esp_wifi_internal_tx(WIFI_IF_STA, wifi_hold_[0], wifi_hold_len_[0]) != ESP_OK) return false;
        for (uint8_t i = 1; i < wifi_hold_n_; ++i) {
            std::memcpy(wifi_hold_[i - 1], wifi_hold_[i], wifi_hold_len_[i]);
            wifi_hold_len_[i - 1] = wifi_hold_len_[i];
        }
        --wifi_hold_n_;
    }
    return true;
}

bool Bridge::hold_wifi_frame(const uint8_t* p, uint16_t len) noexcept
{
    if (!p || len == 0 || len > kMaxBridgeFrame || wifi_hold_n_ >= kWifiHold) return false;
    std::memcpy(wifi_hold_[wifi_hold_n_], p, len);
    wifi_hold_len_[wifi_hold_n_] = len;
    ++wifi_hold_n_;
    return true;
}

void Bridge::pump_links() noexcept
{
    // Always drain SPI DMA completions; queueing only happens while enabled.
    spi_.poll();
    // A refused Wi-Fi frame stays in the hold queue. Keep reading SPI while
    // that queue has room: stopping the read fills the ring, the master stops
    // clocking, and TCP ACKs toward the STM32 can no longer cross the wire.
    (void)flush_wifi_pending();
    if (wifi_hold_n_ >= kWifiHold) {
        (void)flush_ack();
        service_reliable(now_ms());
        return;
    }

    const bool listen = (active_ == Phy::None);
    const bool take_spi  = listen || active_ == Phy::Spi;
    const bool take_uart = listen || active_ == Phy::Uart || uart_hold_ms_ != 0;

    if (take_spi) {
        for (;;) {
            uint8_t buf[512];
            const size_t n = spi_.read(buf, sizeof buf);
            if (n == 0) break;
            if (active_ == Phy::Uart) continue; // discard after UART lock
            feeding_ = Phy::Spi;
            spi_dec_.feed(buf, n);
        }
    } else {
        // Keep the RX ring from filling while UART is locked.
        uint8_t discard[512];
        while (spi_.read(discard, sizeof discard) > 0) {
        }
    }

    if (take_uart) {
        for (;;) {
            uint8_t buf[512];
            const size_t n = uart_.read(buf, sizeof buf);
            if (n == 0) break;
            if (active_ == Phy::Spi) continue; // discard after SPI lock
            feeding_ = Phy::Uart;
            uart_dec_.feed(buf, n);
        }
    } else {
        uint8_t discard[512];
        while (uart_.read(discard, sizeof discard) > 0) {
        }
    }
    feeding_ = Phy::None;
    // Bytes just freed ring space. Clock again in this same pass.
    spi_.poll();
    (void)flush_ack();
    service_reliable(now_ms());
}

void Bridge::drain_wifi_rx() noexcept
{
    uint8_t idx = 0;
    while (xQueueReceive(ready_q_, &idx, 0) == pdTRUE) {
        const PoolSlot& slot = pool_[idx];
        // A failed SPI write used to free the slot anyway. That dropped the
        // TCP ACK and left the STM32 send window closed until the client gave up.
        if (!send_data(slot.data, slot.len)) {
            (void)xQueueSendToFront(ready_q_, &idx, 0);
            break;
        }
        xQueueSend(free_q_, &idx, 0);
    }
}

void Bridge::poll_wifi(uint32_t now) noexcept
{
    if (now - last_wifi_poll_ms_ < 100u) return;
    last_wifi_poll_ms_ = now;

    const WifiSta::Snapshot s = wifi_->snapshot();
    const bool up = s.state == netlink::WifiState::Connected;
    if (up != wifi_up_) {
        wifi_up_ = up;
        wifi_reason_ = s.last_reason;
        if (up) hook_sta_rx();
        // Association often wins the race against the UART handshake. Publish
        // immediately when the link is already ready; do not wait for the
        // wifi_reported_ edge, which can be stuck true from enter_ready().
        if (ready_) {
            report_wifi(wifi_up_, wifi_reason_);
            wifi_reported_ = wifi_up_;
            last_wifi_evt_ms_ = now;
        }
    } else if (ready_ && wifi_reported_ != wifi_up_) {
        report_wifi(wifi_up_, wifi_reason_);
        wifi_reported_ = wifi_up_;
        last_wifi_evt_ms_ = now;
    } else if (ready_ && wifi_up_ && now - last_wifi_evt_ms_ >= 10000u) {
        // Occasional EVT_UP refresh if the first report after handshake was lost.
        // Quiet: the UART frame still goes out; skip the INFO spam that drowned BLE logs.
        report_wifi(true, wifi_reason_, /*log=*/false);
        wifi_reported_ = true;
        last_wifi_evt_ms_ = now;
    }

    if (s.configured && !up && now - last_reconnect_ms_ >= kReconnectMs) {
        last_reconnect_ms_ = now;
        wifi_->connect();
    }
}

void Bridge::timers(uint32_t now) noexcept
{
    if (ready_) {
        if (now - last_rx_ms_ >= kSilenceMs) {
            ESP_LOGW(kTag, "STM32 silent, dropping the link");
            reset_link(true);
            return;
        }
        if (now - last_ping_ms_ >= kPingPeriodMs) {
            last_ping_ms_ = now;
            last_ping_token_ = static_cast<uint32_t>(esp_timer_get_time());
            uint8_t token[4];
            netlink::put_u32(token, last_ping_token_);
            send_frame(netlink::FrameType::Ping, netlink::Chan::Control, 0, 0, token, 4);
        }
        // A full re-grant while frames are still arriving adds credit on top of
        // bytes the ring has not consumed. Refresh only after the peer has gone
        // quiet, which is when a lost Window frame would otherwise stall it.
        if (now - last_rx_ms_ >= kWindowRefreshMs &&
            now - last_window_ms_ >= kWindowRefreshMs) {
            last_window_ms_ = now;
            rx_allowance_ = netlink::kRxWindowBytes;
            send_window(rx_allowance_);
        }
        (void)flush_ack();
        service_reliable(now);
#if NETBRIDGE_BLE
        if (ble_adv_req_id_ != 0) {
            netlink::Status st{};
            if (ble_.take_adv_result(st)) {
                reply(ble_adv_req_id_, st, nullptr, 0);
                ble_adv_req_id_ = 0;
            }
        }
#endif
        return;
    }

    // UART Hello hold: SPI can still steal the lock; otherwise commit to UART.
    if (uart_hold_ms_ != 0 && active_ == Phy::None) {
        if (now - uart_hold_ms_ >= kUartHoldMs) {
            ESP_LOGI(kTag, "UART hold expired → lock UART");
            lock_phy(Phy::Uart);
            enter_ready();
            return;
        }
    }

    if (active_ != Phy::Spi &&
        uart_.baud() != netlink::kDefaultBaud &&
        now - baud_set_ms_ >= kBaudGraceMs) {
        ESP_LOGW(kTag, "no handshake at %lu bit/s, back to %lu",
                 static_cast<unsigned long>(uart_.baud()),
                 static_cast<unsigned long>(netlink::kDefaultBaud));
        uart_.set_baud(netlink::kDefaultBaud);
        uart_dec_.reset();
        baud_set_ms_ = now;
        last_hello_ms_ = 0;
    }
    if (now - last_hello_ms_ >= kHelloPeriodMs) send_hello();
}

void Bridge::drain_logs() noexcept
{
    log_forward_pump();
}

void Bridge::handle_frame(const netlink::FrameView& f) noexcept
{
    // After lock, ignore the other PHY entirely.
    if (active_ != Phy::None && feeding_ != active_) return;
    // During UART hold, still accept SPI (prefer) and UART; drop nothing yet.

    last_rx_ms_ = now_ms();

    switch (f.type) {
    case netlink::FrameType::Hello:
        handle_hello(f.payload, f.len);
        break;
    case netlink::FrameType::HelloAck:
        handle_hello_ack(f.payload, f.len);
        break;
    case netlink::FrameType::Data:
        if (!ready_) break;
        if (f.chan == static_cast<uint8_t>(netlink::Chan::Data)) {
            handle_bridge_data(f.req_id, f.payload, f.len);
        }
        break;
    case netlink::FrameType::Window:
        if (!ready_) break;
        if (f.len >= 2) {
            tx_credit_ = netlink::get_u16(f.payload);
            ++windows_;
            if (reliable_ && f.len >= 4) note_ack(netlink::get_u16(f.payload + 2));
        }
        break;
    case netlink::FrameType::Ping:
        // STM32 keeps sending Ping after we drop ready_ (e.g. brief silence during
        // a USB-JTAG reset). Treat post-lock Ping as keep-alive; pre-lock Ping on
        // SPI locks immediately, on UART starts/extends the hold.
        if (!ready_) {
            if (feeding_ == Phy::Spi) note_spi_hello();
            else if (feeding_ == Phy::Uart) note_uart_hello();
        }
        // Answer Ping once a PHY is chosen or UART hold is pending (ACK already sent).
        if (ready_ || active_ != Phy::None || uart_hold_ms_ != 0) {
            const Phy via = (feeding_ != Phy::None) ? feeding_ : active_;
            send_frame(netlink::FrameType::Pong, netlink::Chan::Control, 0, f.req_id,
                       f.payload, f.len, via);
        }
        break;
    case netlink::FrameType::Pong:
        if (f.len >= 4) {
            const uint32_t token = netlink::get_u32(f.payload);
            if (token == last_ping_token_) {
                rtt_us_ = static_cast<uint32_t>(esp_timer_get_time()) - token;
            }
        }
        break;
    case netlink::FrameType::Reset:
        reset_link(true);
        send_hello();
        break;
    case netlink::FrameType::Baud:
        handle_baud(f);
        break;
    case netlink::FrameType::Req:
        if (!ready_) {
            if (feeding_ == Phy::Spi) note_spi_hello();
            else if (feeding_ == Phy::Uart) note_uart_hello();
        }
        if (ready_) handle_req(f);
        break;
    default:
        break;
    }
}

bool Bridge::phy_features_ok(Phy phy, uint16_t features) const noexcept
{
    const bool spi_bit = (features & netlink::kFeatureSpi) != 0;
    if (phy == Phy::Spi) return spi_bit;
    if (phy == Phy::Uart) return !spi_bit;
    return false;
}

uint16_t Bridge::features_for(Phy phy) const noexcept
{
    uint16_t f = kBaseFeatures;
    if (phy == Phy::Spi) f = static_cast<uint16_t>(f | netlink::kFeatureSpi);
    if (phy == Phy::Uart) f = static_cast<uint16_t>(f | netlink::kFeatureBaud);
    return f;
}

const char* Bridge::phy_name(Phy phy) const noexcept
{
    if (phy == Phy::Spi) return SpiLink::name();
    if (phy == Phy::Uart) return UartLink::name();
    return "none";
}

uint32_t Bridge::phy_rate(Phy phy) const noexcept
{
    if (phy == Phy::Spi) return spi_.baud();
    if (phy == Phy::Uart) return uart_.baud();
    return 0;
}

void Bridge::note_spi_hello() noexcept
{
    if (active_ == Phy::Spi && ready_) {
        // Peer opened a new handshake while we stayed ready: its sequence state is gone.
        arm_reliable();
        return;
    }
    ESP_LOGI(kTag, "SPI Hello → lock SPI (prefer)");
    uart_hold_ms_ = 0;
    lock_phy(Phy::Spi);
    if (!ready_) enter_ready();
}

void Bridge::note_uart_hello() noexcept
{
    if (active_ == Phy::Spi) return; // SPI already won
    // Already locked to UART (e.g. mid baud-ladder): re-qualify ready, do not
    // restart the SPI-prefer hold — that would leave ready_ stuck false.
    if (active_ == Phy::Uart) {
        uart_hold_ms_ = 0;
        if (!ready_) enter_ready();
        else arm_reliable();
        return;
    }
    if (uart_hold_ms_ == 0) {
        uart_hold_ms_ = now_ms();
        ESP_LOGI(kTag, "UART Hello → hold %lu ms (SPI prefer)",
                 static_cast<unsigned long>(kUartHoldMs));
    }
}

void Bridge::lock_phy(Phy phy) noexcept
{
    if (phy == Phy::None) return;
    active_ = phy;
    uart_hold_ms_ = 0;
    peer_mismatch_logged_ = false;
    if (phy == Phy::Spi) {
        spi_.set_enabled(true);
        uart_dec_.reset();
        uart_.flush();
    } else {
        spi_.set_enabled(false);
        spi_.flush();
        spi_dec_.reset();
    }
}

void Bridge::begin_listen() noexcept
{
    active_ = Phy::None;
    uart_hold_ms_ = 0;
    ready_ = false;
    spi_.set_enabled(true);
    spi_.flush();
    uart_.flush();
    spi_dec_.reset();
    uart_dec_.reset();
    ESP_LOGI(kTag, "listening on %s + %s (SPI prefer)",
             SpiLink::name(), UartLink::name());
}

void Bridge::handle_hello(const uint8_t* p, uint16_t len) noexcept
{
    if (len < sizeof(netlink::Hello)) return;
    netlink::Hello hello{};
    std::memcpy(&hello, p, sizeof hello);
    if (hello.version != netlink::kVersion) return;

    const Phy phy = feeding_;
    if (!phy_features_ok(phy, hello.features)) {
        if (!peer_mismatch_logged_) {
            peer_mismatch_logged_ = true;
            ESP_LOGW(kTag, "HELLO feature bit does not match %s", phy_name(phy));
        }
        return;
    }
    peer_features_ = hello.features;

    netlink::HelloAck ack{};
    ack.version    = netlink::kVersion;
    ack.max_frame  = netlink::kDefaultMaxFrame;
    ack.features   = features_for(phy);
    ack.fw_major   = kFwMajor;
    ack.fw_minor   = kFwMinor;
    ack.fw_patch   = kFwPatch;
    ack.reset_reason = static_cast<uint8_t>(esp_reset_reason());
    ack.needs_provisioning = wifi_->configured() ? 0u : 1u;
    send_frame(netlink::FrameType::HelloAck, netlink::Chan::Control, 0, 0,
               reinterpret_cast<const uint8_t*>(&ack), sizeof ack, phy);

    if (phy == Phy::Spi) note_spi_hello();
    else if (phy == Phy::Uart) note_uart_hello();
}

void Bridge::handle_hello_ack(const uint8_t* p, uint16_t len) noexcept
{
    if (len < sizeof(netlink::HelloAck)) return;
    netlink::HelloAck ack{};
    std::memcpy(&ack, p, sizeof ack);
    if (ack.version != netlink::kVersion) return;

    const Phy phy = feeding_;
    if (!phy_features_ok(phy, ack.features)) {
        if (!peer_mismatch_logged_) {
            peer_mismatch_logged_ = true;
            ESP_LOGW(kTag, "HELLO_ACK feature bit does not match %s", phy_name(phy));
        }
        return;
    }
    peer_features_ = ack.features;
    if (phy == Phy::Spi) note_spi_hello();
    else if (phy == Phy::Uart) note_uart_hello();
}

void Bridge::handle_bridge_data(uint16_t seq, const uint8_t* p, uint16_t len) noexcept
{
    if (len == 0 || len > kMaxBridgeFrame) return;

    if (reliable_ && !reliable_rx_.is_next(seq)) {
        // Duplicate or gap. Do not write OTA or Wi-Fi again, and do not spend credit.
        ack_pending_ = true;
        return;
    }

    bool queued = true;
    if (ota_active_) {
        ota_write(p, len);
    } else if (!flush_wifi_pending() ||
               esp_wifi_internal_tx(WIFI_IF_STA, const_cast<uint8_t*>(p), len) != ESP_OK) {
        queued = hold_wifi_frame(p, len);
        if (!queued) ++wifi_drops_;
    }
    // Credit means this bridge has a place for the bytes. Returning it before
    // the frame is queued lets the STM32 overrun the hold buffer.
    // A frame that was not queued is not acknowledged either: the sender
    // still holds it and will retransmit the same sequence.
    if (!queued) return;

    ++frames_;
    rx_bytes_ += len;

    if (reliable_) {
        reliable_rx_.accept(seq);
        ack_pending_ = true;
    }

    rx_allowance_ = static_cast<uint16_t>(rx_allowance_ > len ? rx_allowance_ - len : 0u);
    if (rx_allowance_ <= netlink::kRxWindowBytes / 2u) {
        rx_allowance_ = netlink::kRxWindowBytes;
        send_window(rx_allowance_);
    }
}

void Bridge::handle_req(const netlink::FrameView& f) noexcept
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
        if (!wifi_->configured()) {
            reply(f.req_id, netlink::Status::Invalid, nullptr, 0);
        } else {
            wifi_->connect();
            reply(f.req_id, netlink::Status::Ok, nullptr, 0);
        }
        break;
    case netlink::CtrlOp::WifiDisconnect:
        wifi_->disconnect();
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
    case netlink::CtrlOp::OtaBegin:
        op_ota_begin(f.req_id, body, blen);
        break;
    case netlink::CtrlOp::OtaEnd:
        op_ota_end(f.req_id);
        break;
    case netlink::CtrlOp::OtaAbort:
        op_ota_abort(f.req_id);
        break;
    case netlink::CtrlOp::IfInfo:
        op_if_info(f.req_id);
        break;
#if NETBRIDGE_BLE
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
#endif
    default:
        reply(f.req_id, netlink::Status::Unsupported, nullptr, 0);
        break;
    }
}

void Bridge::handle_baud(const netlink::FrameView& f) noexcept
{
    if (active_ != Phy::Uart) {
        reply(f.req_id, netlink::Status::Unsupported, nullptr, 0);
        return;
    }
    if (f.len < 5) {
        reply(f.req_id, netlink::Status::Invalid, nullptr, 0);
        return;
    }
    const uint32_t rate = netlink::get_u32(f.payload + 1);
    if (!netlink::is_link_baud(rate)) {
        reply(f.req_id, netlink::Status::Unsupported, nullptr, 0);
        return;
    }

    reply(f.req_id, netlink::Status::Ok, nullptr, 0);
    vTaskDelay(pdMS_TO_TICKS(20));   // let the response clear the peer's RX

    ready_ = false;
    uart_dec_.reset();
    uart_.set_baud(rate);
    baud_set_ms_ = now_ms();
    last_hello_ms_ = 0;
    wifi_reported_ = !wifi_up_;
    send_hello_on(Phy::Uart);
}

void Bridge::enter_ready() noexcept
{
    if (active_ == Phy::None) return;
    const uint32_t now = now_ms();
    ready_ = true;
    // Peer RX just qualified the handshake (or is about to); keep silence fresh.
    if (now - last_rx_ms_ > 1000u) last_rx_ms_ = now;
    last_ping_ms_ = now;
    last_window_ms_ = now;
    tx_credit_ = netlink::kRxWindowBytes;
    rx_allowance_ = netlink::kRxWindowBytes;
    arm_reliable();
    send_window(rx_allowance_);
    // Refresh from the radio before publishing: wifi_up_ may still be false if
    // STA_CONNECTED raced ahead of the first poll_wifi() tick.
    {
        const WifiSta::Snapshot s = wifi_->snapshot();
        wifi_up_ = s.state == netlink::WifiState::Connected;
        wifi_reason_ = s.last_reason;
    }
    if (wifi_up_) hook_sta_rx();
    report_wifi(wifi_up_, wifi_reason_);
    wifi_reported_ = wifi_up_;
    last_wifi_evt_ms_ = now;
    ESP_LOGI(kTag, "link ready (%s, %lu bit/s)", phy_name(active_),
             static_cast<unsigned long>(phy_rate(active_)));
    ESP_LOGI(kTag, "free heap %lu bytes (min %lu)",
             static_cast<unsigned long>(esp_get_free_heap_size()),
             static_cast<unsigned long>(esp_get_minimum_free_heap_size()));
}

void Bridge::hook_sta_rx() noexcept
{
    // esp_netif reclaims the STA receive callback on every connect event, so
    // the bridge has to re-hook after each association.
    if (esp_wifi_internal_reg_rxcb(WIFI_IF_STA, &Bridge::s_wifi_rx) != ESP_OK) {
        ESP_LOGW(kTag, "cannot re-hook the STA receive path");
    }
}

void Bridge::s_rx_hook(void* ctx) noexcept
{
    static_cast<Bridge*>(ctx)->hook_sta_rx();
}

void Bridge::reset_link(bool switch_to_default_baud) noexcept
{
    ready_ = false;
    ++resets_;
    disarm_reliable();
    tx_credit_ = netlink::kRxWindowBytes;
    rx_allowance_ = netlink::kRxWindowBytes;
    window_grant_ = netlink::kRxWindowBytes;
    wifi_reported_ = !wifi_up_;
    last_hello_ms_ = 0;
#if NETBRIDGE_BLE
    ble_adv_req_id_ = 0;
#endif
    if (ota_active_) ota_fail();
    if (switch_to_default_baud &&
        uart_.baud() != netlink::kDefaultBaud) {
        uart_.set_baud(netlink::kDefaultBaud);
        baud_set_ms_ = now_ms();
    }
    begin_listen();
}

void Bridge::report_wifi(bool up, uint8_t reason, bool log) noexcept
{
    uint8_t body[1 + sizeof(netlink::EvtUp)] = {};
    if (up) {
        const WifiSta::Snapshot s = wifi_->snapshot();
        netlink::EvtUp e{};
        e.rssi = s.rssi;
        e.channel = s.channel;
        std::memcpy(e.bssid, s.bssid, sizeof e.bssid);
        e.ssid_len = s.ssid_len;
        std::memcpy(e.ssid, s.ssid, s.ssid_len);
        esp_wifi_get_mac(WIFI_IF_STA, e.sta_mac);
        body[0] = static_cast<uint8_t>(netlink::Evt::Up);
        std::memcpy(body + 1, &e, sizeof e);
        // Wire EVT_UP stays; SSID/RSSI also ride host metrics — skip console
        // (and log_forward) spam that used to print "EVT_UP … rssi …".
        send_frame(netlink::FrameType::Evt, netlink::Chan::Control, 0, 0, body,
                   static_cast<uint16_t>(1 + sizeof e));
        (void)log;
    } else {
        body[0] = static_cast<uint8_t>(netlink::Evt::Down);
        body[1] = reason;
        send_frame(netlink::FrameType::Evt, netlink::Chan::Control, 0, 0, body, 2);
        if (log) {
            ESP_LOGW(kTag, "EVT_DOWN reason %u", static_cast<unsigned>(reason));
        }
    }
}

bool Bridge::send_frame(netlink::FrameType type, netlink::Chan chan, uint8_t flags,
                        uint16_t req_id, const uint8_t* payload, uint16_t len,
                        Phy via) noexcept
{
    if (len > netlink::kMaxPayload) return false;
    Phy phy = via;
    if (phy == Phy::None) phy = active_;
    if (phy == Phy::None) phy = feeding_;
    if (phy == Phy::None) return false;

    const size_t n = netlink::encode_frame(type, static_cast<uint8_t>(chan), flags, req_id,
                                           payload, len, tx_buf_, sizeof tx_buf_);
    if (n == 0) return false;
    if (phy == Phy::Uart) return uart_.write(tx_buf_, n);

    // A Stats reply or Window that misses a full TX ring is never retried by
    // the caller. The STM32 then waits out the 3 s request timeout.
    const uint32_t start = now_ms();
    while (!spi_.write(tx_buf_, n)) {
        spi_.poll();
        if (now_ms() - start >= 50u) return false;
    }
    return true;
}

void Bridge::send_hello_on(Phy phy) noexcept
{
    netlink::Hello hello{};
    hello.version = netlink::kVersion;
    hello.max_frame = netlink::kDefaultMaxFrame;
    hello.features = features_for(phy);
    send_frame(netlink::FrameType::Hello, netlink::Chan::Control, 0, 0,
               reinterpret_cast<const uint8_t*>(&hello), sizeof hello, phy);
}

void Bridge::send_hello() noexcept
{
    last_hello_ms_ = now_ms();
    if (active_ == Phy::Spi) {
        send_hello_on(Phy::Spi);
        return;
    }
    if (active_ == Phy::Uart) {
        send_hello_on(Phy::Uart);
        return;
    }
    // Listen / UART hold: advertise on both PHYs with matching feature bits.
    send_hello_on(Phy::Spi);
    send_hello_on(Phy::Uart);
}

void Bridge::send_window(uint16_t bytes) noexcept
{
    window_grant_ = bytes;
    uint8_t p[4];
    netlink::put_u16(p, bytes);
    uint16_t n = 2;
    if (reliable_) {
        netlink::put_u16(p + 2, reliable_rx_.ack());
        n = 4;
    }
    ++windows_;
    if (send_frame(netlink::FrameType::Window, netlink::Chan::Control, 0, 0, p, n)) {
        ack_pending_ = false;
    }
}

bool Bridge::flush_ack() noexcept
{
    if (!reliable_ || !ready_ || !ack_pending_) return true;
    // Repeat the last grant. Sending the remaining allowance would hand the
    // peer credit back for frames that are still in flight.
    send_window(window_grant_);
    return !ack_pending_;
}

void Bridge::send_pong(uint16_t req_id, const uint8_t* payload, uint16_t len) noexcept
{
    send_frame(netlink::FrameType::Pong, netlink::Chan::Control, 0, req_id, payload, len);
}

void Bridge::reply(uint16_t req_id, netlink::Status st,
                   const uint8_t* data, uint16_t len) noexcept
{
    if (len > netlink::kMaxPayload - 1) len = netlink::kMaxPayload - 1;
    static uint8_t body[netlink::kMaxPayload];
    body[0] = static_cast<uint8_t>(st);
    if (len > 0 && data) std::memcpy(body + 1, data, len);
    send_frame(netlink::FrameType::Resp, netlink::Chan::Control, 0, req_id, body,
               static_cast<uint16_t>(len + 1));
}

bool Bridge::wait_tx_credit(uint16_t bytes) noexcept
{
    const uint32_t start = now_ms();
    while (tx_credit_ < bytes) {
        if (!ready_) return false;
        pump_links();
        if (now_ms() - start >= 500u) return false;
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    return true;
}

bool Bridge::send_data(const uint8_t* data, uint16_t len) noexcept
{
    if (!ready_ || !data || len == 0 || len > netlink::kMaxPayload) return false;
    if (!wait_tx_credit(len)) return false;
    if (reliable_) {
        const uint32_t start = now_ms();
        while (!reliable_tx_.can_push(len)) {
            if (!ready_) return false;
            pump_links();
            if (now_ms() - start >= 500u) return false;
            vTaskDelay(pdMS_TO_TICKS(2));
        }
    }
    uint16_t seq = 0;
    if (reliable_) {
        seq = reliable_tx_.push(data, len, now_ms());
        if (seq == 0) return false;
    }
    if (!send_frame(netlink::FrameType::Data, netlink::Chan::Data, 0, seq, data, len)) {
        if (reliable_) reliable_tx_.pop_tail();
        return false;
    }
    tx_credit_ = static_cast<uint16_t>(tx_credit_ - len);
    tx_bytes_ += len;
    return true;
}

void Bridge::arm_reliable() noexcept
{
    reliable_ = (peer_features_ & netlink::kFeatureAck) != 0;
    ack_pending_ = false;
    reliable_rx_.reset();
    reliable_tx_.reset();
    if (reliable_) ESP_LOGI(kTag, "data ack on");
}

void Bridge::disarm_reliable() noexcept
{
    reliable_ = false;
    ack_pending_ = false;
    retransmit_busy_ = false;
    reliable_rx_.reset();
    reliable_tx_.reset();
}

void Bridge::note_ack(uint16_t ack) noexcept
{
    reliable_tx_.ack(ack);
}

void Bridge::service_reliable(uint32_t now) noexcept
{
    if (!reliable_ || !ready_ || retransmit_busy_) return;
    if (!reliable_tx_.due(now)) return;

    retransmit_busy_ = true;
    reliable_tx_.stamp(now);
    const uint16_t pending = reliable_tx_.count();
    uint16_t sent = 0;
    for (uint16_t i = 0; i < pending; ++i) {
        netlink::ReliableTx::View view{};
        if (!reliable_tx_.at(i, view)) break;
        if (!send_frame(netlink::FrameType::Data, netlink::Chan::Data, 0, view.seq,
                        view.data, view.len)) {
            break;
        }
        ++sent;
    }
    retransmit_busy_ = false;
    if (sent != 0 && now - last_rtx_log_ms_ >= 1000u) {
        last_rtx_log_ms_ = now;
        ESP_LOGW(kTag, "retransmit %u data frames", static_cast<unsigned>(sent));
    }
}

void Bridge::op_wifi_config(uint16_t req_id, const uint8_t* body, uint16_t len) noexcept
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
    const uint8_t flags = body[2 + ssid_len + pass_len];

    char ssid[33];
    char pass[65];
    std::memcpy(ssid, body + 1, ssid_len);
    ssid[ssid_len] = '\0';
    if (pass_len > 0) std::memcpy(pass, body + 2 + ssid_len, pass_len);
    pass[pass_len] = '\0';

    // Reply before configure(): NVS + disconnect/connect can stall this task
    // (no UART pump / pings), which made the STM32 hit its 3 s Req timeout and
    // both sides' silence timers in lockstep.
    reply(req_id, netlink::Status::Ok, nullptr, 0);
    if (!wifi_->configure(ssid, pass_len > 0 ? pass : "", (flags & netlink::kWifiSave) != 0)) {
        ESP_LOGW(kTag, "WIFI_CONFIG apply failed for SSID '%s'", ssid);
    }
}

void Bridge::op_wifi_status(uint16_t req_id) noexcept
{
    const WifiSta::Snapshot s = wifi_->snapshot();
    netlink::WifiStatusReply r{};
    r.state = static_cast<uint8_t>(s.state);
    r.rssi = s.rssi;
    uint8_t gw[16], mask[16];
    wifi_->ifinfo(r.ip, gw, mask);
    r.ssid_len = s.ssid_len;
    std::memcpy(r.ssid, s.ssid, s.ssid_len);
    std::memcpy(r.bssid, s.bssid, sizeof r.bssid);
    r.channel = s.channel;
    esp_wifi_get_mac(WIFI_IF_STA, r.sta_mac);
    reply(req_id, netlink::Status::Ok, reinterpret_cast<const uint8_t*>(&r), sizeof r);
}

void Bridge::op_wifi_scan(uint16_t req_id) noexcept
{
    static wifi_ap_record_t recs[16];
    uint16_t count = 16;

    wifi_scan_config_t cfg = {};
    cfg.show_hidden = true;
    if (esp_wifi_scan_start(&cfg, true) != ESP_OK ||
        esp_wifi_scan_get_ap_records(&count, recs) != ESP_OK) {
        reply(req_id, netlink::Status::Busy, nullptr, 0);
        return;
    }

    uint8_t out[1 + 16 * (2 + 32)] = {};
    size_t pos = 1;
    uint8_t used = 0;
    for (uint16_t i = 0; i < count && used < 16; ++i) {
        const char* ssid = reinterpret_cast<const char*>(recs[i].ssid);
        size_t n = 0;
        while (n < 32 && ssid[n] != '\0') ++n;
        out[pos++] = static_cast<uint8_t>(recs[i].rssi);
        out[pos++] = static_cast<uint8_t>(n);
        std::memcpy(out + pos, recs[i].ssid, n);
        pos += n;
        ++used;
    }
    out[0] = used;
    reply(req_id, netlink::Status::Ok, out, static_cast<uint16_t>(pos));
}

void Bridge::op_stats(uint16_t req_id) noexcept
{
    const netlink::Decoder& dec = (active_ == Phy::Spi) ? spi_dec_ : uart_dec_;
    netlink::LinkStats st{};
    st.frames     = frames_;
    st.crc_errors = dec.crc_errors();
    st.oversize   = dec.oversize();
    st.rx_bytes   = rx_bytes_;
    st.tx_bytes   = tx_bytes_;
    st.windows    = windows_;
    st.resets     = resets_;
    st.rtt_us     = rtt_us_;
    st.uptime_s   = static_cast<uint32_t>(esp_timer_get_time() / 1000000);
    st.tx_credit  = tx_credit_;
    st.heap_free  = esp_get_free_heap_size();
    st.heap_min_free = esp_get_minimum_free_heap_size();
    reply(req_id, netlink::Status::Ok, reinterpret_cast<const uint8_t*>(&st), sizeof st);
}

void Bridge::op_if_info(uint16_t req_id) noexcept
{
    const WifiSta::Snapshot s = wifi_->snapshot();
    netlink::IfInfoReply r{};
    r.state = static_cast<uint8_t>(s.state);
    wifi_->ifinfo(r.ip, r.gw, r.netmask);
    reply(req_id, netlink::Status::Ok, reinterpret_cast<const uint8_t*>(&r), sizeof r);
}

void Bridge::op_ota_begin(uint16_t req_id, const uint8_t* body, uint16_t len) noexcept
{
    if (ota_active_) {
        reply(req_id, netlink::Status::Busy, nullptr, 0);
        return;
    }
    if (len < sizeof(netlink::OtaBegin)) {
        reply(req_id, netlink::Status::Invalid, nullptr, 0);
        return;
    }
    netlink::OtaBegin begin{};
    std::memcpy(&begin, body, sizeof begin);
    if (begin.size == 0) {
        reply(req_id, netlink::Status::Invalid, nullptr, 0);
        return;
    }
    ota_part_ = esp_ota_get_next_update_partition(nullptr);
    if (!ota_part_ || begin.size > ota_part_->size) {
        reply(req_id, netlink::Status::Invalid, nullptr, 0);
        return;
    }
    ota_handle_ = 0;
    const esp_err_t e = esp_ota_begin(ota_part_, begin.size, &ota_handle_);
    if (e != ESP_OK) {
        reply(req_id, e == ESP_ERR_NO_MEM ? netlink::Status::NoMemory : netlink::Status::BadImage,
              nullptr, 0);
        return;
    }

    ota_size_ = begin.size;
    ota_written_ = 0;
    std::memcpy(ota_sha_expected_, begin.sha256, sizeof ota_sha_expected_);
    mbedtls_sha256_init(&ota_sha_);
    mbedtls_sha256_starts(&ota_sha_, 0);
    ota_active_ = true;
    reply(req_id, netlink::Status::Ok, nullptr, 0);
    ESP_LOGI(kTag, "OTA started: %lu bytes", static_cast<unsigned long>(begin.size));
}

void Bridge::ota_write(const uint8_t* data, uint16_t len) noexcept
{
    if (ota_written_ + len > ota_size_ ||
        esp_ota_write(ota_handle_, data, len) != ESP_OK) {
        ota_fail();
        return;
    }
    mbedtls_sha256_update(&ota_sha_, data, len);
    ota_written_ += len;
}

void Bridge::op_ota_end(uint16_t req_id) noexcept
{
    if (!ota_active_) {
        reply(req_id, netlink::Status::BadState, nullptr, 0);
        return;
    }
    if (ota_written_ != ota_size_) {
        ota_fail();
        reply(req_id, netlink::Status::BadImage, nullptr, 0);
        return;
    }

    uint8_t digest[32];
    mbedtls_sha256_finish(&ota_sha_, digest);
    mbedtls_sha256_free(&ota_sha_);
    if (std::memcmp(digest, ota_sha_expected_, sizeof digest) != 0) {
        ota_fail();
        reply(req_id, netlink::Status::BadImage, nullptr, 0);
        return;
    }

    esp_err_t e = esp_ota_end(ota_handle_);
    ota_active_ = false;
    if (e != ESP_OK) {
        reply(req_id, netlink::Status::BadImage, nullptr, 0);
        return;
    }
    if (esp_ota_set_boot_partition(ota_part_) != ESP_OK) {
        reply(req_id, netlink::Status::BadImage, nullptr, 0);
        return;
    }

    reply(req_id, netlink::Status::Ok, nullptr, 0);
    ESP_LOGI(kTag, "OTA verified, restarting into the new image");
    vTaskDelay(pdMS_TO_TICKS(200));
    esp_restart();
}

void Bridge::op_ota_abort(uint16_t req_id) noexcept
{
    if (ota_active_) ota_fail();
    reply(req_id, netlink::Status::Ok, nullptr, 0);
}

void Bridge::ota_fail() noexcept
{
    if (!ota_active_) return;
    esp_ota_abort(ota_handle_);
    ota_active_ = false;
    mbedtls_sha256_free(&ota_sha_);
    ESP_LOGW(kTag, "OTA aborted after %lu bytes", static_cast<unsigned long>(ota_written_));
}

#if NETBRIDGE_BLE
bool Bridge::parse_uuid(const uint8_t* body, uint16_t len, uint16_t& consumed,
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

void Bridge::drain_ble_evt() noexcept
{
    BridgeBle::EvtMsg msg{};
    while (ble_.take_evt(msg)) {
        uint8_t buf[8 + BridgeBle::kMaxValue]{};
        uint16_t n = 0;
        switch (msg.type) {
        case BridgeBle::HostEvt::Connected:
            buf[n++] = static_cast<uint8_t>(netlink::Evt::BleConnected);
            std::memcpy(buf + n, msg.addr, 6);
            n = static_cast<uint16_t>(n + 6);
            buf[n++] = msg.addr_type;
            break;
        case BridgeBle::HostEvt::Disconnected:
            buf[n++] = static_cast<uint8_t>(netlink::Evt::BleDisconnected);
            buf[n++] = msg.data_len > 0 ? msg.data[0] : 0;
            break;
        case BridgeBle::HostEvt::Write:
            buf[n++] = static_cast<uint8_t>(netlink::Evt::BleWrite);
            netlink::put_u16(buf + n, msg.handle);
            n = static_cast<uint16_t>(n + 2);
            if (msg.data_len > 0) {
                std::memcpy(buf + n, msg.data, msg.data_len);
                n = static_cast<uint16_t>(n + msg.data_len);
            }
            break;
        case BridgeBle::HostEvt::Cccd:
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

void Bridge::op_ble(netlink::CtrlOp op, uint16_t req_id, const uint8_t* body,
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
        reply(req_id, ble_.notify(handle, body + 2, static_cast<uint16_t>(len - 2)), nullptr,
              0);
        break;
    }
    default:
        reply(req_id, netlink::Status::Unsupported, nullptr, 0);
        break;
    }
}

#endif // NETBRIDGE_BLE

void Bridge::s_on_frame(const netlink::FrameView& f, void* ctx) noexcept
{
    static_cast<Bridge*>(ctx)->handle_frame(f);
}

esp_err_t Bridge::s_wifi_rx(void* buffer, uint16_t len, void* eb) noexcept
{
    Bridge* b = g_bridge;
    esp_err_t rc = ESP_OK;

    if (!b || !buffer || len == 0 || len > kMaxBridgeFrame) {
        rc = ESP_FAIL;
    } else {
        uint8_t idx = 0;
        if (xQueueReceive(b->free_q_, &idx, 0) == pdTRUE) {
            b->pool_[idx].len = len;
            std::memcpy(b->pool_[idx].data, buffer, len);
            if (xQueueSend(b->ready_q_, &idx, 0) != pdTRUE) {
                xQueueSend(b->free_q_, &idx, 0);
                ++b->wifi_drops_;
            }
        } else {
            ++b->wifi_drops_;
        }
    }

    esp_wifi_internal_free_rx_buffer(eb);
    return rc;
}
