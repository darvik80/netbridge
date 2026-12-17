#include "bw16_wifi.h"
#include "bw16_log.h"

#include <cstdio>
#include <cstring>

namespace {

Bw16Wifi* g_self = nullptr;

uint32_t now_ms() noexcept { return xTaskGetTickCount() * portTICK_PERIOD_MS; }

} // namespace

bool Bw16Wifi::init() noexcept
{
    g_self = this;

    // This FreeRTOS build has configSUPPORT_STATIC_ALLOCATION=0, so the two
    // control objects are allocated once from the heap at boot.
    cmd_q_ = xQueueCreate(kCmdSlots, sizeof(Cmd));
    scan_done_ = xSemaphoreCreateBinary();
    if (cmd_q_ == nullptr || scan_done_ == nullptr) return false;

    const BaseType_t rc = xTaskCreate(&Bw16Wifi::task_entry, "wifi", 2048, this,
                                      tskIDLE_PRIORITY + 2, nullptr);
    return rc == pdPASS;
}

void Bw16Wifi::task_entry(void* arg) noexcept
{
    static_cast<Bw16Wifi*>(arg)->run();
}

void Bw16Wifi::post(Cmd cmd) noexcept
{
    if (cmd_q_ != nullptr) xQueueSend(cmd_q_, &cmd, 0);
}

bool Bw16Wifi::configure(const char* ssid, const char* pass) noexcept
{
    const size_t sl = ssid != nullptr ? std::strlen(ssid) : 0u;
    const size_t pl = pass != nullptr ? std::strlen(pass) : 0u;
    if (sl == 0 || sl > 32 || pl > 64) return false;

    taskENTER_CRITICAL();
    std::memcpy(ssid_, ssid, sl);
    ssid_[sl] = '\0';
    if (pl > 0) std::memcpy(pass_, pass, pl);
    pass_[pl]     = '\0';
    ssid_len_     = static_cast<uint8_t>(sl);
    pass_len_     = static_cast<uint8_t>(pl);
    configured_   = true;
    dropped_      = false;
    retry_at_ms_  = 0;
    last_reason_  = 0;
    taskEXIT_CRITICAL();

    security_known_ = false;
    post(Cmd::ConnectCfg);
    return true;
}

void Bw16Wifi::request_connect() noexcept
{
    taskENTER_CRITICAL();
    dropped_    = false;
    retry_at_ms_ = 0;
    taskEXIT_CRITICAL();
    post(Cmd::Connect);
}

void Bw16Wifi::request_disconnect() noexcept
{
    taskENTER_CRITICAL();
    dropped_ = true;
    taskEXIT_CRITICAL();
    post(Cmd::Disconnect);
}

void Bw16Wifi::request_scan() noexcept { post(Cmd::Scan); }

bool Bw16Wifi::stack_ready() const noexcept { return rltk_wlan_running(0) != 0; }

bool Bw16Wifi::connected() const noexcept
{
    return stack_ready() && wifi_is_connected_to_ap() == RTW_SUCCESS;
}

bool Bw16Wifi::configured() const noexcept { return configured_; }

Bw16Wifi::Snapshot Bw16Wifi::snapshot() const noexcept
{
    Snapshot s{};
    s.configured = configured_;

    taskENTER_CRITICAL();
    s.ssid_len    = ssid_len_;
    std::memcpy(s.ssid, ssid_, s.ssid_len);
    s.last_reason = last_reason_;
    taskEXIT_CRITICAL();

    const bool up = connected();
    s.state = up ? netlink::WifiState::Connected
                 : (s.configured ? netlink::WifiState::Connecting
                                 : netlink::WifiState::Unconfigured);

    if (up) {
        int v = 0;
        if (wifi_get_rssi(&v) == RTW_SUCCESS) s.rssi = static_cast<int8_t>(v);
        int ch = 0;
        if (wifi_get_channel(&ch) == RTW_SUCCESS) s.channel = static_cast<uint8_t>(ch);
        unsigned char bssid[6] = {};
        if (wifi_get_ap_bssid(bssid) == RTW_SUCCESS) std::memcpy(s.bssid, bssid, sizeof s.bssid);
    }
    return s;
}

void Bw16Wifi::ifinfo(uint8_t ip[16], uint8_t gw[16], uint8_t mask[16]) const noexcept
{
    std::memset(ip, 0, 16);
    std::memset(gw, 0, 16);
    std::memset(mask, 0, 16);
    if (!stack_ready()) return;

    (void)ipaddr_ntoa_r(&xnetif[0].ip_addr, reinterpret_cast<char*>(ip), 16);
    (void)ipaddr_ntoa_r(&xnetif[0].gw, reinterpret_cast<char*>(gw), 16);
    (void)ipaddr_ntoa_r(&xnetif[0].netmask, reinterpret_cast<char*>(mask), 16);
}

int Bw16Wifi::take_scan(uint8_t* out, size_t cap, uint16_t& len) noexcept
{
    taskENTER_CRITICAL();
    if (!scan_ready_) {
        taskEXIT_CRITICAL();
        return 0;
    }
    const bool ok = scan_ok_;
    uint16_t n = scan_out_len_;
    if (!ok || n > cap || out == nullptr) n = 0;
    if (n > 0) std::memcpy(out, scan_out_, n);
    scan_ready_ = false;
    taskEXIT_CRITICAL();

    len = n;
    return ok ? 1 : -1;
}

void Bw16Wifi::run() noexcept
{
    for (;;) {
        if (!stack_ready()) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        Cmd cmd = Cmd::Connect;
        if (xQueueReceive(cmd_q_, &cmd, pdMS_TO_TICKS(100)) == pdTRUE) handle_cmd(cmd);

        const uint32_t now = now_ms();
        bool retry = false;
        taskENTER_CRITICAL();
        retry = configured_ && !dropped_ && !connecting_ &&
                static_cast<int32_t>(now - retry_at_ms_) >= 0;
        taskEXIT_CRITICAL();

        if (retry && !connected()) attempt_connect();
    }
}

void Bw16Wifi::handle_cmd(Cmd cmd) noexcept
{
    switch (cmd) {
    case Cmd::ConnectCfg:
        taskENTER_CRITICAL();
        dropped_    = false;
        retry_at_ms_ = 0;
        taskEXIT_CRITICAL();
        security_known_ = false;
        break;

    case Cmd::Connect:
        taskENTER_CRITICAL();
        dropped_    = false;
        retry_at_ms_ = 0;
        taskEXIT_CRITICAL();
        break;

    case Cmd::Disconnect:
        taskENTER_CRITICAL();
        dropped_ = true;
        taskEXIT_CRITICAL();
        if (connected()) {
            (void)wifi_disconnect();
            BW16_LOGI("bw16.wifi", "disconnected");
        }
        break;

    case Cmd::Scan: {
        const bool ok = run_scan(kScanTimeoutMs);
        pack_scan();
        taskENTER_CRITICAL();
        scan_ok_    = ok;
        scan_ready_ = true;
        taskEXIT_CRITICAL();
        break;
    }
    }
}

void Bw16Wifi::attempt_connect() noexcept
{
    char ssid[33];
    char pass[65];
    uint8_t sl = 0;
    uint8_t pl = 0;

    taskENTER_CRITICAL();
    sl = ssid_len_;
    pl = pass_len_;
    std::memcpy(ssid, ssid_, sl);
    ssid[sl] = '\0';
    std::memcpy(pass, pass_, pl);
    pass[pl] = '\0';
    connecting_ = true;
    taskEXIT_CRITICAL();

    if (sl == 0) {
        taskENTER_CRITICAL();
        connecting_ = false;
        taskEXIT_CRITICAL();
        return;
    }

    // The station does not know which security mode the AP runs. One scan is
    // much cheaper than walking the security ladder, where every wrong guess
    // costs the full 20 s join timeout.
    if (!security_known_) {
        int32_t sec = -1;
        if (run_scan(kScanTimeoutMs)) sec = matched_security(ssid, sl);
        if (sec < 0) sec = RTW_SECURITY_WPA2_AES_PSK;
        security_       = static_cast<uint32_t>(sec);
        security_known_ = true;
    }

    BW16_LOGI("bw16.wifi", "joining %s (security 0x%lx)", ssid,
              static_cast<unsigned long>(security_));
    const int rc = wifi_connect(ssid, static_cast<rtw_security_t>(security_), pass, sl, pl, 0,
                                nullptr);
    const int err = rc == RTW_SUCCESS ? 0 : wifi_get_last_error();

    taskENTER_CRITICAL();
    connecting_ = false;
    if (rc == RTW_SUCCESS) {
        retry_at_ms_ = 0;
        last_reason_ = 0;
    } else {
        last_reason_ = static_cast<uint8_t>(err < 0 ? 0 : (err > 255 ? 255 : err));
        retry_at_ms_ = now_ms() + kRetryMs;
    }
    taskEXIT_CRITICAL();

    if (rc == RTW_SUCCESS) {
        // A bridge must not enter PS: buffered downlink would stall forwarding
        // until the next DTIM instead of being relayed immediately.
        const int ps = wifi_disable_powersave();
        unsigned char ap_mac[6] = {};
        int ch = 0;
        (void)wifi_get_ap_bssid(ap_mac);
        (void)wifi_get_channel(&ch);
        BW16_LOGI("bw16.wifi",
                  "joined %s ch %d bssid %02x:%02x:%02x:%02x:%02x:%02x (powersave off rc %d)",
                  ssid, ch, ap_mac[0], ap_mac[1], ap_mac[2], ap_mac[3], ap_mac[4], ap_mac[5], ps);
    } else {
        BW16_LOGW("bw16.wifi", "join %s failed (rc %d, reason %d), retry in %lu ms", ssid, rc, err,
                  static_cast<unsigned long>(kRetryMs));
    }
}

bool Bw16Wifi::run_scan(uint32_t timeout_ms) noexcept
{
    scan_count_ = 0;
    (void)xSemaphoreTake(scan_done_, 0);

    if (wifi_scan_networks(&Bw16Wifi::scan_cb, g_self) != RTW_SUCCESS) return false;
    if (xSemaphoreTake(scan_done_, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) return false;
    return true;
}

int32_t Bw16Wifi::matched_security(const char* ssid, size_t len) const noexcept
{
    int32_t  best        = -1;
    int8_t   best_rssi   = -128;
    for (uint8_t i = 0; i < scan_count_; ++i) {
        if (scan_ap_[i].len != len) continue;
        if (std::memcmp(scan_ap_[i].ssid, ssid, len) != 0) continue;
        if (best < 0 || scan_ap_[i].rssi > best_rssi) {
            best      = static_cast<int32_t>(scan_security_[i]);
            best_rssi = scan_ap_[i].rssi;
        }
    }
    return best;
}

void Bw16Wifi::pack_scan() noexcept
{
    uint8_t* p   = scan_out_ + 1;
    uint8_t used = 0;
    for (uint8_t i = 0; i < scan_count_ && used < kMaxScanAp; ++i) {
        *p++ = static_cast<uint8_t>(scan_ap_[i].rssi);
        *p++ = scan_ap_[i].len;
        std::memcpy(p, scan_ap_[i].ssid, scan_ap_[i].len);
        p += scan_ap_[i].len;
        ++used;
    }
    scan_out_[0]  = used;
    scan_out_len_ = static_cast<uint16_t>(p - scan_out_);
}

rtw_result_t Bw16Wifi::scan_cb(rtw_scan_handler_result_t* result) noexcept
{
    Bw16Wifi* self = g_self;
    if (self == nullptr || result == nullptr) return RTW_SUCCESS;

    if (result->scan_complete != 0) {
        xSemaphoreGive(self->scan_done_);
        return RTW_SUCCESS;
    }
    if (self->scan_count_ >= kMaxScanAp) return RTW_SUCCESS;

    const rtw_scan_result_t& ap = result->ap_details;
    uint8_t len = ap.SSID.len;
    if (len > 32) len = 32;
    if (len == 0) return RTW_SUCCESS;

    ScanAp& slot = self->scan_ap_[self->scan_count_];
    slot.rssi = static_cast<int8_t>(ap.signal_strength);
    slot.len  = len;
    std::memcpy(slot.ssid, ap.SSID.val, len);
    self->scan_security_[self->scan_count_] = static_cast<uint32_t>(ap.security);
    ++self->scan_count_;
    return RTW_SUCCESS;
}
