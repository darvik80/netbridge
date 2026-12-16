#include "wifi_sta.h"

#include <cstring>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "nvs.h"

namespace {

constexpr const char* kTag       = "wifi";
constexpr const char* kNvsSpace  = "netlink";
constexpr const char* kNvsSsid   = "ssid";
constexpr const char* kNvsPass   = "pass";
constexpr size_t      kMaxSsid   = 32;
constexpr size_t      kMaxPass   = 64;

portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;

WifiSta::Snapshot g_snap = {
    netlink::WifiState::Unconfigured, false, 0, 0, {}, 0, {}, 0,
};

char g_pass[kMaxPass + 1] = {};

esp_netif_t* g_netif = nullptr;

WifiSta::RxHook g_rx_hook     = nullptr;
void*           g_rx_hook_ctx = nullptr;

void copy_text(char* dst, size_t cap, const char* src, size_t len) noexcept
{
    const size_t n = len > cap - 1 ? cap - 1 : len;
    std::memcpy(dst, src, n);
    dst[n] = '\0';
}

void load_credentials() noexcept
{
    nvs_handle_t h = 0;
    if (nvs_open(kNvsSpace, NVS_READONLY, &h) != ESP_OK) return;

    char ssid[kMaxSsid + 1] = {};
    size_t ssid_len = sizeof ssid;
    size_t pass_len = sizeof g_pass;
    if (nvs_get_str(h, kNvsSsid, ssid, &ssid_len) == ESP_OK && ssid[0] != '\0') {
        if (nvs_get_str(h, kNvsPass, g_pass, &pass_len) != ESP_OK) g_pass[0] = '\0';
        portENTER_CRITICAL(&g_mux);
        copy_text(g_snap.ssid, sizeof g_snap.ssid, ssid, std::strlen(ssid));
        g_snap.ssid_len = static_cast<uint8_t>(std::strlen(ssid));
        g_snap.configured = true;
        g_snap.state = netlink::WifiState::Connecting;
        portEXIT_CRITICAL(&g_mux);
    }
    nvs_close(h);
}

void apply_credentials() noexcept
{
    wifi_config_t cfg = {};
    WifiSta::Snapshot snap;
    portENTER_CRITICAL(&g_mux);
    snap = g_snap;
    portEXIT_CRITICAL(&g_mux);

    std::memcpy(cfg.sta.ssid, snap.ssid, snap.ssid_len);
    std::memcpy(cfg.sta.password, g_pass, std::strlen(g_pass));
    cfg.sta.threshold.authmode = WIFI_AUTH_OPEN;
    cfg.sta.pmf_cfg.capable = true;
    cfg.sta.pmf_cfg.required = false;
    esp_wifi_set_config(WIFI_IF_STA, &cfg);
}

void on_wifi_event(void*, esp_event_base_t, int32_t id, void* data) noexcept
{
    if (id == WIFI_EVENT_STA_START) {
        portENTER_CRITICAL(&g_mux);
        g_snap.state = g_snap.configured ? netlink::WifiState::Connecting
                                         : netlink::WifiState::Unconfigured;
        portEXIT_CRITICAL(&g_mux);
        if (g_snap.configured) esp_wifi_connect();
        return;
    }

    if (id == WIFI_EVENT_STA_CONNECTED) {
        auto* ev = static_cast<wifi_event_sta_connected_t*>(data);
        wifi_ap_record_t ap = {};
        const bool have_ap = esp_wifi_sta_get_ap_info(&ap) == ESP_OK;

        portENTER_CRITICAL(&g_mux);
        g_snap.state = netlink::WifiState::Connected;
        copy_text(g_snap.ssid, sizeof g_snap.ssid,
                  reinterpret_cast<const char*>(ev->ssid), ev->ssid_len);
        g_snap.ssid_len = ev->ssid_len;
        std::memcpy(g_snap.bssid, ev->bssid, sizeof g_snap.bssid);
        g_snap.rssi = have_ap ? ap.rssi : 0;
        g_snap.channel = have_ap ? ap.primary : 0;
        portEXIT_CRITICAL(&g_mux);
        ESP_LOGI(kTag, "associated with %.*s ch %u rssi %d",
                 static_cast<int>(ev->ssid_len), reinterpret_cast<const char*>(ev->ssid),
                 static_cast<unsigned>(have_ap ? ap.primary : 0), have_ap ? ap.rssi : 0);
        // esp_netif reclaims the STA RX cb on connect; hand it back to the bridge now,
        // not on the next 100 ms poll — otherwise DHCP offers for the STM32 are dropped.
        if (g_rx_hook) g_rx_hook(g_rx_hook_ctx);
        return;
    }

    if (id == WIFI_EVENT_STA_DISCONNECTED) {
        auto* ev = static_cast<wifi_event_sta_disconnected_t*>(data);
        portENTER_CRITICAL(&g_mux);
        g_snap.state = g_snap.configured ? netlink::WifiState::Connecting
                                         : netlink::WifiState::Unconfigured;
        g_snap.last_reason = ev->reason;
        g_snap.rssi = 0;
        portEXIT_CRITICAL(&g_mux);
        ESP_LOGW(kTag, "disconnected (reason %u)", static_cast<unsigned>(ev->reason));
    }
}

} // namespace

bool WifiSta::start() noexcept
{
    load_credentials();

    if (esp_netif_init() != ESP_OK) return false;
    if (esp_event_loop_create_default() != ESP_OK) return false;
    g_netif = esp_netif_create_default_wifi_sta();
    if (!g_netif) return false;
    // STM32 owns IPv4/DHCP; C3 is an L2 bridge only. DHCP must stay stopped, but
    // esp_netif still expects a valid static IP on connect — otherwise it logs
    // "invalid static ip" and the default STA RX callback can keep the path.
    esp_netif_dhcpc_stop(g_netif);
    {
        esp_netif_ip_info_t ip = {};
        esp_netif_set_ip4_addr(&ip.ip, 192, 0, 0, 2);
        esp_netif_set_ip4_addr(&ip.netmask, 255, 255, 255, 255);
        esp_netif_set_ip4_addr(&ip.gw, 0, 0, 0, 0);
        esp_netif_set_ip_info(g_netif, &ip);
    }

    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    if (esp_wifi_init(&init) != ESP_OK) return false;
    esp_wifi_set_storage(WIFI_STORAGE_RAM);

    if (esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &on_wifi_event, nullptr) != ESP_OK)
        return false;

    if (esp_wifi_set_mode(WIFI_MODE_STA) != ESP_OK) return false;

    if (configured()) {
        apply_credentials();
    }
    if (esp_wifi_start() != ESP_OK) return false;
    esp_wifi_set_ps(WIFI_PS_NONE);
    // Do not connect here: WIFI_EVENT_STA_START already calls esp_wifi_connect()
    // when credentials are loaded. A second connect races and logs
    // "sta is connecting, return error".
    return true;
}

bool WifiSta::configure(const char* ssid, const char* pass, bool save) noexcept
{
    if (!ssid) return false;
    const size_t ssid_len = std::strlen(ssid);
    const size_t pass_len = pass ? std::strlen(pass) : 0;
    if (ssid_len == 0 || ssid_len > kMaxSsid || pass_len > kMaxPass) return false;

    if (save) {
        nvs_handle_t h = 0;
        if (nvs_open(kNvsSpace, NVS_READWRITE, &h) != ESP_OK) return false;
        esp_err_t e = nvs_set_str(h, kNvsSsid, ssid);
        if (e == ESP_OK) e = nvs_set_str(h, kNvsPass, pass ? pass : "");
        if (e == ESP_OK) e = nvs_commit(h);
        nvs_close(h);
        if (e != ESP_OK) return false;
    }

    // Same SSID already associated: keep the link. A disconnect/reconnect here
    // drops DHCP on the STM32 and opens a window where esp_netif owns RX again.
    portENTER_CRITICAL(&g_mux);
    const bool same_ssid = g_snap.state == netlink::WifiState::Connected &&
                           g_snap.ssid_len == ssid_len &&
                           std::memcmp(g_snap.ssid, ssid, ssid_len) == 0;
    portEXIT_CRITICAL(&g_mux);
    if (same_ssid) {
        std::memset(g_pass, 0, sizeof g_pass);
        if (pass) std::memcpy(g_pass, pass, pass_len);
        return true;
    }

    std::memset(g_pass, 0, sizeof g_pass);
    if (pass) std::memcpy(g_pass, pass, pass_len);

    portENTER_CRITICAL(&g_mux);
    copy_text(g_snap.ssid, sizeof g_snap.ssid, ssid, ssid_len);
    g_snap.ssid_len = static_cast<uint8_t>(ssid_len);
    g_snap.configured = true;
    g_snap.state = netlink::WifiState::Connecting;
    portEXIT_CRITICAL(&g_mux);

    apply_credentials();
    esp_wifi_disconnect();
    esp_wifi_connect();
    return true;
}

void WifiSta::set_rx_hook(RxHook hook, void* ctx) noexcept
{
    g_rx_hook     = hook;
    g_rx_hook_ctx = ctx;
}

bool WifiSta::connect() noexcept
{
    return esp_wifi_connect() == ESP_OK;
}

void WifiSta::disconnect() noexcept
{
    esp_wifi_disconnect();
}

WifiSta::Snapshot WifiSta::snapshot() const noexcept
{
    portENTER_CRITICAL(&g_mux);
    const Snapshot s = g_snap;
    portEXIT_CRITICAL(&g_mux);
    return s;
}

bool WifiSta::configured() const noexcept
{
    portENTER_CRITICAL(&g_mux);
    const bool c = g_snap.configured;
    portEXIT_CRITICAL(&g_mux);
    return c;
}

void WifiSta::ifinfo(uint8_t ip[16], uint8_t gw[16], uint8_t mask[16]) const noexcept
{
    std::memset(ip, 0, 16);
    std::memset(gw, 0, 16);
    std::memset(mask, 0, 16);
    std::strcpy(reinterpret_cast<char*>(ip), "0.0.0.0");
    std::strcpy(reinterpret_cast<char*>(gw), "0.0.0.0");
    std::strcpy(reinterpret_cast<char*>(mask), "0.0.0.0");

    esp_netif_ip_info_t info = {};
    if (!g_netif || esp_netif_get_ip_info(g_netif, &info) != ESP_OK) return;
    esp_ip4addr_ntoa(&info.ip, reinterpret_cast<char*>(ip), 16);
    esp_ip4addr_ntoa(&info.gw, reinterpret_cast<char*>(gw), 16);
    esp_ip4addr_ntoa(&info.netmask, reinterpret_cast<char*>(mask), 16);
}
