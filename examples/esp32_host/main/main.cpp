#include <cstring>

#include "esp_event.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/ip4_addr.h"
#include "netbridge.h"
#include "sdkconfig.h"

namespace {

constexpr const char* kTag = "host";

net::NetLinkTask g_link;

bool wait_ready(uint32_t timeout_ms)
{
    const TickType_t start = xTaskGetTickCount();
    while (!g_link.ready()) {
        if ((xTaskGetTickCount() - start) >= pdMS_TO_TICKS(timeout_ms)) return false;
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    return true;
}

bool wait_ip(esp_netif_t* nif, uint32_t timeout_ms, esp_netif_ip_info_t& out)
{
    const TickType_t start = xTaskGetTickCount();
    bool reported = false;

    for (;;) {
        if (esp_netif_get_ip_info(nif, &out) == ESP_OK && out.ip.addr != 0) {
            return true;
        }
        const net::NetLink::WifiUp w = g_link.wifi_up();
        if (!reported && w.ssid[0] != '\0') {
            reported = true;
            ESP_LOGI(kTag, "bridge is on \"%s\" ch %u, rssi %d dBm", w.ssid,
                     static_cast<unsigned>(w.channel), static_cast<int>(w.rssi));
        }
        if ((xTaskGetTickCount() - start) >= pdMS_TO_TICKS(timeout_ms)) return false;
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

void http_get()
{
    esp_http_client_config_t cfg = {};
    cfg.url = CONFIG_EXAMPLE_HTTP_URL;
    cfg.timeout_ms = 10000;

    esp_http_client_handle_t client = esp_http_client_init(&cfg);
    if (!client) {
        ESP_LOGE(kTag, "cannot create the HTTP client");
        return;
    }

    const esp_err_t err = esp_http_client_perform(client);
    if (err == ESP_OK) {
        ESP_LOGI(kTag, "GET %s -> %d, %d bytes", CONFIG_EXAMPLE_HTTP_URL,
                 esp_http_client_get_status_code(client),
                 static_cast<int>(esp_http_client_get_content_length(client)));
    } else {
        ESP_LOGE(kTag, "GET %s failed: %s", CONFIG_EXAMPLE_HTTP_URL, esp_err_to_name(err));
    }
    esp_http_client_cleanup(client);
}

} // namespace

extern "C" void app_main(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    if (!g_link.start()) {
        ESP_LOGE(kTag, "cannot start the netlink host");
        return;
    }
    ESP_LOGI(kTag, "netlink task running on %s", net::NetLink::transport_name());

    if (std::strlen(CONFIG_EXAMPLE_WIFI_SSID) > 0) {
        ESP_LOGI(kTag, "provisioning the bridge for \"%s\"", CONFIG_EXAMPLE_WIFI_SSID);
        const netlink::Status st =
            g_link.wifi_config(CONFIG_EXAMPLE_WIFI_SSID, CONFIG_EXAMPLE_WIFI_PASSWORD, true);
        if (st != netlink::Status::Ok) {
            ESP_LOGW(kTag, "wifi_config returned %d; will retry the stored credentials",
                     static_cast<int>(st));
            (void)g_link.wifi_connect();
        }
    } else {
        ESP_LOGI(kTag, "no SSID configured, reconnecting with the bridge's stored credentials");
        (void)g_link.wifi_connect();
    }

    if (!wait_ready(15000)) {
        ESP_LOGW(kTag, "no HELLO_ACK yet; the link keeps retrying the handshake");
    }
    if (g_link.upgrade_baud()) {
        ESP_LOGI(kTag, "link raised to %lu baud", static_cast<unsigned long>(g_link.baud()));
    } else {
        ESP_LOGI(kTag, "link stays at %lu baud", static_cast<unsigned long>(g_link.baud()));
    }

    esp_netif_ip_info_t ip = {};
    if (!wait_ip(g_link.netif(), 60000, ip)) {
        ESP_LOGE(kTag, "no DHCP lease yet; leaving the link running for diagnostics");
    } else {
        ESP_LOGI(kTag, "DHCP lease " IPSTR ", gw " IPSTR, IP2STR(&ip.ip), IP2STR(&ip.gw));
        http_get();
    }

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(30000));

        netlink::LinkStats st = {};
        if (g_link.stats(st) == netlink::Status::Ok) {
            ESP_LOGI(kTag, "bridge: uptime %lu s, frames %lu, rssi %d, rtt %lu us, "
                     "heap %lu, credit %u",
                     static_cast<unsigned long>(st.uptime_s),
                     static_cast<unsigned long>(st.frames),
                     static_cast<int>(g_link.wifi_up().rssi),
                     static_cast<unsigned long>(st.rtt_us),
                     static_cast<unsigned long>(st.heap_free),
                     static_cast<unsigned>(st.tx_credit));
        } else {
            ESP_LOGW(kTag, "stats unavailable (link %s)", g_link.ready() ? "up" : "down");
        }
    }
}
