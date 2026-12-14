#include "net/net_link_uart.h"

#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "sdkconfig.h"

namespace {

constexpr uart_port_t kPort = static_cast<uart_port_t>(CONFIG_NETBRIDGE_UART_PORT);
constexpr const char* kTag = "netlink.uart";

} // namespace

bool NetLinkUart::init(uint32_t baud) noexcept
{
    const uart_config_t cfg = {
        .baud_rate  = static_cast<int>(baud),
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 0,
        .source_clk = UART_SCLK_DEFAULT,
    };

    esp_err_t err = uart_driver_install(kPort, CONFIG_NETBRIDGE_UART_RX_RING_BYTES, 0, 0,
                                        nullptr, 0);
    if (err == ESP_ERR_INVALID_STATE) {
        // Re-init after a soft restart: keep the installed driver, just go on.
        err = ESP_OK;
    }
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "driver install: %s", esp_err_to_name(err));
        return false;
    }
    if ((err = uart_param_config(kPort, &cfg)) != ESP_OK) {
        ESP_LOGE(kTag, "param config: %s", esp_err_to_name(err));
        return false;
    }
    if ((err = uart_set_pin(kPort, CONFIG_NETBRIDGE_UART_TX_PIN, CONFIG_NETBRIDGE_UART_RX_PIN,
                            UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE)) != ESP_OK) {
        ESP_LOGE(kTag, "set pins: %s", esp_err_to_name(err));
        return false;
    }

    uart_flush_input(kPort);
    baud_ = baud;
    ESP_LOGI(kTag, "port %d TX %d RX %d at %lu baud", static_cast<int>(kPort),
             CONFIG_NETBRIDGE_UART_TX_PIN, CONFIG_NETBRIDGE_UART_RX_PIN,
             static_cast<unsigned long>(baud));
    return true;
}

size_t NetLinkUart::read(uint8_t* out, size_t cap) noexcept
{
    if (!out || cap == 0) return 0;
    const int n = uart_read_bytes(kPort, out, static_cast<uint32_t>(cap), 0);
    return n > 0 ? static_cast<size_t>(n) : 0;
}

bool NetLinkUart::write(const uint8_t* data, size_t len) noexcept
{
    if (!data || len == 0) return false;
    const int n = uart_write_bytes(kPort, data, len);
    if (n != static_cast<int>(len)) return false;
    return uart_wait_tx_done(kPort, pdMS_TO_TICKS(1000)) == ESP_OK;
}

void NetLinkUart::flush_rx() noexcept
{
    uart_flush_input(kPort);
}

bool NetLinkUart::set_baud(uint32_t baud) noexcept
{
    if (uart_wait_tx_done(kPort, pdMS_TO_TICKS(1000)) != ESP_OK) return false;
    if (uart_set_baudrate(kPort, baud) != ESP_OK) return false;
    uart_flush_input(kPort);
    baud_ = baud;
    return true;
}
