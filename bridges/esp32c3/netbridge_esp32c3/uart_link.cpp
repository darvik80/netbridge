#include "uart_link.h"

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"

namespace {
constexpr const char* kTag = "uart.link";
constexpr uart_port_t kPort = UART_NUM_1;
constexpr int kRxRingBytes  = 8192;
constexpr int kTxRingBytes  = 8192;
} // namespace

bool UartLink::init(uint32_t baud) noexcept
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

    // Non-zero TX ring avoids short blocking writes stalling the bridge task.
    if (uart_driver_install(kPort, kRxRingBytes, kTxRingBytes, 0, nullptr, 0) != ESP_OK) {
        ESP_LOGE(kTag, "uart_driver_install failed");
        return false;
    }
    if (uart_param_config(kPort, &cfg) != ESP_OK) {
        ESP_LOGE(kTag, "uart_param_config failed");
        return false;
    }
    if (uart_set_pin(kPort, kTxPin, kRxPin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
        ESP_LOGE(kTag, "uart_set_pin TX=%d RX=%d failed", kTxPin, kRxPin);
        return false;
    }
    gpio_set_pull_mode(static_cast<gpio_num_t>(kRxPin), GPIO_PULLUP_ONLY);

    uart_flush_input(kPort);
    baud_ = baud;
    return true;
}

size_t UartLink::read(uint8_t* out, size_t cap) noexcept
{
    const int n = uart_read_bytes(kPort, out, static_cast<uint32_t>(cap), 0);
    return n > 0 ? static_cast<size_t>(n) : 0;
}

bool UartLink::write(const uint8_t* data, size_t len) noexcept
{
    if (!data || len == 0) return false;
    size_t off = 0;
    const TickType_t start = xTaskGetTickCount();
    while (off < len) {
        const int n = uart_write_bytes(kPort, data + off, len - off);
        if (n < 0) return false;
        off += static_cast<size_t>(n);
        if (off < len && (xTaskGetTickCount() - start) >= pdMS_TO_TICKS(1000)) return false;
    }
    return true;
}

bool UartLink::pending() const noexcept
{
    size_t n = 0;
    if (uart_get_buffered_data_len(kPort, &n) != ESP_OK) return false;
    return n > 0;
}

bool UartLink::set_baud(uint32_t baud) noexcept
{
    if (uart_wait_tx_done(kPort, pdMS_TO_TICKS(1000)) != ESP_OK) return false;
    if (uart_set_baudrate(kPort, baud) != ESP_OK) return false;
    uart_flush_input(kPort);
    baud_ = baud;
    return true;
}

void UartLink::flush() noexcept
{
    uart_flush_input(kPort);
}
