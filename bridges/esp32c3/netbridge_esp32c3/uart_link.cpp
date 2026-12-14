#include "uart_link.h"

#include "driver/uart.h"
#include "freertos/FreeRTOS.h"

namespace {
constexpr uart_port_t kPort = UART_NUM_1;
constexpr int kRxRingBytes  = 8192;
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

    if (uart_driver_install(kPort, kRxRingBytes, 0, 0, nullptr, 0) != ESP_OK) return false;
    if (uart_param_config(kPort, &cfg) != ESP_OK) return false;
    if (uart_set_pin(kPort, kTxPin, kRxPin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK)
        return false;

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
    const int n = uart_write_bytes(kPort, data, len);
    if (n != static_cast<int>(len)) return false;
    return uart_wait_tx_done(kPort, pdMS_TO_TICKS(1000)) == ESP_OK;
}

bool UartLink::set_baud(uint32_t baud) noexcept
{
    if (uart_wait_tx_done(kPort, pdMS_TO_TICKS(1000)) != ESP_OK) return false;
    if (uart_set_baudrate(kPort, baud) != ESP_OK) return false;
    uart_flush_input(kPort);
    baud_ = baud;
    return true;
}
