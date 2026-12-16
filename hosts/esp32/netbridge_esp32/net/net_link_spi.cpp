#include "net/net_link_spi.h"

#include <cstring>

#include "driver/gpio.h"
#include "esp_log.h"
#include "netlink/net_link_config.h"
#include "sdkconfig.h"

namespace {

constexpr const char* kTag = "netlink.spi";
constexpr spi_host_device_t kHost = CONFIG_NETBRIDGE_SPI_HOST == 3 ? SPI3_HOST : SPI2_HOST;
constexpr gpio_num_t kReadyPin = static_cast<gpio_num_t>(CONFIG_NETBRIDGE_SPI_READY_PIN);

} // namespace

bool NetLinkSpi::init(uint32_t) noexcept
{
    spi_bus_config_t bus{};
    bus.mosi_io_num = CONFIG_NETBRIDGE_SPI_MOSI_PIN;
    bus.miso_io_num = CONFIG_NETBRIDGE_SPI_MISO_PIN;
    bus.sclk_io_num = CONFIG_NETBRIDGE_SPI_SCK_PIN;
    bus.quadwp_io_num = -1;
    bus.quadhd_io_num = -1;
    bus.max_transfer_sz = static_cast<int>(kChunk * 2);

    spi_slave_interface_config_t slv{};
    slv.spics_io_num = CONFIG_NETBRIDGE_SPI_CS_PIN;
    slv.flags = 0;
    slv.queue_size = kSlots;
    slv.mode = 0;

    esp_err_t err = spi_slave_initialize(kHost, &bus, &slv, SPI_DMA_CH_AUTO);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "slave init: %s", esp_err_to_name(err));
        return false;
    }

    gpio_config_t ready{};
    ready.pin_bit_mask = 1ULL << kReadyPin;
    // INPUT_OUTPUT so gpio_get_level() reflects the driven value. Pure OUTPUT
    // mode returns 0 on read and made READY look broken (false MISMATCH).
    ready.mode = GPIO_MODE_INPUT_OUTPUT;
    ready.pull_up_en = GPIO_PULLUP_DISABLE;
    ready.pull_down_en = GPIO_PULLDOWN_DISABLE;
    ready.intr_type = GPIO_INTR_DISABLE;
    if ((err = gpio_config(&ready)) != ESP_OK) {
        ESP_LOGE(kTag, "READY GPIO: %s", esp_err_to_name(err));
        return false;
    }
    gpio_set_level(kReadyPin, 0);

    sck_hz_ = netlink::kSpiClockHz;
    for (int i = 0; i < kSlots; ++i) {
        trans_[i].tx_buffer = tx_buf_[i];
        trans_[i].rx_buffer = rx_buf_[i];
        trans_[i].user = reinterpret_cast<void*>(static_cast<uintptr_t>(i));
    }

    // Keep below typical Wi-Fi/LwIP priorities so a busy slave cannot monopolize
    // a core when the master clocks continuously (READY stuck high / noise).
    BaseType_t ok = xTaskCreate(task_entry, "netlink.spi", 3072, this, 10, nullptr);
    if (ok != pdPASS) {
        ESP_LOGE(kTag, "cannot start the SPI task");
        return false;
    }

    ESP_LOGI(kTag, "slave on host %d, SCK %d, MOSI %d, MISO %d, CS %d, READY %d",
             static_cast<int>(kHost), CONFIG_NETBRIDGE_SPI_SCK_PIN,
             CONFIG_NETBRIDGE_SPI_MOSI_PIN, CONFIG_NETBRIDGE_SPI_MISO_PIN,
             CONFIG_NETBRIDGE_SPI_CS_PIN, CONFIG_NETBRIDGE_SPI_READY_PIN);
    return true;
}

void NetLinkSpi::task_entry(void* arg) noexcept
{
    static_cast<NetLinkSpi*>(arg)->run();
}

void NetLinkSpi::run() noexcept
{
    arm_up_to(1);

    TickType_t last_stats = xTaskGetTickCount();
    uint32_t xfers = 0;
    uint32_t ready_hi_xfers = 0;

    for (;;) {
        spi_slave_transaction_t* t = nullptr;
        if (spi_slave_get_trans_result(kHost, &t, portMAX_DELAY) != ESP_OK || !t) {
            continue;
        }
        if (armed_ > 0) --armed_;
        publish(t);
        ++xfers;
        if (ready_level_) ++ready_hi_xfers;

        // While data is queued or in flight the master's whole four-slot queue
        // must stay covered; when idle a single armed chunk absorbs the probe.
        const bool pending = update_ready();
        arm_up_to(pending ? kSlots : 1);

        const TickType_t now = xTaskGetTickCount();
        if ((now - last_stats) >= pdMS_TO_TICKS(5000)) {
            const uint32_t tx_q = tx_head_ - tx_tail_;
            const uint32_t rx_q = rx_head_ - rx_tail_;
            const int want = ready_level_ ? 1 : 0;
            const int pin = gpio_get_level(kReadyPin);
            // Idle probe is ~2/s (500 ms). Thousands/s ⇒ master ignores READY.
            ESP_LOGD(kTag,
                     "READY gpio%d want=%d pin=%d%s xfer=%lu/5s (hi=%lu) txq=%lu rxq=%lu drop=%lu armed=%d",
                     static_cast<int>(kReadyPin), want, pin,
                     (want != pin) ? " MISMATCH" : "",
                     static_cast<unsigned long>(xfers),
                     static_cast<unsigned long>(ready_hi_xfers),
                     static_cast<unsigned long>(tx_q),
                     static_cast<unsigned long>(rx_q),
                     static_cast<unsigned long>(rx_dropped_),
                     armed_);
            xfers = 0;
            ready_hi_xfers = 0;
            last_stats = now;
        }
    }
}

bool NetLinkSpi::arm_one() noexcept
{
    const uint8_t idx = next_slot_;
    next_slot_ = static_cast<uint8_t>((next_slot_ + 1) % kSlots);

    uint8_t* const tx = tx_buf_[idx];
    const uint32_t avail = tx_head_ - tx_tail_;
    const size_t n = avail > kChunk ? kChunk : avail;
    for (size_t i = 0; i < n; ++i) {
        tx[i] = tx_ring_[(tx_tail_ + i) & kMask];
    }
    if (n < kChunk) std::memset(tx + n, 0, kChunk - n);

    spi_slave_transaction_t* const t = &trans_[idx];
    t->length = kChunk * 8;
    t->trans_len = 0;
    if (spi_slave_queue_trans(kHost, t, 0) != ESP_OK) {
        // Keep the slot rotation aligned with the queue: this slot stays free
        // and may still be in flight only if it was armed before, which the
        // rotation guarantees is not the case of the rejected queue call.
        next_slot_ = idx;
        return false;
    }

    tx_tail_ += n;
    has_data_[idx] = n > 0;
    return true;
}

void NetLinkSpi::arm_up_to(int target) noexcept
{
    while (armed_ < target) {
        if (!arm_one()) break;
        ++armed_;
    }
}

void NetLinkSpi::publish(spi_slave_transaction_t* t) noexcept
{
    const auto idx = reinterpret_cast<uintptr_t>(t->user);
    if (idx >= static_cast<uintptr_t>(kSlots)) return;

    has_data_[idx] = false;

    const size_t n = t->trans_len / 8u;
    if (n == 0) return;
    const size_t len = n > kChunk ? kChunk : n;
    const uint8_t* const rx = rx_buf_[idx];

    const uint32_t used = rx_head_ - rx_tail_;
    if (kRing - used < len) {
        const uint32_t drop = static_cast<uint32_t>(len) - (kRing - used);
        rx_tail_ += drop;
        rx_dropped_ += drop;
    }
    for (size_t i = 0; i < len; ++i) {
        rx_ring_[(rx_head_ + i) & kMask] = rx[i];
    }
    rx_head_ += static_cast<uint32_t>(len);
}

bool NetLinkSpi::update_ready() noexcept
{
    portENTER_CRITICAL(&mux_);
    bool pending = tx_head_ != tx_tail_;
    for (int i = 0; i < kSlots; ++i) pending = pending || has_data_[i];
    if (pending != ready_level_) {
        gpio_set_level(kReadyPin, pending ? 1 : 0);
        ready_level_ = pending;
    }
    portEXIT_CRITICAL(&mux_);
    return pending;
}

size_t NetLinkSpi::read(uint8_t* out, size_t cap) noexcept
{
    if (!out || cap == 0) return 0;
    const uint32_t used = rx_head_ - rx_tail_;
    const size_t n = used < cap ? used : cap;
    for (size_t i = 0; i < n; ++i) {
        out[i] = rx_ring_[(rx_tail_ + i) & kMask];
    }
    rx_tail_ += static_cast<uint32_t>(n);
    return n;
}

bool NetLinkSpi::write(const uint8_t* data, size_t len) noexcept
{
    if (!data || len == 0) return false;
    const uint32_t used = tx_head_ - tx_tail_;
    if (kRing - used < len) return false;
    for (size_t i = 0; i < len; ++i) {
        tx_ring_[(tx_head_ + i) & kMask] = data[i];
    }
    tx_head_ += static_cast<uint32_t>(len);
    update_ready();
    return true;
}

void NetLinkSpi::flush_rx() noexcept
{
    rx_tail_ = rx_head_;
}
