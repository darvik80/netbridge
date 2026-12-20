#include "spi_link.h"

#include <cstring>

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"

namespace {
constexpr const char* kTag = "spi.link";
constexpr spi_host_device_t kHost = SPI2_HOST;

uint32_t now_ms() noexcept
{
    return static_cast<uint32_t>(esp_timer_get_time() / 1000);
}
} // namespace

bool SpiLink::init(uint32_t sck_hz) noexcept
{
    spi_bus_config_t bus{};
    bus.mosi_io_num = kMosiPin;
    bus.miso_io_num = kMisoPin;
    bus.sclk_io_num = kSckPin;
    bus.quadwp_io_num = -1;
    bus.quadhd_io_num = -1;
    bus.max_transfer_sz = kChunk * 2;

    esp_err_t err = spi_bus_initialize(kHost, &bus, SPI_DMA_CH_AUTO);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "bus init: %s", esp_err_to_name(err));
        return false;
    }

    spi_device_interface_config_t cfg{};
    cfg.clock_speed_hz = static_cast<int>(sck_hz);
    cfg.mode = 0;
    cfg.spics_io_num = kCsPin;
    cfg.queue_size = kSlots;

    err = spi_bus_add_device(kHost, &cfg, &dev_);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "add device: %s", esp_err_to_name(err));
        return false;
    }

    gpio_config_t ready{};
    ready.pin_bit_mask = 1ULL << kReadyPin;
    ready.mode = GPIO_MODE_INPUT;
    ready.pull_up_en = GPIO_PULLUP_DISABLE;
    ready.pull_down_en = GPIO_PULLDOWN_ENABLE;
    ready.intr_type = GPIO_INTR_DISABLE;
    err = gpio_config(&ready);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "READY GPIO: %s", esp_err_to_name(err));
        return false;
    }

    sck_hz_ = sck_hz;
    enabled_ = true;
    for (int i = 0; i < kSlots; ++i)
        std::memset(tx_buf_[i], 0, kChunk);

    // The first poll decides whether to clock; a probe is due immediately so a
    // link with an unwired READY still starts.
    last_probe_ms_ = now_ms() - kProbeMs;
    return true;
}

void SpiLink::set_enabled(bool on) noexcept
{
    enabled_ = on;
    if (!on) {
        tx_head_ = tx_tail_;
        last_probe_ms_ = now_ms();
    }
}

void SpiLink::flush() noexcept
{
    tx_head_ = tx_tail_ = 0;
    rx_head_ = rx_tail_ = 0;
}

void SpiLink::poll() noexcept
{
    for (;;) {
        spi_transaction_t* t = nullptr;
        if (spi_device_get_trans_result(dev_, &t, 0) != ESP_OK || !t) break;
        service(t);
    }
    if (enabled_) pump(now_ms());
}

void SpiLink::service(spi_transaction_t* t) noexcept
{
    if (t == nullptr) return;

    const auto idx = reinterpret_cast<uintptr_t>(t->user);
    if (idx >= static_cast<uintptr_t>(kSlots)) return;
    const uint8_t* const rx = rx_buf_[idx];

    // queue_one() refuses a transfer unless the ring can hold every in-flight
    // chunk. Dropping here would tear a TCP segment and the sender would sit
    // on the 3 s retransmission timeout.
    {
        const uint32_t used = rx_head_ - rx_tail_;
        if (kRing - used < kChunk) {
            rx_dropped_ += kChunk;
            busy_[idx] = false;
            if (outstanding_ != 0) --outstanding_;
            return;
        }
        for (size_t i = 0; i < kChunk; ++i) {
            rx_ring_[(rx_head_ + i) & kMask] = rx[i];
        }
        rx_head_ += kChunk;
    }

    busy_[idx] = false;
    if (outstanding_ != 0) --outstanding_;
}

uint32_t SpiLink::rx_room() const noexcept
{
    const uint32_t used = rx_head_ - rx_tail_;
    const uint32_t inflight = outstanding_ * static_cast<uint32_t>(kChunk);
    if (used + inflight >= kRing) return 0;
    return kRing - used - inflight;
}

void SpiLink::pump(uint32_t now) noexcept
{
    const bool ready = gpio_get_level(static_cast<gpio_num_t>(kReadyPin)) != 0;
    const bool tx_pending = tx_head_ != tx_tail_;

    if (ready || tx_pending) {
        // Leave the slave paused while the ring cannot take another chunk.
        // Clocking anyway overwrites unread bytes.
        while (outstanding_ < kSlots && rx_room() >= kChunk && queue_one())
            ;
        return;
    }

    if (outstanding_ == 0 && rx_room() >= kChunk && (now - last_probe_ms_) >= kProbeMs) {
        last_probe_ms_ = now;
        (void)queue_one();
    }
}

bool SpiLink::queue_one() noexcept
{
    uint8_t idx = kSlots;
    for (uint8_t i = 0; i < kSlots; ++i) {
        if (!busy_[i]) {
            idx = i;
            break;
        }
    }
    if (idx == kSlots) return false;

    uint8_t* const tx = tx_buf_[idx];
    const uint32_t avail = tx_head_ - tx_tail_;
    const size_t n = avail > kChunk ? kChunk : avail;
    for (size_t i = 0; i < n; ++i) {
        tx[i] = tx_ring_[(tx_tail_ + i) & kMask];
    }
    std::memset(tx + n, 0, kChunk - n);
    tx_tail_ += n;

    spi_transaction_t* const t = &trans_[idx];
    t->length = kChunk * 8;
    t->tx_buffer = tx;
    t->rx_buffer = rx_buf_[idx];
    t->user = reinterpret_cast<void*>(static_cast<uintptr_t>(idx));
    if (spi_device_queue_trans(dev_, t, 0) != ESP_OK) {
        tx_tail_ -= n;
        return false;
    }

    busy_[idx] = true;
    ++outstanding_;
    return true;
}

size_t SpiLink::read(uint8_t* out, size_t cap) noexcept
{
    if (!out || cap == 0) return 0;
    const uint32_t used = rx_head_ - rx_tail_;
    const size_t n = used < cap ? used : cap;
    for (size_t i = 0; i < n; ++i) {
        out[i] = rx_ring_[(rx_tail_ + i) & kMask];
    }
    rx_tail_ += n;
    return n;
}

bool SpiLink::write(const uint8_t* data, size_t len) noexcept
{
    if (!data || len == 0) return false;
    const uint32_t used = tx_head_ - tx_tail_;
    if (kRing - used < len) return false;

    for (size_t i = 0; i < len; ++i) {
        tx_ring_[(tx_head_ + i) & kMask] = data[i];
    }
    tx_head_ += len;
    return true;
}
