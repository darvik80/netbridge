#include "bw16_spi.h"

#include <cstring>

#include "task.h"

// The AmebaD HAL implements spi_slave_select() in spi_api.c but ships no
// declaration for it in the public headers.
extern "C" void spi_slave_select(spi_t *obj, ChipSelect slaveindex);

namespace {

constexpr size_t kMask = Bw16Spi::kRing - 1u;

} // namespace

bool Bw16Spi::init_hal() noexcept
{
    spi_.spi_idx = MBED_SPI1;
    spi_init(&spi_, PA_12, PA_13, PA_14, PA_15);
    spi_format(&spi_, 8, 0, 0);
    spi_frequency(&spi_, static_cast<int>(kSckHz));
    // SSI SER defaults to 0, which leaves CS0 deasserted; the STM32 slave
    // then ignores every clock edge.
    spi_slave_select(&spi_, CS_0);
    spi_irq_hook(&spi_, &Bw16Spi::irq_hook, reinterpret_cast<uint32_t>(this));
    return true;
}

bool Bw16Spi::init() noexcept
{
    if (initialized_) return true;
    done_ = xSemaphoreCreateBinary();
    if (done_ == nullptr) return false;

    init_hal();

    gpio_init(&ready_, PA_26);
    gpio_dir(&ready_, PIN_INPUT);
    // Pull-down: a floating READY reads as high and the master clocks forever
    // (ESP TWDT on netlink). Wired GPIO10→PA26 still drives the line.
    gpio_mode(&ready_, PullDown);

    initialized_ = true;
    return true;
}

bool Bw16Spi::write(const uint8_t* data, size_t len) noexcept
{
    const size_t used = tx_head_ - tx_tail_;
    if (len > kRing - used) return false;
    for (size_t i = 0; i < len; ++i) {
        tx_ring_[tx_head_ & kMask] = data[i];
        ++tx_head_;
    }
    return true;
}

size_t Bw16Spi::take_tx(uint8_t* dst, size_t cap) noexcept
{
    size_t n = tx_head_ - tx_tail_;
    if (n > cap) n = cap;
    for (size_t i = 0; i < n; ++i) {
        dst[i] = tx_ring_[tx_tail_ & kMask];
        ++tx_tail_;
    }
    return n;
}

bool Bw16Spi::transfer(const uint8_t*& rx, size_t& len) noexcept
{
    const size_t n = take_tx(tx_chunk_, kChunk);
    if (n < kChunk) std::memset(tx_chunk_ + n, 0, kChunk - n);

    // GDMA on this HAL completes the RX half before any byte is shifted
    // (the SSI DMA request level defaults to zero), which wedges every later
    // transfer in HAL_BUSY. The FIFO-interrupt stream path is slower but
    // reliable at this chunk size.
    const int32_t rc = spi_master_write_read_stream(
        &spi_, reinterpret_cast<char*>(tx_chunk_), reinterpret_cast<char*>(rx_chunk_), kChunk);
    if (rc != HAL_OK) {
        recover();
        return false;
    }

    if (xSemaphoreTake(done_, pdMS_TO_TICKS(200)) != pdTRUE) {
        recover();
        return false;
    }

    rx = rx_chunk_;
    len = kChunk;
    return true;
}

void Bw16Spi::recover() noexcept
{
    ++errors_;
    spi_free(&spi_);
    (void)xSemaphoreTake(done_, 0);
    init_hal();
}

void Bw16Spi::irq_hook(uint32_t id, SpiIrq)
{
    Bw16Spi* self = reinterpret_cast<Bw16Spi*>(id);
    if ((self->spi_.state & (SPI_STATE_RX_BUSY | SPI_STATE_TX_BUSY)) != 0u) return;

    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(self->done_, &woken);
    portYIELD_FROM_ISR(woken);
}
