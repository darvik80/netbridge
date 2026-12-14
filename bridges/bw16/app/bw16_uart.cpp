#include "bw16_uart.h"

bool Bw16Uart::init() noexcept
{
    serial_init(&serial_, PB_1, PB_2);
    serial_format(&serial_, 8, ParityNone, StopBits1);
    serial_baud(&serial_, static_cast<int>(kBaud));

    while (serial_readable(&serial_) != 0) (void)serial_getc(&serial_);

    serial_irq_handler(&serial_, &Bw16Uart::irq_entry, reinterpret_cast<uint32_t>(this));
    serial_irq_set(&serial_, RxIrq, 1);
    return true;
}

bool Bw16Uart::write(const uint8_t* data, size_t len) noexcept
{
    if (data == nullptr || len == 0) return false;
    for (size_t i = 0; i < len; ++i) serial_putc(&serial_, data[i]);
    return true;
}

bool Bw16Uart::ready_line() const noexcept
{
    return tail_.load(std::memory_order_relaxed) != head_.load(std::memory_order_acquire);
}

bool Bw16Uart::transfer(const uint8_t*& rx, size_t& len) noexcept
{
    const uint32_t head = head_.load(std::memory_order_acquire);
    uint32_t tail = tail_.load(std::memory_order_relaxed);
    const uint32_t avail = head - tail;
    if (avail == 0) {
        len = 0;
        return true;
    }

    size_t n = avail < kChunk ? avail : kChunk;
    for (size_t i = 0; i < n; ++i) rx_[i] = ring_[(tail + i) & kRingMask];
    tail_.store(tail + static_cast<uint32_t>(n), std::memory_order_release);

    rx = rx_;
    len = n;
    return true;
}

void Bw16Uart::irq_entry(uint32_t id, SerialIrq event)
{
    if (event != RxIrq) return;
    reinterpret_cast<Bw16Uart*>(id)->on_rx_irq();
}

void Bw16Uart::on_rx_irq() noexcept
{
    uint32_t head = head_.load(std::memory_order_relaxed);
    while (serial_readable(&serial_) != 0) {
        const uint8_t b = static_cast<uint8_t>(serial_getc(&serial_));
        const uint32_t tail = tail_.load(std::memory_order_acquire);
        const uint32_t next = (head + 1u) & kRingMask;
        if (next == tail) {
            ++drops_;
            continue;
        }
        ring_[head] = b;
        head = next;
    }
    head_.store(head, std::memory_order_release);
}
