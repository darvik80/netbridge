#ifndef NET_NET_LINK_UART_H
#define NET_NET_LINK_UART_H

#include <cstdint>

#include "utils/dma_rx_ring.h"

/**
 * @brief USART3 transport of the STM32 <-> ESP32-C3 netlink.
 *
 * PB10 (TX) / PB11 (RX), AF7, 8N1. RX is a circular DMA1 Stream1 / Channel 4
 * stream into an 8 KiB ring; the USART IDLE interrupt marks each burst end so the
 * CPU sees one interrupt per gap. TX is DMA and returns once the frame is
 * queued. A baud change still waits for TC, so BRR is rewritten only after
 * the last byte has left the shifter.
 *
 * The class is free of the OS; the net thread owns it and the ISR body forwards
 * from USART3_IRQHandler.
 */
class NetLinkUart {
public:
    /** @brief The line rate is negotiated over the Baud request. */
    static constexpr bool kRateSwitchable = true;

    NetLinkUart() noexcept;

    /** @brief Enable clocks, route PB10/PB11, arm DMA RX and become the ISR target. */
    void init() noexcept;

    /** @brief Queue @p len bytes on the TX DMA stream. Returns before the last bit leaves. */
    bool write(const uint8_t* data, uint16_t len) noexcept;

    /** @brief Discard every buffered byte and any latched overrun. */
    void flush_rx() noexcept;

    /** @brief Pop one buffered byte. */
    bool getc(uint8_t& out) noexcept;

    /** @brief Sync the DMA ring with the stream position; call before draining. */
    void poll_rx() noexcept;

    /** @brief Change the line rate; the peer must switch in the same step. */
    void set_baud(uint32_t baud) noexcept;

    /** @brief Current line rate in bit/s. */
    uint32_t baud() const noexcept { return baud_; }

    /** @brief Bytes the DMA overwrote before the consumer read them. */
    uint32_t rx_dropped() const noexcept { return dma_rx_.dropped(); }

    /** @brief Handle the USART3 interrupt (burst end, errors). */
    void rx_isr() noexcept;

    /** @brief Forward the USART3 interrupt to the active transport. */
    static void handle_isr() noexcept;

private:
    static NetLinkUart* s_active_;

    void init_dma() noexcept;
    void start_dma() noexcept;
    void stop_dma() noexcept;
    void sync_dma() noexcept;
    void init_tx_dma() noexcept;
    void wait_tx_idle() noexcept;
    bool tx_busy() const noexcept;

    DmaRxRing dma_rx_;
    uint32_t  baud_ = 115200u;   // netlink::kDefaultBaud; init() re-applies it.
    bool      tx_armed_ = false;
};

#endif
