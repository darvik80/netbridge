#ifndef NET_NET_LINK_SPI_H
#define NET_NET_LINK_SPI_H

#include <cstdint>

#include "net/tx_ready_gate.h"
#include "utils/dma_rx_ring.h"

/**
 * @brief SPI transport of the STM32 <-> ESP32-C3 netlink.
 *
 * The ESP32-C3 is the SPI master: it clocks fixed 1 KiB chunks and opens a
 * fresh chip-select frame for each one. This side is a full-duplex slave on
 * SPI2 (PB12 NSS, PB13 SCK, PB14 MISO, PC3 MOSI, AF5), so the link is a byte
 * pipe: intervals the master leaves unclocked simply carry no bytes.
 *
 * RX is a circular DMA1 Stream3 stream into an 8 KiB ring. TX is a software
 * stream ring drained by a double-buffered circular DMA1 Stream4; every time a
 * 512-byte stage completes, its interrupt refills it with queued bytes and pads
 * the rest with delimiters, so a stage is always ready before the master
 * reaches it.
 *
 * The READY output (PC0) tells the master that bytes are still queued: it
 * stays high until the FIFO and both DMA stages are empty, so the master can
 * stop clocking in idle without truncating a frame.
 *
 * The class is free of the OS; the net thread owns it and the ISRs forward
 * from SPI2_IRQHandler and DMA1_Stream4_IRQHandler.
 */
class NetLinkSpi {
public:
    /** @brief The clock is owned by the ESP32-C3 master. */
    static constexpr bool kRateSwitchable = false;

    NetLinkSpi() noexcept;

    /** @brief Enable clocks, route the AF5 pins, arm both DMA streams. */
    void init() noexcept;

    /** @brief Queue @p len encoded bytes; false when the TX stream is full. */
    bool write(const uint8_t* data, uint16_t len) noexcept;

    /** @brief Discard every buffered byte and any latched overrun. */
    void flush_rx() noexcept;

    /** @brief Pop one buffered byte. */
    bool getc(uint8_t& out) noexcept;

    /** @brief Sync the RX DMA ring with the stream position. */
    void poll_rx() noexcept;

    /** @brief No-op: the SPI clock is fixed and owned by the master. */
    void set_baud(uint32_t) noexcept {}

    /** @brief Nominal SCK rate for diagnostics. */
    uint32_t baud() const noexcept;

    /** @brief Bytes the DMA overwrote before the consumer read them. */
    uint32_t rx_dropped() const noexcept { return dma_rx_.dropped(); }

    /** @brief Handle the SPI2 interrupt (overrun). */
    void rx_isr() noexcept;

    /** @brief Forward the SPI2 interrupt to the active transport. */
    static void handle_isr() noexcept;

    /** @brief Refill the retired TX stage from the stream ring. */
    static void tx_isr() noexcept;

private:
    static NetLinkSpi* s_active_;

    void init_rx_dma() noexcept;
    void init_tx_dma() noexcept;
    void start_rx_dma() noexcept;
    void stop_rx_dma() noexcept;
    void sync_rx_dma() noexcept;
    void fill_stage(uint8_t idx) noexcept;
    void apply_ready() noexcept;

    DmaRxRing dma_rx_;

    // TX stream ring: written by the net thread, drained by the DMA ISR.
    volatile uint32_t tx_head_ = 0;
    volatile uint32_t tx_tail_ = 0;
    net::TxReadyGate ready_gate_;
    uint32_t rx_errors_ = 0;
};

#endif
