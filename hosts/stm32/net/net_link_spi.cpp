#include "net/net_link_spi.h"

#include <cstring>

#include "driver/pin.h"
#include "netlink/net_link_config.h"
#if defined(STM32H743xx)
#include "stm32h743xx.h"
#else
#include "stm32f4xx.h"
#endif

namespace {

constexpr uint8_t kAfSpi2 = 5;

constexpr Pin kPinNss {Pin::Port::B, 12};   // SPI2_NSS
constexpr Pin kPinSck {Pin::Port::B, 13};   // SPI2_SCK
constexpr Pin kPinMiso{Pin::Port::B, 14};   // SPI2_MISO
constexpr Pin kPinMosi{Pin::Port::C, 3};    // SPI2_MOSI (alternate pin; PB15 is not on the board header)
constexpr Pin kPinReady{Pin::Port::C, 0};   // wake line to the C3: high while TX is pending

constexpr uint8_t kIrqPriority = 14;

constexpr uint16_t kStageBytes = 512;    ///< One DMA buffer; two alternate via DBM.
constexpr uint16_t kTxFifoBytes = 16384; ///< Encoded stream waiting for the clock.
constexpr uint32_t kTxFifoMask = kTxFifoBytes - 1u;

// DMA1 cannot reach CCM/DTCM, where the owning NetLinkSpi object may live.
alignas(4) uint8_t g_rx_storage[DmaRxRing::kCapacity]
    __attribute__((section(".dma_bss")));
alignas(4) uint8_t g_tx_stage[2][kStageBytes]
    __attribute__((section(".dma_bss")));

// The stream ring is touched by the CPU only, so ordinary SRAM is fine.
uint8_t g_tx_fifo[kTxFifoBytes];

// SPI2_RX is DMA1 Stream3, SPI2_TX is DMA1 Stream4.
DMA_Stream_TypeDef* const kRxDma = DMA1_Stream3;
DMA_Stream_TypeDef* const kTxDma = DMA1_Stream4;

#if defined(STM32H743xx)
// DMAMUX1 channels follow the DMA1 stream index. SPI2_RX=39, SPI2_TX=40.
DMAMUX_Channel_TypeDef* const kRxMux = DMAMUX1_Channel3;
DMAMUX_Channel_TypeDef* const kTxMux = DMAMUX1_Channel4;
constexpr uint32_t kSpi2RxRequest = 39u;
constexpr uint32_t kSpi2TxRequest = 40u;
#else
constexpr uint32_t kChsel0 = 0u << 25;
#endif

constexpr uint32_t kRxFlags = DMA_LIFCR_CFEIF3 | DMA_LIFCR_CDMEIF3
                            | DMA_LIFCR_CTEIF3 | DMA_LIFCR_CHTIF3
                            | DMA_LIFCR_CTCIF3;
constexpr uint32_t kTxFlags = DMA_HIFCR_CFEIF4 | DMA_HIFCR_CDMEIF4
                            | DMA_HIFCR_CTEIF4 | DMA_HIFCR_CHTIF4
                            | DMA_HIFCR_CTCIF4;

#if defined(STM32H743xx)
volatile uint8_t& spi_rxdr() noexcept
{
    return *reinterpret_cast<volatile uint8_t*>(&SPI2->RXDR);
}

void clear_spi_errors() noexcept
{
    while (SPI2->SR & SPI_SR_RXP) {
        const uint8_t dropped = spi_rxdr();
        (void)dropped;
    }
    SPI2->IFCR = SPI_IFCR_OVRC | SPI_IFCR_MODFC | SPI_IFCR_UDRC;
}
#endif

} // namespace

NetLinkSpi* NetLinkSpi::s_active_ = nullptr;

NetLinkSpi::NetLinkSpi() noexcept : dma_rx_(g_rx_storage) {}

uint32_t NetLinkSpi::baud() const noexcept
{
    return netlink::kSpiClockHz;
}

void NetLinkSpi::init() noexcept
{
    s_active_ = this;

#if defined(STM32H743xx)
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOBEN | RCC_AHB4ENR_GPIOCEN;
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
    RCC->APB1LENR |= RCC_APB1LENR_SPI2EN;
    RCC->APB4ENR |= RCC_APB4ENR_SYSCFGEN;
    (void)RCC->APB1LENR;
    // PC3 is PC3_C on LQFP100. Keep the analog switch closed so the package
    // pin reaches SPI2_MOSI.
    SYSCFG->PMCR &= ~SYSCFG_PMCR_PC3SO;
    RCC->APB1LRSTR |= RCC_APB1LRSTR_SPI2RST;
    RCC->APB1LRSTR &= ~RCC_APB1LRSTR_SPI2RST;
#else
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN | RCC_AHB1ENR_DMA1EN;
    RCC->APB1ENR |= RCC_APB1ENR_SPI2EN;
    RCC->APB1RSTR |= RCC_APB1RSTR_SPI2RST;
    RCC->APB1RSTR &= ~RCC_APB1RSTR_SPI2RST;
#endif

    kPinNss.configure_af(kAfSpi2, Pin::Speed::VeryHigh, Pin::Pull::Up);
    kPinSck.configure_af(kAfSpi2, Pin::Speed::VeryHigh, Pin::Pull::Down);
    kPinMiso.configure_af(kAfSpi2, Pin::Speed::VeryHigh);
    kPinMosi.configure_af(kAfSpi2, Pin::Speed::VeryHigh, Pin::Pull::Down);

    // The wake line starts low: the C3 clocks only after the first queued byte.
    kPinReady.configure(Pin::Mode::Output, Pin::Speed::Low);
    apply_ready();

#if defined(STM32H743xx)
    // Slave, mode 0, 8-bit, MSB first, hardware NSS. TSIZE 0 is an endless
    // stream; FTHLV 0 makes each byte one DMA request.
    SPI2->CR1 = 0;
    SPI2->CFG1 = (7u << SPI_CFG1_DSIZE_Pos) | SPI_CFG1_RXDMAEN | SPI_CFG1_TXDMAEN;
    SPI2->CFG2 = 0;
    SPI2->CR2 = 0;
    SPI2->IER = SPI_IER_OVRIE | SPI_IER_MODFIE | SPI_IER_UDRIE;
    clear_spi_errors();
#else
    // Slave, mode 0, 8-bit, MSB first, hardware NSS input (SSM = SSOE = 0).
    SPI2->CR1 = 0;
    SPI2->CR2 = SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN | SPI_CR2_ERRIE;
    (void)SPI2->SR;   // read SR then DR clears a stale OVR before SPE
    (void)SPI2->DR;
#endif

    dma_rx_.reset();
    init_rx_dma();
    start_rx_dma();

    std::memset(g_tx_fifo, 0, sizeof g_tx_fifo);
    std::memset(g_tx_stage, 0, sizeof g_tx_stage);
    tx_head_ = 0;
    tx_tail_ = 0;
    init_tx_dma();

    SPI2->CR1 |= SPI_CR1_SPE;

    NVIC_SetPriority(SPI2_IRQn, kIrqPriority);
    NVIC_EnableIRQ(SPI2_IRQn);
    NVIC_SetPriority(DMA1_Stream4_IRQn, kIrqPriority);
    NVIC_EnableIRQ(DMA1_Stream4_IRQn);
}

void NetLinkSpi::init_rx_dma() noexcept
{
    stop_rx_dma();
    DMA1->LIFCR = kRxFlags;

#if defined(STM32H743xx)
    kRxMux->CCR = kSpi2RxRequest;
    kRxDma->PAR = reinterpret_cast<uint32_t>(&SPI2->RXDR);
    kRxDma->CR = DMA_SxCR_MINC | DMA_SxCR_CIRC | DMA_SxCR_PL_0 | DMA_SxCR_PL_1;
#else
    kRxDma->PAR = reinterpret_cast<uint32_t>(&SPI2->DR);
    kRxDma->CR = kChsel0 | DMA_SxCR_MINC | DMA_SxCR_CIRC
               | DMA_SxCR_PL_0 | DMA_SxCR_PL_1;
#endif
    kRxDma->M0AR = reinterpret_cast<uint32_t>(g_rx_storage);
    kRxDma->NDTR = dma_rx_.capacity();
}

void NetLinkSpi::start_rx_dma() noexcept
{
    kRxDma->NDTR = dma_rx_.capacity();
    DMA1->LIFCR = kRxFlags;
    kRxDma->CR |= DMA_SxCR_EN;
}

void NetLinkSpi::stop_rx_dma() noexcept
{
    kRxDma->CR &= ~DMA_SxCR_EN;
    while (kRxDma->CR & DMA_SxCR_EN)
        ;
}

void NetLinkSpi::init_tx_dma() noexcept
{
    kTxDma->CR = 0;
    while (kTxDma->CR & DMA_SxCR_EN)
        ;
    DMA1->HIFCR = kTxFlags;

#if defined(STM32H743xx)
    kTxMux->CCR = kSpi2TxRequest;
    kTxDma->PAR = reinterpret_cast<uint32_t>(&SPI2->TXDR);
    kTxDma->CR = DMA_SxCR_DIR_0 | DMA_SxCR_MINC | DMA_SxCR_CIRC
               | DMA_SxCR_DBM | DMA_SxCR_TCIE
               | DMA_SxCR_PL_0 | DMA_SxCR_PL_1;
#else
    kTxDma->PAR = reinterpret_cast<uint32_t>(&SPI2->DR);
    kTxDma->CR = kChsel0 | DMA_SxCR_DIR_0 | DMA_SxCR_MINC | DMA_SxCR_CIRC
               | DMA_SxCR_DBM | DMA_SxCR_TCIE
               | DMA_SxCR_PL_0 | DMA_SxCR_PL_1;
#endif
    kTxDma->M0AR = reinterpret_cast<uint32_t>(g_tx_stage[0]);
    kTxDma->M1AR = reinterpret_cast<uint32_t>(g_tx_stage[1]);
    kTxDma->NDTR = kStageBytes;
    kTxDma->CR |= DMA_SxCR_EN;
}

void NetLinkSpi::fill_stage(uint8_t idx) noexcept
{
    uint8_t* const dst = g_tx_stage[idx];
    const uint32_t tail = tx_tail_;
    const uint32_t avail = tx_head_ - tail;
    const uint16_t n = avail > kStageBytes ? kStageBytes
                                           : static_cast<uint16_t>(avail);

    for (uint16_t i = 0; i < n; ++i) {
        dst[i] = g_tx_fifo[(tail + i) & kTxFifoMask];
    }
    // Padding keeps the byte pipe alive; 0x00 is the COBS delimiter.
    std::memset(dst + n, 0, kStageBytes - n);

    __DMB();
    tx_tail_ = tail + n;

    ready_gate_.stage_loaded(idx, n != 0);
    ready_gate_.fifo_pending(tx_head_ != tx_tail_);
    apply_ready();
}

void NetLinkSpi::apply_ready() noexcept
{
    kPinReady.write(ready_gate_.ready());
}

bool NetLinkSpi::write(const uint8_t* data, uint16_t len) noexcept
{
    if (!data || len == 0) return false;

    const uint32_t head = tx_head_;
    const uint32_t used = head - tx_tail_;
    if (kTxFifoBytes - used < len) return false;

    for (uint16_t i = 0; i < len; ++i) {
        g_tx_fifo[(head + i) & kTxFifoMask] = data[i];
    }
    __DMB();
    tx_head_ = head + len;

    ready_gate_.fifo_pending(tx_head_ != tx_tail_);
    apply_ready();
    return true;
}

void NetLinkSpi::poll_rx() noexcept
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    sync_rx_dma();
    __set_PRIMASK(primask);
}

void NetLinkSpi::sync_rx_dma() noexcept
{
    const bool full_lap = (DMA1->LISR & DMA_LISR_TCIF3) != 0;
    dma_rx_.sync(static_cast<uint16_t>(kRxDma->NDTR), full_lap);
    DMA1->LIFCR = kRxFlags;
}

bool NetLinkSpi::getc(uint8_t& out) noexcept
{
    char c = 0;
    if (!dma_rx_.pop(c)) return false;
    out = static_cast<uint8_t>(c);
    return true;
}

void NetLinkSpi::flush_rx() noexcept
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    stop_rx_dma();
    dma_rx_.reset();
#if defined(STM32H743xx)
    clear_spi_errors();
#else
    (void)SPI2->SR;   // read SR then DR clears a latched OVR
    (void)SPI2->DR;
#endif
    start_rx_dma();
    __set_PRIMASK(primask);
}

void NetLinkSpi::rx_isr() noexcept
{
#if defined(STM32H743xx)
    const uint32_t sr = SPI2->SR;
    if (sr & (SPI_SR_OVR | SPI_SR_MODF | SPI_SR_UDR)) {
        clear_spi_errors();
        ++rx_errors_;
    }
#else
    const uint32_t sr = SPI2->SR;
    if (sr & (SPI_SR_OVR | SPI_SR_MODF)) {
        (void)SPI2->DR;
        (void)SPI2->SR;
        ++rx_errors_;
    }
#endif
}

void NetLinkSpi::handle_isr() noexcept
{
    if (s_active_) s_active_->rx_isr();
}

void NetLinkSpi::tx_isr() noexcept
{
    DMA1->HIFCR = kTxFlags;
    if (!s_active_) return;

    // The controller has already swapped buffers: CT names the next stage, so
    // the other one has left the shifter and is free to be refilled.
    const bool current_is_second = (kTxDma->CR & DMA_SxCR_CT) != 0;
    const uint8_t retired = current_is_second ? 0u : 1u;
    s_active_->ready_gate_.stage_clocked(retired);
    s_active_->fill_stage(retired);
}

extern "C" void SPI2_IRQHandler()
{
    NetLinkSpi::handle_isr();
}

extern "C" void DMA1_Stream4_IRQHandler()
{
    NetLinkSpi::tx_isr();
}
