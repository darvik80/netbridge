#include "net/net_link_uart.h"

#include "driver/pin.h"
#include "driver/uart.h"
#include "netlink/net_link_proto.h"
#if defined(STM32H743xx)
#include "stm32h743xx.h"
#else
#include "stm32f4xx.h"
#endif

namespace {

#if defined(STM32H743xx)
constexpr uint32_t kPclk1Hz = 100'000'000u;  // APB1 after the 400 MHz clock plan
#else
constexpr uint32_t kPclk1Hz = 42'000'000u;   // APB1 clock (same domain as USART3)
#endif
constexpr uint32_t kBootBaud = netlink::kDefaultBaud;

constexpr Uart   kUart{Uart::Instance::Usart3, kPclk1Hz};
constexpr Pin    kPinTx{Pin::Port::B, 10};   // USART3_TX
constexpr Pin    kPinRx{Pin::Port::B, 11};   // USART3_RX
constexpr uint8_t kAf = 7;                   // AF7 = USART3 on PB10/PB11

constexpr uint8_t kIrqPriority = 14;

alignas(4) uint8_t g_rx_storage[DmaRxRing::kCapacity]
    __attribute__((section(".dma_bss")));

#if defined(STM32H743xx)
// USART3_RX request 45 on DMAMUX1. Stream 1 keeps the same flag bits as the F407 path.
DMA_Stream_TypeDef* const kDma = DMA1_Stream1;
DMAMUX_Channel_TypeDef* const kMux = DMAMUX1_Channel1;
constexpr uint32_t kUsart3RxRequest = 45u;
constexpr uint32_t kDmaFlags = DMA_LIFCR_CTCIF1 | DMA_LIFCR_CHTIF1
                             | DMA_LIFCR_CTEIF1 | DMA_LIFCR_CDMEIF1
                             | DMA_LIFCR_CFEIF1;
#else
// USART3_RX is a fixed DMA1 request: stream 1, channel 4 (RM0090 mapping).
DMA_Stream_TypeDef* const kDma = DMA1_Stream1;
constexpr uint32_t kDmaChannelSel = 4u << 25;   // CHSEL = 4
constexpr uint32_t kDmaFlags = DMA_LIFCR_CTCIF1 | DMA_LIFCR_CHTIF1
                             | DMA_LIFCR_CTEIF1 | DMA_LIFCR_CDMEIF1
                             | DMA_LIFCR_CFEIF1;
#endif

void clear_rx_errors() noexcept
{
#if defined(STM32H743xx)
    USART3->ICR = USART_ICR_IDLECF | USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
#else
    (void)USART3->SR;
    (void)USART3->DR;
#endif
}

} // namespace

NetLinkUart* NetLinkUart::s_active_ = nullptr;

NetLinkUart::NetLinkUart() noexcept : dma_rx_(g_rx_storage) {}

void NetLinkUart::init() noexcept
{
    s_active_ = this;

#if defined(STM32H743xx)
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOBEN;
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
    RCC->APB1LENR |= RCC_APB1LENR_USART3EN;
    (void)RCC->APB1LENR;
#else
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_DMA1EN;
    RCC->APB1ENR |= RCC_APB1ENR_USART3EN;
#endif

    kPinTx.configure_af(kAf, Pin::Speed::VeryHigh);
    kPinRx.configure_af(kAf, Pin::Speed::VeryHigh, Pin::Pull::Up);

    dma_rx_.reset();
    init_dma();
    kUart.begin(kBootBaud, Uart::RxMode::Dma);
    baud_ = kBootBaud;
    clear_rx_errors();
    start_dma();

    NVIC_SetPriority(USART3_IRQn, kIrqPriority);
    NVIC_EnableIRQ(USART3_IRQn);
}

void NetLinkUart::init_dma() noexcept
{
    stop_dma();

#if defined(STM32H743xx)
    kMux->CCR = kUsart3RxRequest;
    kDma->CR = DMA_SxCR_MINC | DMA_SxCR_CIRC;
    kDma->PAR = reinterpret_cast<uint32_t>(&USART3->RDR);
#else
    kDma->CR = kDmaChannelSel | DMA_SxCR_MINC | DMA_SxCR_CIRC;
    kDma->PAR = reinterpret_cast<uint32_t>(&USART3->DR);
#endif
    DMA1->LIFCR = kDmaFlags;
}

void NetLinkUart::start_dma() noexcept
{
    stop_dma();
    kDma->M0AR = reinterpret_cast<uint32_t>(dma_rx_.buffer());
    kDma->NDTR = dma_rx_.capacity();
    DMA1->LIFCR = kDmaFlags;
    kDma->CR |= DMA_SxCR_EN;
}

void NetLinkUart::stop_dma() noexcept
{
    kDma->CR &= ~DMA_SxCR_EN;
    while (kDma->CR & DMA_SxCR_EN)
        ;
}

void NetLinkUart::sync_dma() noexcept
{
    const bool full_lap = (DMA1->LISR & DMA_LISR_TCIF1) != 0;
    dma_rx_.sync(static_cast<uint16_t>(kDma->NDTR), full_lap);
    DMA1->LIFCR = kDmaFlags;
}

void NetLinkUart::set_baud(uint32_t baud) noexcept
{
    baud_ = baud;
    kUart.set_baud(baud);
}

bool NetLinkUart::write(const uint8_t* data, uint16_t len) noexcept
{
    kUart.write(reinterpret_cast<const char*>(data), len);
    return true;
}

void NetLinkUart::flush_rx() noexcept
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    stop_dma();
    dma_rx_.reset();
    clear_rx_errors();
    start_dma();
    __set_PRIMASK(primask);
}

void NetLinkUart::poll_rx() noexcept
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    sync_dma();
    __set_PRIMASK(primask);
}

bool NetLinkUart::getc(uint8_t& out) noexcept
{
    char c = 0;
    if (!dma_rx_.pop(c)) return false;
    out = static_cast<uint8_t>(c);
    return true;
}

void NetLinkUart::rx_isr() noexcept
{
#if defined(STM32H743xx)
    const uint32_t sr = USART3->ISR;
    if (sr & (USART_ISR_IDLE | USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE)) {
        clear_rx_errors();
        sync_dma();
    }
#else
    const uint32_t sr = USART3->SR;
    if (sr & (USART_SR_IDLE | USART_SR_ORE | USART_SR_FE | USART_SR_NE)) {
        (void)USART3->DR;
        sync_dma();
    }
#endif
}

void NetLinkUart::handle_isr() noexcept
{
    if (s_active_) s_active_->rx_isr();
}
