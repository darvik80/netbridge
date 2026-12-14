#include "net/net_link_uart.h"

#include "driver/pin.h"
#include "driver/uart.h"
#include "netlink/net_link_proto.h"
#include "stm32f4xx.h"

namespace {

constexpr uint32_t kPclk1Hz = 42'000'000u;   // APB1 clock (same domain as USART3)
constexpr uint32_t kBootBaud = netlink::kDefaultBaud;

constexpr Uart   kUart{Uart::Instance::Usart3, kPclk1Hz};
constexpr Pin    kPinTx{Pin::Port::B, 10};   // USART3_TX
constexpr Pin    kPinRx{Pin::Port::B, 11};   // USART3_RX
constexpr uint8_t kAf = 7;                   // AF7 = USART3 on PB10/PB11

// 14 keeps the ISR above the RTOS tick (254) and PendSV (255). The context
// switch itself is deferred, so signaling an event from the handler is safe.
constexpr uint8_t kIrqPriority = 14;

// DMA1 cannot reach CCM RAM, where the owning NetLinkUart object lives.
alignas(4) uint8_t g_rx_storage[DmaRxRing::kCapacity]
    __attribute__((section(".dma_bss")));

// USART3_RX is a fixed DMA1 request: stream 1, channel 4 (RM0090 mapping).
DMA_Stream_TypeDef* const kDma = DMA1_Stream1;
constexpr uint32_t kDmaChannelSel = 4u << 25;   // CHSEL = 4
constexpr uint32_t kDmaFlags = DMA_LIFCR_CTCIF1 | DMA_LIFCR_CHTIF1
                             | DMA_LIFCR_CTEIF1 | DMA_LIFCR_CDMEIF1
                             | DMA_LIFCR_CFEIF1;

} // namespace

NetLinkUart* NetLinkUart::s_active_ = nullptr;

NetLinkUart::NetLinkUart() noexcept : dma_rx_(g_rx_storage) {}

void NetLinkUart::init() noexcept
{
    s_active_ = this;

    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_DMA1EN;
    RCC->APB1ENR |= RCC_APB1ENR_USART3EN;

    kPinTx.configure_af(kAf, Pin::Speed::VeryHigh);
    kPinRx.configure_af(kAf, Pin::Speed::VeryHigh, Pin::Pull::Up);   // idle-high line

    dma_rx_.reset();
    init_dma();
    kUart.begin(kBootBaud, Uart::RxMode::Dma);
    baud_ = kBootBaud;
    (void)USART3->SR;   // drop a latched IDLE/ORE before the first burst
    (void)USART3->DR;
    start_dma();

    NVIC_SetPriority(USART3_IRQn, kIrqPriority);
    NVIC_EnableIRQ(USART3_IRQn);
}

void NetLinkUart::init_dma() noexcept
{
    stop_dma();

    // 8-bit peripheral and memory transfers, memory increment, circular,
    // peripheral-to-memory. No transfer interrupts: the USART IDLE IRQ syncs
    // the ring, and the stream's TC flag is inspected there.
    kDma->CR = kDmaChannelSel | DMA_SxCR_MINC | DMA_SxCR_CIRC;
    kDma->PAR = reinterpret_cast<uint32_t>(&USART3->DR);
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
    (void)USART3->SR;   // read SR then DR clears IDLE and a latched ORE
    (void)USART3->DR;
    start_dma();
    __set_PRIMASK(primask);
}

void NetLinkUart::poll_rx() noexcept
{
    // IDLE syncs only at the end of a burst; an unbroken stream must not lap the
    // ring between two interrupts, so the consumer syncs on every service pass.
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
    // The stream has already drained the data bytes; the interrupt only marks a
    // burst end. Reading DR clears IDLE (and a latched ORE/FE/NE).
    const uint32_t sr = USART3->SR;
    if (sr & (USART_SR_IDLE | USART_SR_ORE | USART_SR_FE | USART_SR_NE)) {
        (void)USART3->DR;
        sync_dma();
    }
}

void NetLinkUart::handle_isr() noexcept
{
    if (s_active_) s_active_->rx_isr();
}
