#include "net/lwip_netifs.h"

#include "log.h"
#include "lwip/etharp.h"
#include "lwip/pbuf.h"
#include "net/lwip_net_driver.h"

namespace net {

namespace {

err_t eth_stub_linkoutput(struct netif*, struct pbuf*) noexcept
{
    return ERR_IF;
}

err_t wifi_linkoutput(struct netif* nif, struct pbuf* p) noexcept
{
    auto* wl = static_cast<WifiLink*>(nif->state);
    if (!wl || !wl->link || !wl->link->ready()) return ERR_IF;
    // LWIP_NETIF_TX_SINGLE_PBUF=1: p is one contiguous buffer.
    if (p->len != p->tot_len) return ERR_BUF;
    // send_data() polls the link. Data frames that arrive during that poll
    // must not enter lwIP until this transmit has returned.
    lwip_driver().begin_link_tx();
    const bool sent = wl->link->send_data(static_cast<const uint8_t*>(p->payload), p->len);
    lwip_driver().end_link_tx();
    if (!sent) {
        static uint32_t hits = 0;
        if ((++hits & 0x1Fu) == 1u) {
            LOG_WARN("net", "linkout refused len %u: ready %u credit %u, drops %lu/%lu",
                     static_cast<unsigned>(p->len), wl->link->ready() ? 1u : 0u,
                     static_cast<unsigned>(wl->link->tx_credit()),
                     static_cast<unsigned long>(wl->link->credit_drops()),
                     static_cast<unsigned long>(wl->link->fifo_drops()));
        }
        return ERR_IF;
    }
    return ERR_OK;
}

} // namespace

err_t eth_stub_init(struct netif* nif) noexcept
{
    nif->name[0] = 'e';
    nif->name[1] = 't';
    nif->name[2] = 'h';
    nif->output     = etharp_output;
    nif->linkoutput = eth_stub_linkoutput;
    nif->mtu        = 1500;
    nif->hwaddr_len = 6;
    nif->flags      = NETIF_FLAG_BROADCAST | NETIF_FLAG_ETHARP;
    return ERR_OK;
}

err_t wifi_netif_init(struct netif* nif) noexcept
{
    nif->name[0] = 'w';
    nif->name[1] = 'l';
    nif->name[2] = '0';
    nif->output     = etharp_output;
    nif->linkoutput = wifi_linkoutput;
    nif->mtu        = 1500;
    nif->hwaddr_len = 6;
    nif->flags      = NETIF_FLAG_BROADCAST | NETIF_FLAG_ETHARP;

    // The MAC must be a valid unicast address: the AP drops bridged frames
    // whose source is all zeros. Derive it from the factory UID, with the
    // locally-administered bit set.
#if defined(STM32H743xx)
    const volatile uint32_t* uid = reinterpret_cast<const volatile uint32_t*>(0x1FF1E800u);
#else
    const volatile uint32_t* uid = reinterpret_cast<const volatile uint32_t*>(0x1FFF7A10u);
#endif
    nif->hwaddr[0] = 0x02;
    nif->hwaddr[1] = static_cast<uint8_t>(uid[0] >> 8);
    nif->hwaddr[2] = static_cast<uint8_t>(uid[0]);
    nif->hwaddr[3] = static_cast<uint8_t>(uid[1] >> 16);
    nif->hwaddr[4] = static_cast<uint8_t>(uid[1] >> 8);
    nif->hwaddr[5] = static_cast<uint8_t>(uid[1]);
    return ERR_OK;
}

err_t wifi_netif_input(struct netif* nif, const uint8_t* frame, uint32_t len) noexcept
{
    if (!nif || !frame || len == 0 || len > 1520) return ERR_BUF;
    struct pbuf* p = pbuf_alloc(PBUF_RAW, static_cast<u16_t>(len), PBUF_POOL);
    if (!p) return ERR_MEM;
    if (pbuf_take(p, frame, static_cast<u16_t>(len)) != ERR_OK) {
        pbuf_free(p);
        return ERR_MEM;
    }
    if (nif->input(p, nif) != ERR_OK) {
        pbuf_free(p);
        return ERR_IF;
    }
    return ERR_OK;
}

} // namespace net
