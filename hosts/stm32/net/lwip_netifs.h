#ifndef NET_LWIP_NETIFS_H
#define NET_LWIP_NETIFS_H

#include <cstdint>

#include "lwip/netif.h"
#include "net/net_link.h"

namespace net {

/** @brief Netif state for the Wi-Fi bridge. */
struct WifiLink {
    NetLink* link = nullptr;  ///< Frame transport to the ESP32-C3.
};

/** @brief Attach the Ethernet stub netif (eth0): link down, TX returns ERR_IF. */
err_t eth_stub_init(struct netif* nif) noexcept;

/** @brief Attach the Wi-Fi bridge netif (wl0): TX through @p state->link. */
err_t wifi_netif_init(struct netif* nif) noexcept;

/**
 * @brief Hand one received 802.3 frame to lwIP on the Wi-Fi netif.
 * @param[in] nif  Netif returned by wifi_netif_init().
 * @return ERR_OK when accepted, ERR_MEM when the pbuf pool is exhausted.
 */
err_t wifi_netif_input(struct netif* nif, const uint8_t* frame, uint32_t len) noexcept;

} // namespace net

#endif
