// Integration example for hosts/stm32.
//
// This file assumes the environment listed in README.md: the consumer's board
// drivers, kernel headers, log.h and lwIP 2.2 port. It is meant to be read
// together with the firmware's own main() and copied into it, not compiled on
// its own.

#include <cstdint>

#include "lwip/dhcp.h"
#include "lwip/init.h"
#include "lwip/netif.h"
#include "lwip/timeouts.h"
#include "netif/ethernet.h"

#include "kernel/rtos.h"
#include "log.h"
#include "net/lwip_netifs.h"
#include "net/net_link.h"

namespace {

net::NetLink  g_link;
struct netif  g_wl;
net::WifiLink g_wifi_state;

void pump_lwip(void*) noexcept
{
    sys_check_timeouts();
}

void on_frame(const uint8_t* frame, uint32_t len, void*) noexcept
{
    (void)net::wifi_netif_input(&g_wl, frame, len);
}

void on_wifi(bool up, void*) noexcept
{
    if (up) {
        LOG_INFO("net", "bridge associated, starting DHCP");
        dhcp_start(&g_wl);
    } else {
        LOG_WARN("net", "bridge lost the association");
        dhcp_release_and_stop(&g_wl);
        netif_set_down(&g_wl);
    }
}

} // namespace

int main()
{
    // The board layer has already brought up the clocks, pins, the USART3 or
    // SPI2 transport and the 1 kHz tick used by kernel::rtos::ticks_ms().
    lwip_init();

    ip4_addr_t zero{};
    g_wifi_state.link = &g_link;
    netif_add(&g_wl, &zero, &zero, &zero, &g_wifi_state, net::wifi_netif_init,
              ethernet_input);
    netif_set_default(&g_wl);

    g_link.init(&on_frame, nullptr, &pump_lwip, nullptr);
    g_link.set_wifi_cb(&on_wifi, nullptr);

    for (;;) {
        g_link.poll();
        g_link.tick(kernel::rtos::ticks_ms());

        // The application runs its sockets here; in an RTOS build another
        // task may own them and this loop runs in the network task.

        kernel::rtos::sleep_ms(1);
    }
}
