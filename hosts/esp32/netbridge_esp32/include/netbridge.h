#ifndef NETBRIDGE_H
#define NETBRIDGE_H

/**
 * @file netbridge.h
 * @brief Umbrella header of the ESP32 host netlink component.
 *
 * NetLinkTask runs the protocol on its own task and exposes a DHCP-capable
 * esp_netif, so an application only has to start it, provision the bridge's
 * Wi-Fi once, and then use normal sockets on the returned interface.
 */

#include "net/net_link.h"
#include "net/net_link_task.h"

#endif
