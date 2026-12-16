#ifndef LINK_H
#define LINK_H

/**
 * @brief Physical links of the netlink bridge.
 *
 * The C3 bridge dual-listens on UART1 and SPI2, then locks to whichever host
 * completes HELLO first with a hard SPI-prefer / UART-backup policy. Hosts
 * (STM32 / ESP / Linux) remain single-PHY builds.
 */

#include "netlink/net_link_config.h"
#include "spi_link.h"
#include "uart_link.h"

#endif // LINK_H
