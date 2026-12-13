#ifndef LINK_H
#define LINK_H

/**
 * @brief Physical link of the netlink bridge, chosen at build time.
 *
 * UART and SPI carry the same framed stream but are mutually exclusive: the
 * STM32 firmware must be built for the same link. The two classes share the
 * init/poll/read/write/baud surface the bridge uses.
 */

#include "netlink/net_link_config.h"
#include "netlink/net_link_proto.h"

#if NETLINK_TRANSPORT_SPI
#include "spi_link.h"
using Link = SpiLink;
#else
#include "uart_link.h"
using Link = UartLink;
#endif

/** @brief Initial rate: the UART boot baud or the fixed SPI clock. */
constexpr uint32_t kLinkBootRate =
    NETLINK_TRANSPORT_SPI ? netlink::kSpiClockHz : netlink::kDefaultBaud;

#endif // LINK_H
