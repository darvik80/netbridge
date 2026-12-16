#ifndef NETLINK_NET_LINK_CONFIG_H
#define NETLINK_NET_LINK_CONFIG_H

/**
 * @file net_link_config.h
 * @brief Build-time choice of the netlink physical link.
 *
 * The UART and the SPI link carry the same COBS/CRC frame stream but cannot be
 * active at once: they are built as mutually exclusive firmwares. Both ends of
 * one bench must be built with the same NETLINK_TRANSPORT value and the same
 * NETLINK_SPI_CLOCK_HZ (master drives the clock; slave only reports it).
 */

#include <cstdint>

#ifndef NETLINK_TRANSPORT_SPI
#define NETLINK_TRANSPORT_SPI 0
#endif

/**
 * SPI SCK in Hz. Override per board at compile time
 * (`-DNETLINK_SPI_CLOCK_HZ=…`, ESP `CONFIG_NETBRIDGE_SPI_CLOCK_HZ`, or
 * BW16 `BW16_SPI_CLOCK_HZ`). Default 5 MHz is conservative for long wires /
 * STM32 SPI2 (max ~10.5 MHz) and matches AmebaD SPI1 dividers.
 */
#ifndef NETLINK_SPI_CLOCK_HZ
#define NETLINK_SPI_CLOCK_HZ 5000000
#endif

namespace netlink {

constexpr uint32_t kSpiClockHz = static_cast<uint32_t>(NETLINK_SPI_CLOCK_HZ);

} // namespace netlink

#endif // NETLINK_NET_LINK_CONFIG_H
