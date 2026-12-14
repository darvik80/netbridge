#ifndef NETLINK_NET_LINK_CONFIG_H
#define NETLINK_NET_LINK_CONFIG_H

/**
 * @file net_link_config.h
 * @brief Build-time choice of the netlink physical link.
 *
 * The UART and the SPI link carry the same COBS/CRC frame stream but cannot be
 * active at once: they are built as mutually exclusive firmwares. Both ends of
 * one bench must be built with the same NETLINK_TRANSPORT value.
 */

#ifndef NETLINK_TRANSPORT_SPI
#define NETLINK_TRANSPORT_SPI 0
#endif

namespace netlink {

/**
 * @brief SPI clock the ESP32-C3 master drives and the STM32 slave accepts.
 *
 * The STM32 SPI2 slave is limited to fPCLK1/4 = 10.5 MHz (APB1 runs at
 * 42 MHz); 10 MHz and 8 MHz proved marginal on the board-to-board wiring,
 * so the link runs at 5 MHz. The C3 divides its 80 MHz source by 16, so
 * 5 MHz is exact on both ends.
 */
constexpr uint32_t kSpiClockHz = 5000000u;

} // namespace netlink

#endif // NETLINK_NET_LINK_CONFIG_H
