# ESP32 host

`netbridge_esp32` is the ESP-IDF form of the netlink host: an esp32, esp32s3 or esp32c3
takes the role the STM32 plays in `hosts/stm32` and runs the application stack, while a
second board owns the radio. This page covers what the component installs into an IDF
project, which pins each transport takes on each chip, and how to build an image from
`examples/esp32_host`.

![UART link](../../docs/esp32-host-uart.svg)

## What the component supplies

The protocol engine runs on a FreeRTOS task of its own, so lwIP is not on the critical
path: transmit and receive cross into that task through static frame pools, and the control
calls — Wi-Fi, statistics, OTA, line rate — are queued to it, which means they may be made
from any application task. `esp_netif` gets a custom Ethernet-style driver, so DHCP,
routing and plain sockets work unchanged, and the interface follows the bridge's
association rather than its own radio state: it comes up on the bridge's Evt Up and starts
DHCP there, and Evt Down or link silence takes it down. Its hardware address is the host's own
factory MAC with the locally-administered bit forced, set once when the driver attaches; the
bridge's station address arrives with Evt Up and is kept for reporting, not applied — unlike
the STM32 and Linux hosts, which take it over. Wi-Fi credentials therefore go to the bridge
once, with `wifi_config(ssid, pass, save)`.

## Choosing the transport

`NETLINK_TRANSPORT` is a CMake cache string, `uart` by default and validated against
`uart|spi`; it picks the source file and publishes `NETLINK_TRANSPORT_SPI` to the whole
project, so the host and the bridge image agree on the handshake. A peer built for the
other PHY is named once in a warning rather than refused — the framing is the same on both
wires — and only the UART transport advertises `Baud`.

```sh
idf.py -C examples/esp32_host set-target esp32c3      # or esp32 / esp32s3
idf.py -C examples/esp32_host -DNETLINK_TRANSPORT=uart build
```

To use the component from your own project, point `EXTRA_COMPONENT_DIRS` at `hosts/esp32`
and add `netbridge_esp32` to your `REQUIRES`, as `examples/esp32_host/CMakeLists.txt` does.
The example also carries the checked-in `sdkconfig` values quoted below.

## UART pins

| Signal | Kconfig symbol | esp32c3 | esp32 / esp32s3 |
|--------|----------------|---------|-----------------|
| port | `NETBRIDGE_UART_PORT` | 1 | 1 |
| host TX → bridge RX | `NETBRIDGE_UART_TX_PIN` | GPIO6 | GPIO17 |
| bridge TX → host RX | `NETBRIDGE_UART_RX_PIN` | GPIO7 | GPIO16 |
| driver RX ring | `NETBRIDGE_UART_RX_RING_BYTES` | 8192 | 8192 |

The port defaults to UART1 because UART0 is usually the console, and the line is raw 8N1
with hardware flow control disabled — there is no ready signal on a UART link, the credit
window in the protocol is the flow control. The 8 KiB ring is sized from the wire: it
covers roughly 14 ms at the top of the baud ladder, which is how long the engine may be
busy building a frame without dropping bytes.

Pairing is worth noticing when both boards are C3 parts: the bridge's receiver is fixed at
GPIO6 and its transmitter at GPIO7, which are the host's own defaults, so the two boards
are wired pin-to-pin rather than crossed. With an esp32 or esp32s3 host the crossing
becomes visible — GPIO17 to the bridge's GPIO6, GPIO16 from its GPIO7.

## SPI pins

![SPI link](../../docs/esp32-host-spi.svg)

Here the host is the target: the bridge drives the clock and picks the chip select, so
`spi_slave_initialize()` is used with mode 0. The clock comes from the bridge and follows
`NETLINK_SPI_CLOCK_HZ`, default 5 MHz. The host never starts a
transfer on its own.

| Signal | Kconfig symbol | esp32c3 | esp32s3 | esp32 |
|--------|----------------|---------|---------|-------|
| SCK | `NETBRIDGE_SPI_SCK_PIN` | GPIO4 | GPIO12 | GPIO18 |
| MOSI | `NETBRIDGE_SPI_MOSI_PIN` | GPIO3 | GPIO11 | GPIO23 |
| MISO | `NETBRIDGE_SPI_MISO_PIN` | GPIO2 | GPIO13 | GPIO19 |
| CS (input) | `NETBRIDGE_SPI_CS_PIN` | GPIO5 | GPIO9 | GPIO5 |
| READY (output) | `NETBRIDGE_SPI_READY_PIN` | GPIO10 | GPIO10 | GPIO27 |

`NETBRIDGE_SPI_HOST` defaults to 2 so the link stays away from the controller that drives
flash. Four 1024-byte slices are queued while the host has traffic and one while it is
idle, fed by a 16 KiB ring that holds an encoded 11680-byte credit window, and a slave task named `netlink.spi` keeps them armed. READY
goes high while bytes are still queued behind the chunk in flight; leave it unwired and
the bridge falls back to probing the line every 500 ms, which works but adds that much
latency to the first frame after an idle period.

## Reading the link

The interface is an ordinary `esp_netif`, so `esp_netif_get_ip_info()` and the standard
sockets are the whole API; the bridge's own counters come from `stats()`, and its log
records arrive over the control channel when the peer advertises the `Log` feature. If the
link stops, check the handshake first: a `Spi` feature bit that disagrees with the local
transport is the usual sign that one side was rebuilt and the other was not.
