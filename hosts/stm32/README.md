# STM32 host

The STM32 side of a netlink link: the protocol engine, the lwIP `netif` that carries
bridged 802.3 frames, and the two physical links the engine can run over. This directory
is an interface library rather than a program — its sources are compiled into your
firmware target, which supplies the board drivers, the kernel and the lwIP port they
expect. Reading this page should tell you which transport your board can wire, which
pins that claim, and what your firmware has to provide before the link will start.

![UART link](../../docs/uart-link.svg)

## What the component supplies

`netbridge::stm32` gives the firmware a `net::NetLink` object that owns the framed stream
to the bridge — COBS plus CRC-32C, the HELLO handshake, absolute byte-credit windows in
both directions, the 1 s heartbeat and the 3 s silence timer — and an `esp`-free lwIP
`netif` in front of it (`net::wifi_netif_init`, `ethernet_input`), so DHCP, DNS and
sockets behave as they would on a wired interface. The bridge, not this code, owns the
radio: Wi-Fi credentials, scans and association are control-channel requests.

Nothing here runs a thread of its own. The engine advances when your network loop calls
`poll()` and `tick(ticks_ms())`, and it writes bytes only from the context you call it
in, which is why the link belongs to one task and control requests must not come from
lwIP callbacks.

## What the firmware must provide

| Requirement | Provided by the consumer |
| --- | --- |
| `kernel/rtos.h` (`ticks_ms`, `sleep_ms`), `kernel/net_mux.h` | its RTOS or a bare-metal shim |
| `log.h` (`LOG_INFO`, `LOG_WARN`) | its console logger |
| `stm32f4xx.h` or `stm32h743xx.h`, `driver/pin.h`, `driver/uart.h`, `utils/dma_rx_ring.h` | board support |
| lwIP 2.2 with `NO_SYS=1`, `netif/ethernet.h` | its lwIP port |
| `USART3_IRQHandler` → `net::NetLink::uart_isr()` (UART) | its vector table |
| `SPI2_IRQHandler` / `DMA1_Stream4_IRQHandler` → the `NetLinkSpi` hooks (SPI) | its vector table |

`examples/stm32` is a worked consumer of that contract, including the start-up order:
`lwip_init()`, then `netif_add()` with `net::wifi_netif_init` and `ethernet_input` and
that netif made the default, then `NetLink::init()` with a frame sink and the timer pump,
then `set_wifi_cb()` so DHCP starts and stops with the bridge's association.

## Choosing the transport

`NETLINK_TRANSPORT` (`uart` by default, or `spi`) decides which source is compiled into
this host firmware and sets `NETLINK_TRANSPORT_SPI`. The ESP32-C3 bridge dual-listens and
locks to whichever PHY the host uses (SPI preferred when both answer). The transport
advertises itself with the `Spi` feature bit; a Hello on the wrong PHY is ignored. Only
UART has a rate to negotiate; an SPI line is fixed.

## UART: USART3

| STM32 | Signal | Bridge | Notes |
|-------|--------|--------|-------|
| PB10 | USART3_TX, AF7 | ESP32-C3 GPIO6 (U1RXD) · BW16 PB_2 | to the bridge RX, `Speed::VeryHigh` |
| PB11 | USART3_RX, AF7 | ESP32-C3 GPIO7 (U1TXD) · BW16 PB_1 | pulled up, so the idle line stays high |
| GND | | GND | common ground, both sides 3.3 V |

Reception is a circular DMA transfer — DMA1 Stream1, Channel 4 — into a 16 KiB ring that
is placed in `.dma_bss` because DMA1 cannot reach CCM RAM, and the ISR runs at priority
14 so it stays above the RTOS tick and PendSV. Transmission uses DMA as well: STM32H743
DMA1 Stream2, STM32F407 DMA1 Stream3 Channel 4. `write()` returns once the frame is queued,
and the receive ring is kept in sync while a previous frame is still leaving. A baud change
still waits for the transfer-complete flag, because `BRR` must not change while a byte is
in the shifter. There is no RTS/CTS and no ready line on a UART link. Flow control is the
credit window, plus ACK retransmission when both peers advertise `Ack`.

## SPI: SPI2 as slave

![SPI link](../../docs/spi-link.svg)

The bridge is the master and owns the clock, so the STM32 is the slave on SPI2 with
hardware NSS and mode 0, 8-bit, MSB first. The clock is `NETLINK_SPI_CLOCK_HZ`
(source default 5 MHz). The last SPI clock used on the STM32H743 and ESP32-C3 bench was 4 MHz. The bench is currently built for UART.
The same SPI2 pins are used on STM32F407 and STM32H743. H743 selects DMA
requests through DMAMUX1. All four pins are AF5.

| STM32 | Signal | ESP32-C3 bridge | BW16 bridge | Direction |
|-------|--------|-----------------|-------------|-----------|
| PB13 | SPI2_SCK | GPIO4 | PA14 | bridge → STM32 |
| PC3 | SPI2_MOSI | GPIO3 | PA12 | bridge → STM32 |
| PB14 | SPI2_MISO | GPIO2 | PA13 | STM32 → bridge |
| PB12 | SPI2_NSS | GPIO5 | PA15 | bridge → STM32 |
| PC0 | READY (GPIO) | GPIO10 | PA30 | STM32 → bridge |

MOSI is PC3 rather than the textbook PB15 because PB15 is not routed to this board's
header; the alternate mapping is the one the harness is wired for. Each chip-select frame
carries 1024 bytes, moved by DMA: RX on DMA1 Stream3 Channel 0, TX on DMA1 Stream4
Channel 0 running two circular stages behind a 16 KiB software ring, with the
short tail of a chunk padded with zeroes, which the peer reads as framing delimiters.

READY is an output driven by `net::TxReadyGate`, and it stays high until the ring *and*
both DMA stages are empty, because a low READY only means "nothing left to clock" once the
last stage has actually gone out. The line is optional: a bridge that cannot see it clocks
a probe chunk every 500 ms, so an unwired pin costs latency rather than the link.

## Control calls and the ladder

`wifi_config(ssid, pass, save)`, `wifi_connect()`, `wifi_disconnect()`, `stats()` and the
three `ota_*` calls all block the calling thread until the bridge answers, so run them
from a control task. A BW16 peer advertises neither `Ota` nor `Baud`; it stays at 115200
bit/s and is flashed over its ROM bootloader instead.

### BLE (host-driven GATT)

When the peer advertises `kFeatureBle` (BW16, or an ESP32-C3 bridge built with BLE), the same
`CtrlOp::Ble*` surface as the ESP host is available: `ble_enable`,
`ble_gatt_add_service` / `ble_gatt_add_char`, `ble_adv_start`, `ble_notify`,
`ble_status`, …. Call `peer_has_ble()` after HELLO; register `set_ble_cb()` for
`BleConnected` / `BleDisconnected` / `BleWrite` / `BleCccd`. SoftAP-style
provisioning can use BLE when the radio lives on the bridge. Control calls still
block the calling thread — keep them off the lwIP / netlink pump path, or
poll/`pump_once` while waiting as `request()` already does.

With the UART transport, once the link is ready and the peer advertises `Baud`,
`upgrade_baud()` walks 4.666, 4.2, 2.625 and 1.5 Mbaud from the top and keeps the first
tier that survives a two-sided switch and a 64-frame integrity probe; a refused tier is
skipped for the rest of the boot, `demote_baud()` steps back down, and a link that falls
silent parks the UART on 115200 bit/s again. The timers around all of this are HELLO every
500 ms, PING every 1000 ms, window refresh every 500 ms, and a link reset after 3000 ms of
silence.

## Consuming the component

```cmake
set(NETLINK_TRANSPORT "uart" CACHE STRING "" FORCE)   # or "spi"
add_subdirectory(path/to/netbridge/hosts/stm32)
target_link_libraries(firmware PRIVATE netbridge::stm32)
```

The same as a pinned dependency:

```cmake
include(FetchContent)
FetchContent_Declare(netbridge
  GIT_REPOSITORY https://github.com/darvik80/netbridge.git
  GIT_TAG        v0.3.0)
FetchContent_MakeAvailable(netbridge)
target_link_libraries(appcore PRIVATE netbridge::stm32)
```

See `examples/stm32/README.md` for the integration walkthrough and the root `README.md`
for the wire contract the other three hosts share.
