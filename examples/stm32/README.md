# STM32 host example

This is an integration example, not a standalone project. `hosts/stm32` is an
interface library: its sources are compiled inside the consuming firmware and
use that firmware's board drivers, kernel and lwIP port. A working consumer is
`stm32-appcore`, which supplies all of the following:

| Requirement | Provided by the consumer |
| --- | --- |
| `kernel/rtos.h` (`ticks_ms`, `sleep_ms`) | its RTOS or a bare-metal shim |
| `log.h` (`LOG_INFO`, `LOG_WARN`) | its console logger |
| `stm32f4xx.h` or `stm32h743xx.h`, `utils/dma_rx_ring.h`, `driver/pin.h`, `driver/uart.h` | board support |
| lwIP 2.2 with `NO_SYS=1` | its lwIP port |
| `USART3_IRQHandler` → `net::NetLink::uart_isr()` (UART build) or `SPI2_IRQHandler` / `DMA1_Stream4_IRQHandler` → `net::NetLinkSpi` hooks (SPI build) | its vector table |

![UART link](../../docs/uart-link.svg)

![SPI link](../../docs/spi-link.svg)

## Wiring it into a firmware

```cmake
set(NETLINK_TRANSPORT "uart" CACHE STRING "" FORCE)   # or "spi"
add_subdirectory(path/to/netbridge/hosts/stm32)
target_link_libraries(firmware PRIVATE netbridge::stm32)
```

`main.cpp` in this directory shows the canonical start-up order:

1. `lwip_init()`, then `netif_add()` the bridged interface with
   `net::wifi_netif_init` and `ethernet_input`, and make it the default netif;
2. `net::NetLink::init()` with the frame sink and the lwIP timer pump;
3. `net::NetLink::set_wifi_cb()` to start/stop DHCP with the bridge's
   association;
4. `net::NetLink::set_ble_cb()` for host-driven BLE events (optional; used
   when the peer advertises `kFeatureBle`);
5. the network loop calling `poll()`, `tick(ticks_ms())`, then (once ready)
   `ble_enable` / GATT build / `ble_adv_start`, and deferred `wifi_config`
   from a BLE Apply write.

The first HELLO goes out on the first `tick()`. Once the bridge answers, the
link is `ready()` and bridged 802.3 frames flow in both directions; DHCP then
hands the interface an address from the AP the bridge is associated with.

## BLE (host-driven GATT)

When HELLO_ACK includes `kFeatureBle`, the example:

1. calls `ble_enable()` + `ble_gatt_clear()`;
2. builds the same sample table as embed `BleBridgeService`:
   - `0xFFE0` — Wi-Fi provision (SSID `FFE1` R/W, pass `FFE2` W, apply `FFE3` W);
   - `0xFFF0` — echo console (RX `FFF1` W/WNR, TX `FFF2` notify);
3. starts advertising (`stm32-ble` or `stm-XXXX` from STA MAC);
4. on Apply write, defers `wifi_config(ssid, pass, true)` to the network loop
   (do not nest Ctrl requests inside the BLE event callback).

Register `set_ble_cb()` before the loop; call `peer_has_ble()` only after
`ready()`.

## Ctrl commands and OTA

`wifi_config()` / `wifi_connect()` / `wifi_disconnect()` provision the bridge's
Wi-Fi, `stats()` fetches its link counters, and `ota_begin()` / `ota_write()` /
`ota_end()` update the bridge firmware. All of them block the calling thread
(the network loop must own the link), so run them from a control task, not from
the lwIP callbacks.

## Baud ladder

With the UART transport the link boots at 115200 bit/s. Once both sides are
ready and the peer advertises the Baud feature, call `upgrade_baud()`: the host
tries the ladder from the top down (4.666 Mbaud, 4.2 Mbaud, 2.625 Mbaud,
1.5 Mbaud) and keeps the fastest tier that survives a two-sided switch and a
64-frame integrity probe. A refused or failed tier is skipped for the rest of
the boot. `demote_baud()` steps back down, and a link that stays silent or
misbehaves parks the UART on the 115200-bit/s boot rate again.
