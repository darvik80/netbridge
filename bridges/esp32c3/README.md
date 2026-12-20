# ESP32-C3 netlink peer

The Wi-Fi bridge in ESP-IDF form: an ESP32-C3 that owns the radio and the PHY transport and
forwards 802.3 frames in both directions to whatever host is on the other end of the wire —
an STM32 (`hosts/stm32`), an ESP32-family board (`hosts/esp32`) or a Linux machine
(`hosts/linux`, `hosts/linux-kmod`). It runs the station on command, reports association,
answers status and scan requests, forwards its own log, and is the one bridge target that
can be updated over the link. `bridges/bw16/README.md` documents the peer for the RTL8720DN,
which speaks the same protocol with fewer features.

![Bridge pins](../../docs/esp32c3-pins.svg)

## Board

The project forces `IDF_TARGET=esp32c3` and its `sdkconfig.defaults` sizes the image for a
4 MB part with a custom partition table: `nvs` at 0x9000, `phy_init`, `otadata`, and two
1.75 MB application slots at 0x20000 and 0x1e0000, which is what makes over-the-air updates
possible. Any C3 module works; the pins below are compiled into the component, so a board
that routes the link elsewhere needs the constants changed and a rebuild.

## Transports

The bridge image always includes **both** `uart_link.cpp` and `spi_link.cpp`. At
boot it dual-listens on UART1 and SPI2, then locks to the first valid HELLO with
a hard **SPI prefer / UART backup** policy: a SPI Hello locks immediately; a UART
Hello starts a short hold (~1.5 s) so a concurrent SPI peer can still win. After
lock, only the active PHY carries data; the other is flushed and (for SPI) stops
clocking. Host firmware remains a single-PHY build (`NETLINK_TRANSPORT=uart|spi`)
and advertises the matching `Spi` feature bit — the bridge answers with features
for that PHY only.

## Wiring to an STM32 host

![UART link](../../docs/uart-link.svg)

| Bridge | Signal | STM32 | Direction |
|--------|--------|-------|-----------|
| GPIO6 | UART1_RX | PB10 (USART3_TX) | STM32 → bridge |
| GPIO7 | UART1_TX | PB11 (USART3_RX) | bridge → STM32 |
| GND | | GND | common ground |

Both pins are fixed constants in `uart_link.h` (`kRxPin`, `kTxPin`) rather than a menuconfig,
because the bridge is built for one harness; the receiver sits on GPIO6 so that it lines up
with the ESP32-C3 host defaults, and USB-JTAG stays the console. The line is
8N1 with hardware flow control off, received into an 8 KiB driver ring, and it boots at
115200 bit/s before the host raises it over the ladder — the bridge accepts a rate change by
draining its transmitter, setting the divisor and flushing the receiver, so no byte is in
flight when the rate moves. A normal frame is queued in an 8 KiB TX ring and the bridge
loop continues while the UART drains it. The TX ring was 2 KiB, and each frame waited until
the last byte had left the shifter.

![SPI link](../../docs/spi-link.svg)

On SPI the bridge is the master on `SPI2_HOST` and the host is the slave, which is the one
asymmetry worth remembering when you wire it: the bridge generates the clock and asserts chip
select, and the host only answers.

| Bridge | Signal | STM32 | Direction |
|--------|--------|-------|-----------|
| GPIO4 | SCK | PB13 | bridge → host, `NETLINK_SPI_CLOCK_HZ` (default 5 MHz; last H743 bench SPI clock 4 MHz), mode 0 |
| GPIO3 | MOSI | PC3 | bridge → host |
| GPIO2 | MISO | PB14 | host → bridge |
| GPIO5 | CS | PB12 | bridge → host, one frame per 1024 bytes |
| GPIO10 | READY | PC0 | host → bridge, input with a pull-down |

Four 1024-byte slices are queued per transfer with DMA and short chunks are zero-padded, and
`set_baud()` is refused on this PHY because the rate is not the bridge's to choose. READY is
read by polling rather than by interrupt; where the wire is missing, the bridge clocks a
probe chunk every 500 ms so an idle host is never left unserved.

## Wiring to a Linux or ESP32 host

The same two tables apply with the host column replaced: an ESP32-family host takes the slave
side on its own Kconfig pins (`hosts/esp32/README.md`), and a Linux host takes it either as a
target-capable controller in the device tree (`hosts/linux-kmod/README.md`) or as a slave
spidev (`hosts/linux/README.md`).

![Linux SPI link](../../docs/linux-spi-link.svg)

## BLE (host-driven GATT)

When BLE is built in, the bridge advertises `kFeatureBle` (same wire contract
as BW16). The ESP host builds a GATT database over netlink (`BleEnable`,
`BleGattAddService` / `BleGattAddChar`, `BleAdvStart`, `BleNotify`, …).
Characteristic values are cached on the C3 (`BridgeBle` / NimBLE); writes and
CCCD updates arrive as `Evt::BleWrite` / `Evt::BleCccd`.

The default C3 build leaves BLE off: `NETBRIDGE_BLE` is OFF and
`sdkconfig.defaults` leaves `CONFIG_BT_ENABLED` unset. Rebuild with
`-DNETBRIDGE_BLE=ON` and `CONFIG_BT_ENABLED=y` plus NimBLE to advertise
`kFeatureBle`. With BLE enabled, Wi-Fi STA and the BLE peripheral share the
radio via ESP coexistence, and adv bring-up runs on a worker so the netlink
pump keeps answering PING.

## Wi-Fi and bridging

`app_main` brings up NVS, the link, the station and the bridge, then hands the loop to a task
named `netlink`. Credentials live in the NVS namespace `netlink`, so a bridge that has joined
once rejoins by itself after a reboot and the host keeps no secret. Association is announced
to the host as EVT UP carrying RSSI, channel, BSSID, SSID and the station MAC — the address
an STM32 or Linux host copies into its interface, because the AP drops frames sourced
elsewhere — and a failed join retries in the background while a
`WIFI_DISCONNECT` stops those retries until the next configuration. A scan blocks the Wi-Fi
worker for a few seconds and answers with up to sixteen access points, hidden ones included,
or `Busy` when the scan itself cannot be started or read back. An update already in progress
is answered `Busy` the same way. The bridge also forwards its own log records over the
control channel when the host asks for them, and reports `esp_reset_reason()` in HELLO_ACK so
a host can tell a power cycle from a watchdog.

## Protocol parameters

- Features advertised after lock: `Log | Stats | Ota | Ack`, plus `Baud` on UART or `Spi` on SPI.
- Payload 1520 bytes, receive window 11680 bytes of credit, HELLO every 500 ms until answered,
  PING every 1000 ms, window refresh every 500 ms, link reset after 3000 ms of silence.
- With `Ack` on both peers, Data `req_id` is the sequence number. Window carries credit and the cumulative ACK. The retransmit timeout is 40 ms.
- OTA is real: `esp_ota_begin` / `write` / `end` into the inactive slot with a SHA-256
  verification before the boot partition is flipped, so a failed image never boots.

## Build

```sh
idf.py -C bridges/esp32c3/app build
python tools/build.py c3                           # dual-listen image, native toolchain
python tools/build.py c3 --docker                  # inside espressif/idf:v5.5.1
```

`tools/build.py` finds IDF through `IDF_PATH` or `~/.espressif/idf-env.json`, preferring a
5.5.x install, and keeps one build directory per platform so a Windows and a
Linux build never share a CMake cache. The Docker route takes the image from
`NETBRIDGE_IDF_IMAGE` if the default is not available. Host-side `--transport uart|spi`
still applies to BW16 and STM32 consumers; the C3 bridge ignores it and always builds dual.

## Flash

```sh
idf.py -C bridges/esp32c3/app -p COM9 flash monitor
```

Console, flashing and log forwarding all use UART0 at 115200 bit/s, or the module's USB
serial-JTAG where it has one. Once a bridge is in the field it does not need the port again:
`ota_begin` / `ota_write` / `ota_end` over the link carry a new image, and the host can be the
thing that decides to install it.
