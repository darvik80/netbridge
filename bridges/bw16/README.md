# BW16 netlink peer (RTL8720DN)

Second Wi-Fi coprocessor for the STM32F407, alongside the ESP32-C3. It speaks
the same netlink framed stream as the C3 (`proto/netlink`), over SPI or UART,
so from the STM32's point of view any peer that completes the handshake is a
valid bridge.

The bridge forwards 802.3 frames both ways, runs the Wi-Fi station on command
(WIFI_CONFIG / WIFI_CONNECT / WIFI_DISCONNECT), reports association with EVT
UP/DOWN, and answers WIFI_STATUS, WIFI_SCAN, IF_INFO and STATS. OTA is not
supported: the AmebaD image format is signed and packed by Realtek tooling, so
the `Ota` feature bit is not advertised and the three OTA requests are answered
`Status::Unsupported`.

## Board

Ai-Thinker BW16-Kit V1.2 with the RTL8720DN module (KM0 + KM4, 2 MB flash).
The app runs on KM4; KM0 runs the stock boot image.

## Wiring to the STM32

The STM32 is the SPI slave (`hosts/stm32/net/net_link_spi.h`); the BW16 is the
SPI1 master. All signals are 3.3 V; tie grounds together. The shape of the link is
`docs/spi-link.svg`, which draws the ESP32-C3 master, so read its GPIO numbers as the
PA numbers in the table below.

| BW16 module | Signal | STM32 | Direction |
|-------------|--------|-------|-----------|
| PA12 | SPI1_MOSI | PC3 | BW16 → STM32 |
| PA13 | SPI1_MISO | PB14 | STM32 → BW16 |
| PA14 | SPI1_CLK  | PB13 | BW16 → STM32 |
| PA15 | SPI1_CS   | PB12 | BW16 → STM32 |
| PA26 | READY in  | PC0 / ESP GPIO10 | host → BW16 |
| GND / 3V3 | | GND / 3V3 | |

SCK defaults to 5 MHz (`NETLINK_SPI_CLOCK_HZ` / `BW16_SPI_CLOCK_HZ`; must match
host `CONFIG_NETBRIDGE_SPI_CLOCK_HZ`). Mode 0, 8-bit on SPI1.
Hardware CS0 opens one frame per 1 KiB full-duplex chunk, matching the STM32
slave's fixed 1 KiB stage. The chunk is moved by the FIFO-interrupt stream path,
not GDMA: this HAL's GDMA variant completes its RX half before any byte is
clocked and then wedges every later transfer in `HAL_BUSY`. If the READY line
is missing the transport still clocks a zero chunk every 500 ms, so the slave
is never left unserved.

Debug log: UART_LOG on PA7/PA8, 115200 8N1 — `BW16_LOGI/W/E` → `I|W|E (ms) tag: msg` (`bw16_log.h`).

## UART transport

Select with `BW16_TRANSPORT=uart`; the STM32 must be built with
`NETLINK_TRANSPORT=uart` and the same rate.

| BW16 module | Signal | STM32 | Direction |
|-------------|--------|-------|-----------|
| PB_1 | UART3_TX | PB11 (USART3_RX) | BW16 → STM32 |
| PB_2 | UART3_RX | PB10 (USART3_TX) | STM32 → BW16 |
| GND | | GND | |

115200 bit/s, 8N1, fixed: this peer does not advertise the Baud feature, so
the STM32 keeps its boot rate. RX runs from the UART interrupt into a
16 KiB ring, so a blocking 1520-byte transmit cannot overflow the hardware
FIFO; TX is synchronous. UART0 stays with the SDK console, and the SPI1 pins
remain unused in this mode.

## BLE (host-driven GATT)

The bridge advertises `kFeatureBle`. The ESP (or other) host builds a GATT
database over netlink (`BleEnable`, `BleGattAddService` / `BleGattAddChar`,
`BleAdvStart`, `BleNotify`, …). Characteristic values are cached on the BW16;
writes and CCCD updates arrive as `Evt::BleWrite` / `Evt::BleCccd`.

AmebaD Wi-Fi STA and BLE peripheral run together (`wifi_btcoex_set_bt_on`).
`build.sh` turns on `CONFIG_BT` / `CONFIG_BT_EN` / `CONFIG_BT_PERIPHERAL` in
the SDK `platform_autoconf.h` so `amebad_bsp` is linked. SoftAP-style Wi-Fi
provisioning on the host can use BLE instead of SoftAP when the radio lives
on this bridge.

## Wi-Fi and bridging

- The SDK's own init thread brings up lwIP and `wifi_on(RTW_MODE_STA)`; the
  bridge only waits for `rltk_wlan_running(0)`.
- A dedicated worker task owns every blocking Wi-Fi call, because
  `wifi_connect()` can block for 20 s and the netlink heartbeat must keep
  running. WIFI_CONFIG replies immediately; the join happens asynchronously
  and the association is announced with EVT UP (rssi, channel, BSSID, SSID and
  the STA MAC that the STM32 copies into its netif).
- Before the first join the worker scans once to learn the AP's security mode;
  a failed join retries every 5 s, a lost association is rejoined automatically.
  WIFI_DISCONNECT stops the automatic retries until the next WIFI_CONFIG or
  WIFI_CONNECT.
- RX: the AmebaD `wlan0` input hook copies each pbuf into one of 8 static
  1520-byte pool slots and the link task forwards it as a Data frame once the
  STM32 grants credit.
- TX: Data frames go to `rltk_wlan_send(0, ...)` on the STA interface. The
  BW16's own lwIP has no IP address and is not used for forwarding; the STM32
  runs the only DHCP client on the shared MAC.
- Credentials are kept in RAM; the AmebaD driver persists the last successful
  join in its flash partition by itself (FAST_CONNECT=1), so the save flag in
  WIFI_CONFIG is accepted but has no additional effect.

## Protocol parameters

- Features advertised: Log | Stats, plus Spi (`0x0016`) on the SPI transport;
  no Baud and no Ota.
- HELLO every 500 ms until HELLO_ACK; then WINDOW 11680 immediately. BW16 does not set the `Ack` feature, so Data stays unsequenced.
- A HELLO that arrives while the link is already up means the STM32 rebooted
  faster than the silence timer: the link resets its peer-scoped framing state
  and re-announces the current Wi-Fi association with EVT UP/DOWN.
- PING every 1000 ms, WINDOW refresh every 500 ms.
- 3000 ms of silence resets the link and restarts HELLO.
- WIFI_SCAN blocks the Wi-Fi worker for a few seconds; the Resp is emitted by
  the link task when the scan finishes (up to 16 APs: rssi, SSID length, SSID).
  A second scan request while one is pending is answered `Status::Busy`.

## Build (WSL)

The build needs an AmebaD SDK checkout and the `asdk-10.3.1` x86_64 Linux
toolchain, neither of which the repository carries: `tools/bootstrap.py` installs
the pinned arm-none-eabi and openocd archives but only detects the vendor SDKs,
so both have to be placed where `build.sh` looks for them. The SDK is
[Ameba-AIoT/ameba-rtos-d](https://github.com/Ameba-AIoT/ameba-rtos-d), the
successor of the `ambiot/ambd_sdk` checkout the organization moved away from; a
depth-one clone is enough and lands about 323 MB under
`~/ameba/sdk`, including `project/realtek_amebaD_va0_example` and the
`tools/AmebaD/Image_Tool` flasher directory that the build copies aside. The
toolchain comes from the `10.3.1_v8` release of
[Ameba-AIoT/ameba-toolchain](https://github.com/Ameba-AIoT/ameba-toolchain), the
archive named `asdk-10.3.1-linux-newlib-build-4623-x86_64_with_small_reent.tar.bz2`,
which unpacks into exactly the `asdk-10.3.1/linux/newlib` layout the script
expects; `arm-none-eabi-gcc --version` there answers `Realtek ASDK-10.3.1 Build
4623`, and the build fails early and legibly if either path is missing or the
compiler is not executable.

```sh
BW16_TRANSPORT=spi \
AMEBA_SDK=~/ameba/sdk \
AMEBA_TOOLCHAIN=~/ameba/tc/asdk-10.3.1/linux/newlib \
bash bridges/bw16/build.sh
```

The script stages the app into the SDK's `src_hp`, regenerates its Makefile
(C++ with `-std=gnu++14`, `-DBW16_TRANSPORT_SPI=0|1`), wires
`bw16_app_start()` into the stock `main.c` (idempotently), builds `project_lp`
then `project_hp`, and copies the image set to `bridges/bw16/out/`: `km0_boot_all.bin`
is the KM0 boot from `project_lp`, `km4_boot_all.bin` is the KM4 bootloader, and
`km0_km4_image2.bin` is the combined KM0+KM4 application image that carries the
bridge itself. `out/Image_Tool/` holds the Realtek flasher. Because the staging
step edits the checkout in place, an SDK tree is disposable rather than precious:
rebuilding after a relocation is a fresh clone, and `tools/build.py bw16` offers
the same build inside a container when `AMEBA_SDK` and `AMEBA_TOOLCHAIN` point at
paths the Docker daemon can mount.

Two habits make the result trustworthy. First, `tools/build.py` archives every
successful image set under `out/<transport>`, so the previous build is always on
disk to compare against, and `cmp -l out/<transport>/km0_km4_image2.bin
out/km0_km4_image2.bin` answers whether the sources really reached the image: a
one-line change in this app moves a handful of bytes, the immediate operand of
the instruction that passes the pin index (moving `#0x1e` to `#0x1a` when READY
went from `PA_30` to `PA_26`) plus the compile-time strings the SDK embeds, while
the two boot images stay byte-identical as long as nothing touches them. Second,
the SDK's `basic_types.h` defines `u8`/`u16`/`u32` as macros, so `bw16_wifi.h`
includes the SDK headers first and undefines them, keeping the shared codec's
`Reader`/`Writer` member names intact.

## Flash

`out/flash_bw16.py` drives the AmebaD ROM UART bootloader, so no Windows GUI is
needed (a copy also lives in `tools/`):

```sh
python tools/flash_bw16.py COM9 --images bridges/bw16/out
```

It puts the board into ROM mode over RTS, uploads a RAM flashloader, writes and
verifies the three image sets above, then resets into the firmware and prints
the first seconds of the boot log. The protocol runs at 1 500 000 bit/s against
the ROM but drops to 115200 once the flashloader owns the UART, so the measured
cost is about 6 KB/s: 720 packets for the 737 280-byte application image after
183 sectors of erase, roughly 140 s end to end, with each image confirmed by a
flash-side checksum that has to equal the expected value before the next one
starts. A healthy reset prints the flash ID and calibration lines, then
`[bw16] netlink bridge on SPI1, 5000000 Hz`, the two `interface N is
initialized` lines and `WIFI initialized`; after that the port goes quiet on
purpose, because the bridge logs on events and its first event is the handshake
arriving from the host, so silence means it is waiting, not dead.

The port itself is the main trap: it is a Windows-owned, single-handle device,
which means the flasher cannot be run from inside WSL, and any log reader still
holding it makes the run fail with `PermissionError(13)`. Stop the capture before
flashing and keep one process on the port at a time.

Manual alternative:

1. Open `out/Image_Tool/ImageTool.exe`.
2. Put the BW16 in Burn+RST mode: hold **Burn**, tap **RST**, release **Burn**.
3. Select the COM port of the board (e.g. COM8).
4. Load the three bins above and press **Download**.

Do not flash over the STM32 wiring without checking ground and 3.3 V first.
