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
| PA30 | READY in  | PC0  | STM32 → BW16 |
| GND / 3V3 | | GND / 3V3 | |

SCK is 5 MHz (spi_frequency(5 MHz) on the 50 MHz SPI1 IP clock), mode 0, 8-bit.
Hardware CS0 opens one frame per 1 KiB full-duplex chunk, matching the STM32
slave's fixed 1 KiB stage. The chunk is moved by the FIFO-interrupt stream path,
not GDMA: this HAL's GDMA variant completes its RX half before any byte is
clocked and then wedges every later transfer in `HAL_BUSY`. If the READY line
is missing the transport still clocks a zero chunk every 500 ms, so the slave
is never left unserved.

Debug log: UART_LOG on PA7/PA8, 115200 8N1 (`[bw16] ...` lines).

## UART transport

Select with `BW16_TRANSPORT=uart`; the STM32 must be built with
`NETLINK_TRANSPORT=uart` and the same rate.

| BW16 module | Signal | STM32 | Direction |
|-------------|--------|-------|-----------|
| PB_1 | UART3_TX | PB11 (USART3_RX) | BW16 → STM32 |
| PB_2 | UART3_RX | PB10 (USART3_TX) | STM32 → BW16 |
| GND | | GND | |

115200 bit/s, 8N1, fixed: this peer does not advertise the Baud feature, so
the STM32 keeps its boot rate. RX runs from the UART interrupt into an
8 KiB ring, so a blocking 1520-byte transmit cannot overflow the hardware
FIFO; TX is synchronous. UART0 stays with the SDK console, and the SPI1 pins
remain unused in this mode.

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
- HELLO every 500 ms until HELLO_ACK; then WINDOW 4096 immediately.
- A HELLO that arrives while the link is already up means the STM32 rebooted
  faster than the silence timer: the link resets its peer-scoped framing state
  and re-announces the current Wi-Fi association with EVT UP/DOWN.
- PING every 1000 ms, WINDOW refresh every 500 ms.
- 3000 ms of silence resets the link and restarts HELLO.
- WIFI_SCAN blocks the Wi-Fi worker for a few seconds; the Resp is emitted by
  the link task when the scan finishes (up to 16 APs: rssi, SSID length, SSID).
  A second scan request while one is pending is answered `Status::Busy`.

## Build (WSL)

Requires the [ameba-rtos-d](https://github.com/ambiot/ambd_sdk) checkout and the
`asdk-10.3.1` x86_64 Linux toolchain:

```sh
BW16_TRANSPORT=spi \
AMEBA_SDK=~/ameba/sdk \
AMEBA_TOOLCHAIN=~/ameba/tc/asdk-10.3.1/linux/newlib \
bash bridges/bw16/build.sh
```

The script stages the app into the SDK's `src_hp`, regenerates its Makefile
(C++ with `-std=gnu++14`, `-DBW16_TRANSPORT_SPI=0|1`), wires
`bw16_app_start()` into the stock `main.c` (idempotently), builds `project_lp`
then `project_hp`, and copies the image set to `bridges/bw16/out/`:

- `km0_boot_all.bin` — KM0 boot (from `project_lp`)
- `km4_boot_all.bin` — KM4 bootloader
- `km0_km4_image2.bin` — combined KM0+KM4 application image

`out/Image_Tool/` holds the Realtek flasher.

Note: the SDK's `basic_types.h` defines `u8`/`u16`/`u32` as macros;
`bw16_wifi.h` includes the SDK headers first and undefines them, so the shared
codec's `Reader`/`Writer` member names stay intact.

## Flash

`out/flash_bw16.py` drives the AmebaD ROM UART bootloader, so no Windows GUI is
needed (a copy also lives in `tools/`):

```sh
python tools/flash_bw16.py COM9 --images bridges/bw16/out
```

It puts the board into ROM mode over RTS, uploads a RAM flashloader, writes and
verifies the three image sets above, then resets into the firmware and prints
the first seconds of the boot log.

Manual alternative:

1. Open `out/Image_Tool/ImageTool.exe`.
2. Put the BW16 in Burn+RST mode: hold **Burn**, tap **RST**, release **Burn**.
3. Select the COM port of the board (e.g. COM8).
4. Load the three bins above and press **Download**.

Do not flash over the STM32 wiring without checking ground and 3.3 V first.
