# BW16 netlink peer (RTL8720DN)

Second Wi-Fi coprocessor for the STM32F407, alongside the ESP32-C3. It speaks
the same netlink SPI link as the C3 (`shared/netlink`), so from the STM32's
point of view any master that completes the handshake is a valid peer. The C3
setup and the STM32 firmware are untouched.

This milestone keeps the link up only: HELLO / HELLO_ACK handshake, PING / PONG
heartbeats and WINDOW credit refresh. Bridged 802.3 traffic, Wi-Fi init and OTA
are not forwarded yet; control requests are answered with `Status::Unsupported`.

## Board

Ai-Thinker BW16-Kit V1.2 with the RTL8720DN module (KM0 + KM4, 2 MB flash).
The app runs on KM4; KM0 runs the stock boot image.

## Wiring to the STM32

The STM32 is the SPI slave (`firmware/src/net/net_link_spi.h`); the BW16 is the
SPI1 master. All signals are 3.3 V; tie grounds together.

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

## Protocol parameters

- Features advertised: Spi | Log | Stats | Ota (`0x001E`), no Baud on this link.
- HELLO every 500 ms until HELLO_ACK; then WINDOW 4096 immediately.
- PING every 1000 ms, WINDOW refresh every 500 ms.
- 3000 ms of silence resets the link and restarts HELLO.
- Control requests are answered `Status::Unsupported`, so the STM32 logs the
  boot Wi-Fi config as rejected once and keeps `wifi=down` without retrying.

## Build (WSL)

Requires the [ameba-rtos-d](https://github.com/ambiot/ambd_sdk) checkout and the
`asdk-10.3.1` x86_64 Linux toolchain:

```sh
AMEBA_SDK=~/ameba/sdk \
AMEBA_TOOLCHAIN=~/ameba/tc/asdk-10.3.1/linux/newlib \
bash coprocessor/bw16/build.sh
```

The script stages the app into the SDK's `src_hp`, regenerates its Makefile
(C++ with `-std=gnu++14`), wires `bw16_app_start()` into the stock `main.c`
(idempotently), builds `project_lp` then `project_hp`, and copies the image set
to `coprocessor/bw16/out/`:

- `km0_boot_all.bin` — KM0 boot (from `project_lp`)
- `km4_boot_all.bin` — KM4 bootloader
- `km0_km4_image2.bin` — combined KM0+KM4 application image

`out/Image_Tool/` holds the Realtek flasher. Build log for the last run:
`/tmp/bw16-build.log` when run as above.

Note: the SDK's `basic_types.h` defines `u8`/`u16`/`u32` as macros; `bw16_link.h`
undefines them after the SDK headers so the shared codec's `Reader`/`Writer`
member names stay intact.

## Flash

`out/flash_bw16.py` drives the AmebaD ROM UART bootloader, so no Windows GUI is
needed:

```sh
python coprocessor/bw16/out/flash_bw16.py COM9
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
