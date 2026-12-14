# netbridge

Coprocessor network bridges and the host-side netlink SDK. An STM32 runs the
application stack (lwIP, DHCP, DNS, TCP) and forwards 802.3 frames to a Wi-Fi
bridge over a framed, credit-managed link; the bridge owns only the radio and
the PHY transport.

Two bridge targets share one wire contract:

- `bridges/esp32c3` — ESP32-C3, ESP-IDF component (`netbridge_esp32c3`),
  UART or SPI transport, Wi-Fi station, OTA.
- `bridges/bw16` — RTL8720DN (AmebaD), real-time SDK app, UART or SPI
  transport, Wi-Fi station, no OTA.

An STM32, an ESP32-family chip or a Linux machine can be the host; all three run
the same protocol engine and expose an Ethernet-style interface to their IP
stack. On Linux that interface is a netdev: a kernel module on a serdev UART, or
the linkd daemon on a TAP.

## Layout

| Path | Contents |
|------|----------|
| `proto/netlink` | Frame codec (COBS + CRC-32C), messages, constants. No dependencies. |
| `hosts/stm32` | `netbridge::stm32`: STM32 side of the link plus the lwIP netif driver. |
| `hosts/esp32` | `netbridge_esp32`: ESP-IDF component for esp32 / esp32s3 / esp32c3 hosts with an esp_netif driver. |
| `hosts/linux` | `netbridge-linkd`: POSIX host with a TAP interface over UART or a slave spidev. |
| `hosts/linux-kmod` | `netbridge.ko`: Linux kernel host, an Ethernet netdev on a serdev UART or an SPI target, plus `nbctl`. |
| `buildroot` | BR2_EXTERNAL tree: `netbridge-host` and `netbridge-kmod` packages and images for QEMU aarch64, Lichee Pi Zero and Lichee Nano. |
| `examples` | `esp32_host` (full IDF project) and `stm32` (integration example for `hosts/stm32`). |
| `bridges/esp32c3` | ESP-IDF project and its `netbridge_esp32c3` component. |
| `bridges/bw16` | AmebaD application, `build.sh`, and a Python flasher in `tools/`. |
| `docs` | Wiring diagrams: the UART and SPI links per host, the ESP32-C3 bridge pinout, and the Lichee boards. |
| `docker` | Container images used by `build.py --docker`. |
| `tests` | Host unit tests for the codec and the hardware-free SDK headers. |

Every host and bridge directory carries a README of its own — `hosts/stm32`,
`hosts/esp32`, `hosts/linux`, `hosts/linux-kmod`, `bridges/esp32c3` and `bridges/bw16` —
with the pins that board takes, the diagram to wire it by, and the commands that build it.
This page is the map; those are the instructions.

The wire format is identical on every transport and target: COBS-framed
messages with a CRC-32C, HELLO/HELLO_ACK handshake, absolute byte-credit
windows in both directions, 1 s PING and 3 s silence timeout, and a control
channel for Wi-Fi, stats, info and OTA. A transport advertises itself with the
`Spi` feature bit; a peer built for the other PHY is noticed and named in a
warning, because the frames themselves are identical on either line.

## Wiring

UART — the STM32 host runs USART3 to the bridge's UART (ESP32-C3 UART1 or
BW16 UART3). The link boots at 115200 bit/s and is raised over the ladder when
both sides advertise the Baud feature; the BW16 has no such feature and stays
at the boot rate.

![UART link](docs/uart-link.svg)

SPI — the bridge is the master and owns the clock, the host is the slave. The
rate is fixed at 5 MHz; READY tells the master whether the host still has data
queued, and one chip-select frame carries ~1 KiB.

![SPI link](docs/spi-link.svg)

## STM32 component

`hosts/stm32` is an interface library. Its sources are compiled into the
consuming firmware target, which supplies the environment they expect:

- `kernel/rtos.h`, `kernel/net_mux.h`, `log.h`, `stm32f4xx.h` — the board
  kernel;
- lwIP 2.2 (`NO_SYS=1`) headers, `netif/ethernet.h`;
- `utils/dma_rx_ring.h`, `driver/pin.h`, `driver/uart.h` — board drivers.

`NETLINK_TRANSPORT` (`uart` default, or `spi`) selects the physical link and
sets `NETLINK_TRANSPORT_SPI` for every consumer, so the firmware and the bridge
image agree on the handshake. The UART link is USART3 with a DMA RX ring: it
boots at 115200 bit/s and, when both sides advertise the Baud feature, the host
walks the rate ladder up to about 4 Mbaud, keeping the highest tier that passes
the switch handshake and the integrity probe. The SPI link is SPI2 slave at
5 MHz.

A firmware project pulls the component in with FetchContent:

```cmake
include(FetchContent)
FetchContent_Declare(netbridge
  GIT_REPOSITORY https://github.com/darvik80/netbridge.git
  GIT_TAG        v0.2.0)
FetchContent_MakeAvailable(netbridge)
target_link_libraries(appcore PRIVATE netbridge::stm32)
```

See `hosts/stm32/README.md` for the pins each transport takes and the environment
contract, and `examples/stm32` for the start-up order.

## ESP32 host component

`hosts/esp32` is an ESP-IDF component (`netbridge_esp32`) that plays the same
role on esp32, esp32s3 and esp32c3 targets:

- the protocol engine runs on its own FreeRTOS task; lwIP transmit and receive
  cross it through static frame pools, and control calls (Wi-Fi, stats, OTA,
  baud) are queued to that task, so they may be called from any application
  task;
- `NETLINK_TRANSPORT` selects the transport: `uart` uses the IDF UART driver
  with the same baud ladder as the STM32 side, `spi` runs this chip as an SPI
  slave because the bridge owns the clock (Kconfig sets the pins and the
  READY output);
- `esp_netif` gets a custom Ethernet-style driver, so DHCP and sockets work
  unchanged; the interface follows the bridge association and comes up on the
  bridge's Evt Up.

The interface is bridged, not a second radio: Wi-Fi credentials are given to
the bridge once with `wifi_config(ssid, pass, save)`.

```sh
idf.py -C examples/esp32_host set-target esp32c3   # or esp32 / esp32s3
idf.py -C examples/esp32_host -DNETLINK_TRANSPORT=uart build
```

`hosts/esp32/README.md` lists the pin defaults each target gets from the component Kconfig
and the slave geometry of the SPI link.

## Linux host

Linux can carry the link in either half of the stack: a kernel module that owns the
line and registers a netdev, or a daemon that owns a port and creates a TAP. Both
run the same protocol engine and speak the same wire.

### Kernel host

`hosts/linux-kmod` builds `netbridge.ko`. The module binds the line the device tree
describes — a serdev slave under a UART, or an SPI target — drives the baud ladder
itself and registers an ordinary Ethernet interface, so nothing sits between the
bridge and the network stack:

```sh
make -C hosts/linux-kmod KDIR=/path/to/linux/build          # netbridge.ko + nbctl
make -C hosts/linux-kmod KDIR=/path/to/linux/build ARCH=arm CROSS_COMPILE=arm-linux-gnueabi-
sudo make -C hosts/linux-kmod KDIR=/path/to/linux/build install
```

`hosts/linux-kmod/README.md` covers the kernel options both bindings need and shows the
device-tree node for each.

The line is described in the device tree rather than on a command line, and the
kernel needs `SERIAL_DEV_BUS` with `SERIAL_DEV_CTRL_TTYPORT`:

```dts
&uart1 {
	status = "okay";

	netbridge {
		compatible = "netbridge,netlink";
		local-mac-address = [02 00 00 00 00 01];	/* optional */
	};
};
```

Without a fixed address the interface adopts the bridge station address on Evt
Up, as the daemon does; with one, `ip link set ... address` is refused. The netdev
comes up as `nb0`, `nb1`, ... and `netbridge.baud_auto=0` pins the line at the
boot rate instead of walking the ladder.

The same compatible binds an SPI target, where the kernel needs `SPI_SLAVE` built in —
not as a module, because the module needs its symbols to be present at build time — and
the controller must be one that can be a target. The node under the controller is
called `slave`, because that is the name the SPI core requires of a target
description, and it carries no `reg`: the bridge picks the chip select:

```dts
&spi1 {
	status = "okay";

	slave {
		compatible = "netbridge,netlink";
		spi-max-frequency = <5000000>;
		ready-gpios = <&pio PB 12 GPIO_ACTIVE_HIGH>;	/* optional */
	};
};
```

The link keeps the contract the daemon holds over a slave spidev: SPI mode 0, one
1024-byte chunk per chip-select frame, the bridge owning the clock. `READY` tells
the master that bytes wait behind the chunk in flight; a board that leaves the pin
unwired still works, because the bridge also probes the line while it looks idle.
An SPI line has no rate for the module to choose, so `nbctl baud` is refused and
the ladder is never walked.

`nbctl` is the control client. It talks generic netlink through plain sockets —
no libnl or libmnl — over the `netbridge` family, which also carries the event
group:

| Command | Effect |
|---------|--------|
| `nbctl status nb0` | link state, credit, counters and association |
| `nbctl stats nb0` | the same plus the bridge's own counters |
| `nbctl wifi nb0 [connect\|disconnect]` | query or steer the station |
| `nbctl scan nb0` | the access points the bridge can hear |
| `nbctl provision nb0 SSID [FILE]` | store credentials and connect |
| `nbctl baud nb0 2625000` | move the line to a ladder rate now |
| `nbctl watch` | print link and association events |

`provision` reads the passphrase with terminal echo off (or from a mode-600
file) and marks it for the bridge's own flash, so the host keeps no credential
anywhere: nothing on disk, and the RAM copy is zeroed when the module unloads.

### Userspace host

`hosts/linux` builds `netbridge-linkd`, the POSIX half of a link. It owns one
transport, runs the same protocol engine as the firmware hosts and puts the
802.3 frames on a TAP interface, so DHCP, routing and sockets stay in the local
kernel:

```sh
cmake -S . -B build -DNETBRIDGE_BUILD_LINKD=ON
cmake --build build
sudo build/hosts/linux/netbridge-linkd --uart /dev/ttyUSB0 --tap nb0
```

The daemon's own page, `hosts/linux/README.md`, lists every option with its default and says
what each one does to the line.

- UART: raw 8N1 with `termios2`/`BOTHER` for the baud ladder; `--no-upgrade`
  pins the initial rate.
- SPI: the daemon is the slave, so the spidev controller must run in target
  mode and the device tree child node must be named `slave`. `--ready-gpio N`
  drives READY through sysfs.
- The TAP adopts the bridge station address on Evt Up and comes up with it;
  `--mac` pins a fixed address instead. Wi-Fi credentials can be provisioned
  from a mode-600 two-line file with `--wifi-file`.

## Buildroot

`buildroot/` is a BR2_EXTERNAL tree with both hosts: `netbridge-host` packages
the daemon and `netbridge-kmod` the kernel module plus `nbctl`. It adds
`netbridge_qemu_aarch64_defconfig`, an aarch64 virt image that starts the daemon
from BusyBox init:

```sh
make -C /path/to/buildroot BR2_EXTERNAL="$PWD/buildroot" netbridge_qemu_aarch64_defconfig
make -C /path/to/buildroot
/path/to/buildroot/output/images/start-qemu.sh
```

The daemon is configured in `/etc/default/netbridge` (transport, port, TAP,
baud ladder) and started by `/etc/init.d/S50netbridge`, which prefers the kernel
module when a board installs it and falls back to the daemon otherwise; one image
carries one host, because both would fight for the same line and the same `nb0`.
The QEMU image wires its second PL011 (guest `/dev/ttyAMA1`) to a unix socket,
`/tmp/netbridge-link.sock` by default (`NETBRIDGE_LINK_SOCK` overrides it), so
a bridge or a test harness attaches without hardware. `eth0` stays the
management interface; run `udhcpc -i nb0` once the bridge associates. The
kernel carries TUN, spidev/spi-slave and GPIO sysfs; the virt machine has no
SPI controller, so the SPI transport is exercised on real hardware only.

### Lichee Pi Zero and Lichee Nano

Two Allwinner boards get their own defconfig, and both run the kernel host: the
external DTS patch adds a serdev child under UART1 for the module to bind, and
leaves UART0 as the boot console. There is no port to name and no daemon to
configure — the device tree *is* the link configuration:

```sh
make -C /path/to/buildroot BR2_EXTERNAL="$PWD/buildroot" netbridge_licheepi_zero_defconfig
make -C /path/to/buildroot BR2_EXTERNAL="$PWD/buildroot" netbridge_licheepi_nano_defconfig
```

Build one board at a time: each defconfig resets the Buildroot configuration,
so use a separate output directory (`O=`) or a separate tree to keep both.

| Board | SoC | Image | Link pins | Console |
|-------|-----|-------|-----------|---------|
| Lichee Pi Zero | V3s | `output/images/sdcard.img` (SD card) | PE21 TX / PE22 RX (header IO-E21/IO-E22) | UART0 PB8/PB9 |
| Lichee Nano | F1C100s | `output/images/flash.bin` (SPI NOR, FEL mode) | PA3 TX / PA2 RX | UART0 PE0/PE1 |

![Lichee Pi Zero UART link](docs/licheepi-zero-link.svg)

![Lichee Nano UART link](docs/licheepi-nano-link.svg)

The Zero image follows the upstream sipeed board layout (u-boot, FAT boot
partition, ext4 root). The Nano image is the upstream 16 MB SPI-flash layout
(u-boot, DTB, 5 MB kernel, JFFS2 root); the kernel fragment re-enables the
network stack that the size-tuned sipeed fragment turns off. Flash it with
`sunxi-fel` as described in `board/sipeed/licheepi_nano/readme.txt` in Buildroot.

Both boards install `netbridge.ko` and `nbctl`, and the `SERIAL_DEV_BUS` and
`SERIAL_DEV_CTRL_TTYPORT` options the module needs come from the package and from
the board fragments; the module and the client are C, so the internal toolchain no
longer needs C++ on the size-tuned Nano image. Both board overlays share the init
script with the QEMU image (`board/common/rootfs-overlay`) and add only their own
`/etc/default/netbridge`, which the module ignores.

After the board boots, `ip link` shows `nb0` and the link comes up on its own;
`nbctl status nb0` reports the handshake, the line rate and the bridge
association, and the network itself starts with `udhcpc -i nb0`. Wi-Fi is
provisioned once, with the passphrase typed at the prompt rather than passed as an
argument:

```sh
nbctl scan nb0
nbctl provision nb0 MySSID
```

The bridge keeps the credentials in its own flash and reconnects after a reboot,
so the board holds no secrets on disk.

There is no SPI wiring for these two boards because there is nothing to wire: the
netbridge SPI transport needs the host to answer as a target, and the Allwinner
SPI block on both SoCs — `spi0` on the V3s, `spi0`/`spi1` on the F1C100s, all
`allwinner,sun8i-h3-spi` — is driven by `spi-sun4i`, which registers a master and
implements no target mode. On the Nano SPI0 (PC0–PC3) is the on-board 16 MB boot
NOR, and the V3s has only that one block, also on PC0–PC3. The picture such a
line would take is `docs/linux-spi-link.svg`; it belongs to a board with a
target-capable controller, and these two are not it. The UART transport,
including the baud ladder, is what the defconfigs set up.

## Builds

Host tests (any platform with CMake and a C++17 compiler):

```sh
cmake -S . -B build && cmake --build build && ctest --test-dir build
```

Linux kernel host (needs a prepared kernel tree or installed headers; Buildroot
and the distribution kernel packages both provide one):

```sh
make -C hosts/linux-kmod KDIR=/lib/modules/$(uname -r)/build
```

ESP32-C3 (Windows or Linux, ESP-IDF 5.5 with the `esp32c3` target):

```sh
idf.py -C bridges/esp32c3/app -DNETLINK_TRANSPORT=uart build
```

See `bridges/esp32c3/README.md` for the link pins, flashing and OTA.

ESP32 host example (any of esp32, esp32s3, esp32c3):

```sh
idf.py -C examples/esp32_host set-target esp32
idf.py -C examples/esp32_host -DNETLINK_TRANSPORT=uart build
```

BW16 (Linux; on Windows the same script runs through WSL, or use Docker
below; needs the AmebaD SDK and the `asdk` toolchain):

```sh
BW16_TRANSPORT=uart AMEBA_SDK=~/ameba/sdk \
  AMEBA_TOOLCHAIN=~/ameba/tc/asdk-10.3.1/linux/newlib \
  bash bridges/bw16/build.sh
```

Flashing the BW16 image set from Windows:

```sh
python tools/flash_bw16.py COM9 --images bridges/bw16/out
```

See `bridges/bw16/README.md` for wiring and the flash procedure.

## Toolchains

`tools/toolchains.json` is the manifest: per platform (win32, linux) it lists
the xpack `arm-none-eabi` and `openocd` archives with URL and SHA-256; ESP-IDF
and the AmebaD SDK are detected, not downloaded.

`tools/bootstrap.py` installs the manifest into `.toolchains/<platform>/<tool>`,
shares one download cache in `.toolchains/downloads`, and writes
`env.sh`/`env.ps1` exporting the tool paths. Re-running is idempotent.

```sh
python tools/bootstrap.py                 # all managed tools
python tools/bootstrap.py --only openocd  # one tool
python tools/bootstrap.py --offline       # cache only
python tools/bootstrap.py --bundle        # zip verified archives into tools/dist
```

External SDKs come from environment variables (`IDF_PATH`, `AMEBA_SDK`,
`AMEBA_TOOLCHAIN`) or the usual install locations; the script prints what it
found and what it is missing.

`tools/build.py` drives every build on the current platform, using Ninja when
present and MinGW Makefiles otherwise on Windows, and WSL for the BW16 build:

```sh
python tools/build.py tests
python tools/build.py c3 --transport uart
python tools/build.py bw16 --transport spi
python tools/build.py all --transport both
```

Build trees are platform-tagged (`build/host-tests-<platform>`,
`build/c3-<transport>-<platform>`) so Windows and WSL never share a CMake
cache. BW16 images are copied to `out/<transport>`, ready for the flasher.

## Docker

`--docker` moves the bridge builds into Linux containers, so only Docker is
needed on the host:

```sh
python tools/build.py c3 --docker
python tools/build.py bw16 --docker
```

The C3 builds run in the official `espressif/idf:v5.5.1` image
(`NETBRIDGE_IDF_IMAGE` overrides it) and use `build/c3-<transport>-docker`.
The BW16 builds use `docker/bw16.Dockerfile` (Debian with make and Python),
binding the AmebaD SDK writable and the asdk toolchain read-only; set
`AMEBA_SDK` and `AMEBA_TOOLCHAIN` to paths the Docker daemon can mount. On
Windows that means paths on a shared drive, or `~/ameba/...` when the helper
runs inside WSL with Docker Desktop's WSL integration enabled — the daemon
cannot mount WSL paths from the Windows side.

Artifacts land in `build/` and `out/` exactly as in the native builds.

## License

MIT
