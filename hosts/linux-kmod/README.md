# Linux kernel host (netbridge.ko)

`netbridge.ko` is the Linux host that sits inside the kernel: it binds the line the device
tree describes — a serdev slave under a UART, or an SPI target — runs the netlink protocol
engine there, and registers an ordinary Ethernet interface, so nothing stands between the
bridge and the network stack. `nbctl` is its control client and talks to it over a generic
netlink family. This page covers what the kernel must be configured with, how each line is
described, and how to drive the link once it exists.

![UART link](../../docs/linux-uart-link.svg)

## What is in the directory

Four sources build the link itself: `nb_codec.c` for the frame codec, `nb_link.c` for the
protocol engine, `nb_net.c` for the netdev lifecycle the two bindings share, and `nb_genl.c`
for the control family. Two more attach the engine to a bus — `nb_serdev.c` for a UART and
`nb_spi.c` for an SPI target — and each is compiled only when the kernel it is built against
can host it. `nb_uapi.h` is the wire contract between the module and `nbctl.c`, and the
`Makefile` builds the module and the client separately, because the client needs nothing but
libc.

## Kernel configuration

A UART line needs `SERIAL_DEV_BUS` with `SERIAL_DEV_CTRL_TTYPORT`: the first registers the
UART core's dev bus that the module binds to, the second lets a serdev driver claim a port
that a tty could otherwise take. An SPI line needs `SPI_SLAVE`, which is where the target
half of the SPI API lives, including the `spi_target_abort()` the teardown depends on.

Both options have to be built in rather than as modules, and the Makefile enforces that
rather than discovering it at load time: each object joins the module only when its option
is `y`, and the same test defines the macro `netbridge.h` uses to declare the binding, so a
declared register function always has a definition behind it. With neither option the build
stops with a message instead of producing a module that cannot bind anything.

## Building

```sh
make -C hosts/linux-kmod KDIR=/path/to/linux/build
make -C hosts/linux-kmod KDIR=/path/to/linux/build ARCH=arm CROSS_COMPILE=arm-linux-gnueabi-
make -C hosts/linux-kmod nbctl CC=arm-linux-gnueabi-gcc
sudo make -C hosts/linux-kmod KDIR=/path/to/linux/build install
```

`KDIR` (or `KERNEL_DIR`) is the only path the build needs and is never written into the
Makefile: it names a prepared kernel tree or the installed headers, which Buildroot and the
distribution header packages both provide. `install` runs `modules_install` and copies
`nbctl` to `/usr/bin`. In a Buildroot tree the `netbridge-kmod` package does all of this and
turns on the two serial-dev options for you.

## The UART line

The device tree is the configuration; there is no port to name and no daemon to start.

```dts
&uart1 {
	status = "okay";

	netbridge {
		compatible = "netbridge,netlink";
		local-mac-address = [02 00 00 00 00 01];	/* optional */
	};
};
```

At probe the module opens the serdev device, sets 115200 bit/s with no flow control, and
registers the interface as `nb0`, then `nb1` for a second line. The UART core's own buffer
absorbs the incoming stream and the engine writes through `serdev_device_write()`, taking the
short count as the line being busy, so there is no ready signal and no flow-control wire on
this transport.

Without a fixed address the interface adopts the bridge's station address when the
association arrives, which is what keeps the access point seeing a single MAC for the pair.
The adoption is skipped rather than queued while the interface is running, so bring `nb0` up
after the bridge joins, or set the address yourself. With `local-mac-address` — or the
inherited `mac-address` property — the address is pinned and `ip link set ... address` is
refused with `EBUSY`. `netbridge.baud_auto=0` pins the line at the boot
rate instead of walking the ladder, which is the knob to reach for when a line driver or a
long cable cannot hold 4.666 Mbaud.

## The SPI line

![SPI link](../../docs/linux-spi-link.svg)

The same compatible binds an SPI target. The node under the controller is called `slave`,
because that is the name the SPI core requires of a target description, and it carries no
`reg`: the bridge picks the chip select.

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

Probe refuses a controller that is not a target — the bridge owns the clock, and a master
controller would be waiting for someone else to start — and refuses any mode but 0. The
transfer geometry is fixed: one 1024-byte chunk per chip-select frame at 5 MHz, with a 4 KiB
ring behind it and short chunks zero-padded, because padding reads as framing delimiters on
the other end. `ready-gpios` is optional; a board that leaves the pin unwired still works,
since the bridge also probes the line while it looks idle, at the cost of up to 500 ms of
latency on the first frame after a quiet period.

An SPI line has no rate for the module to choose, so the ladder is never walked and
`nbctl baud` is answered with `EOPNOTSUPP`.

## Driving the link with nbctl

`nbctl` talks generic netlink through plain sockets — no libnl, no libmnl — over the
`netbridge` family, whose `events` multicast group carries link and association changes.

| Command | Effect |
|---------|--------|
| `nbctl status nb0` | link state, credit, counters and association |
| `nbctl stats nb0` | the same plus the bridge's own counters |
| `nbctl wifi nb0 [connect\|disconnect]` | query or steer the station |
| `nbctl scan nb0` | the access points the bridge can hear |
| `nbctl provision nb0 SSID [FILE]` | store credentials and connect |
| `nbctl baud nb0 2625000` | move the line to a ladder rate now |
| `nbctl watch` | print link and association events |

`provision` reads the passphrase with terminal echo off, or from a mode-600 file, and marks
it for the bridge's own flash: the host keeps no credential anywhere, nothing on disk, and
the kernel copy is zeroed when the module unloads.

## Boards that run this host

The Buildroot tree ships two images that use the module rather than the daemon, and in both
cases the external device-tree patch is what configures the link.

![Lichee Pi Zero UART link](../../docs/licheepi-zero-link.svg)

![Lichee Nano UART link](../../docs/licheepi-nano-link.svg)

| Board | SoC | Link pins | Console |
|-------|-----|-----------|---------|
| Lichee Pi Zero | V3s | PE21 TX / PE22 RX (header IO-E21/IO-E22) | UART0 PB8/PB9 |
| Lichee Nano | F1C100s | PA3 TX / PA2 RX | UART0 PE0/PE1 |

After the board boots, `ip link` shows `nb0`, the link comes up on its own, and
`udhcpc -i nb0` starts the network. Neither SoC has an SPI line to draw: the V3s carries a
single SPI block and the F1C100s two, all of them `allwinner,sun8i-h3-spi`, and the mainline
driver for that compatible — `spi-sun4i` — registers a master and has no target mode, while
the netbridge SPI transport asks the host to answer as the target. The Nano's SPI0 (PC0–PC3)
is also the on-board 16 MB boot NOR. The SPI diagram above therefore describes a different
board; on these two the link is UART, with the ladder.

## Timing

The engine keeps the same contract as the firmware hosts and the daemon, because the wire is
the asset: HELLO every 500 ms until it is answered, PING every 1000 ms, window refresh every
500 ms, and a link reset after 3000 ms of silence. The baud ladder is attempted five seconds
after the link comes up and a tier is kept only if it survives a 64-frame integrity probe
inside a fifteen-second settling window; a tier that then misbehaves demotes the line, and a
link that falls silent returns to 115200 bit/s.
