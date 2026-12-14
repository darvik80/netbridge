# Linux userspace host (netbridge-linkd)

`netbridge-linkd` is the POSIX half of a netlink link. It owns one transport — a serial
port or a slave SPI device — runs the same protocol engine the firmware hosts run, and puts
the 802.3 frames it carries onto a TAP interface, so DHCP, routing and sockets stay in the
local kernel and nothing has to be built against a kernel tree. This page covers building
it, wiring either transport, and the options that decide how the line behaves.

![UART link](../../docs/linux-uart-link.svg)

## Daemon or module

Linux can carry this link in either half of the stack, and the choice is about who owns the
line. The daemon needs no kernel work at all and can be moved from one port to another at
run time, which makes it the right host for a USB adapter and the easier one to debug —
`tcpdump` on a TAP is ordinary. The kernel module in `hosts/linux-kmod` instead takes the
line the device tree describes and registers a real netdev, with no process between the
bridge and the network stack. Both speak the identical wire, and an image should carry one
of them: two hosts on one line each fight the other for the bridge, and for the name `nb0`.
The Buildroot init script encodes that preference and starts the module when it is
installed.

## Building

```sh
cmake -S . -B build -DNETBRIDGE_BUILD_LINKD=ON
cmake --build build
sudo build/hosts/linux/netbridge-linkd --uart /dev/ttyUSB0 --tap nb0
```

`NETBRIDGE_BUILD_LINKD` is off by default and the target is POSIX-only, so the option is a
hard error on Windows. The daemon builds as `netbridge-linkd` next to a static
`netbridge_linux` library, installs into `sbin`, and needs `CAP_NET_ADMIN` at run time
because creating a TAP is a privileged operation — a user build for testing the protocol
engine alone does not.

## Options

| Option | Default | Effect |
|--------|---------|--------|
| `--uart PATH` | — | serial port to own, e.g. `/dev/ttyUSB0` or `/dev/ttyAMA1` |
| `--spi PATH` | — | slave spidev to own, e.g. `/dev/spidev0.0`; exactly one of the two is required |
| `--tap NAME` | `nb0` | TAP interface to create |
| `--baud RATE` | `115200` | rate the line starts at |
| `--no-upgrade` | off | pin that rate instead of walking the ladder |
| `--mtu N` | `1500` | interface MTU, accepted in 576…65521 |
| `--spi-chunk N` | `1024` | bytes per chip-select frame, 64…65536 |
| `--ready-gpio N` | off | drive READY through `/sys/class/gpio/gpioN` |
| `--mac AA:BB:…` | adopt | pin a fixed hardware address |
| `--wifi-file PATH` | — | mode-600 file with SSID and passphrase, provisioned at start-up |
| `--stats N` | off | print link counters every N seconds |
| `-v` | off | verbose, including the frames' control traffic |

## UART

The port is opened non-blocking and set to raw 8N1 through `termios2` with `BOTHER`, which
is what lets the daemon ask for a rate that has no `B_` constant; the ladder therefore
works over a serial link the same way it does in firmware. Reads fill a 16 KiB ring and
writes drain an 8 KiB one through non-blocking `read()`/`write()`, so the engine never waits
on the port and a stalled peer cannot drop frames. Cross the data lines — the adapter's TX
into the bridge's RX — and tie the grounds together; both sides are 3.3 V TTL, so an RS-232
port or a 5 V adapter will damage the bridge, and the adapter's VCC pin is a level
reference rather than a supply for a radio.

Not every USB adapter sustains the top tiers. Where one cannot, pass `--no-upgrade` and the
line stays at `--baud`, which is also all a BW16 peer will ever negotiate.

## SPI

![SPI link](../../docs/linux-spi-link.svg)

Here the daemon is the slave, so the controller has to be running in target mode with a
slave protocol handler bound — the kernel exposes that as `/sys/class/spi_slave/spiN/slave`
— and the device-tree child under the controller must be named `slave`, because that is the
name the SPI core requires of a target description. If the port is still a master, the mode
ioctl fails and the daemon says so rather than guessing: check the device tree for
`spi-slave`. Once bound, each `SPI_IOC_MESSAGE` moves one chunk, 1024 bytes by default and
zero-padded at the tail, at mode 0 and 5 MHz with the bridge owning clock and chip select.

`--ready-gpio` drives the READY line the bridge reads to decide whether more chunks follow,
exporting the pin and setting its direction through the legacy sysfs interface if that has
not been done already. Without it the bridge probes every 500 ms, so the link still works
and the first frame after an idle period is late.

## The interface and the network

The TAP comes up with the bridge's station address when the association arrives, which is
what keeps the AP seeing one MAC for the pair; `--mac` pins an address instead. `nb0` needs
its own lease — `udhcpc -i nb0`, or the distribution's client — and any management interface
keeps its own, so a board reachable over `eth0` stays reachable while the bridge is being
debugged. `--mtu` is checked only against 576…65521: the wire carries at most 1520 bytes of
payload and the engine drops anything larger, so a bigger MTU asks the kernel for traffic the
link cannot send. The default 1500 fits.

## Provisioning Wi-Fi

`--wifi-file` reads a two-line file, SSID then passphrase, and warns unless its mode is 600;
the credentials are handed to the bridge, which stores them in its own flash, and the
daemon's copy is zeroed before it exits. The passphrase never appears on a command line, so
it does not land in a shell history or in `/proc`. Wi-Fi can also be steered at run time by
whatever control client the host application uses; the daemon's job is only to carry the
request.

## Watching it

`-v` prints the handshake, the ladder decisions and every rejected frame, and `--stats N`
repeats the link counters — credit, window, CRC errors, the peer's own numbers — which is
usually enough to tell a wiring problem from an AP problem. A bridge that advertises the
`Log` feature forwards its own records into the same output. For a headless bench, the
Buildroot tree packages this daemon as `netbridge-host`, configures it in
`/etc/default/netbridge` and starts it from `/etc/init.d/S50netbridge`; its QEMU image wires
the guest's second PL011 to a unix socket at `/tmp/netbridge-link.sock`, so a bridge or a
test harness can be attached without hardware.
