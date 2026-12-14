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

## Layout

| Path | Contents |
|------|----------|
| `proto/netlink` | Frame codec (COBS + CRC-32C), messages, constants. No dependencies. |
| `hosts/stm32` | `netbridge::stm32`: STM32 side of the link plus the lwIP netif driver. |
| `bridges/esp32c3` | ESP-IDF project and its `netbridge_esp32c3` component. |
| `bridges/bw16` | AmebaD application, `build.sh`, and a Python flasher in `tools/`. |
| `tests` | Host unit tests for the codec and the hardware-free SDK headers. |

The wire format is identical on every transport and target: COBS-framed
messages with a CRC-32C, HELLO/HELLO_ACK handshake, absolute byte-credit
windows in both directions, 1 s PING and 3 s silence timeout, and a control
channel for Wi-Fi, stats, info and OTA. A transport advertises itself with the
`Spi` feature bit; the handshake rejects a peer built for the other PHY.

## STM32 component

`hosts/stm32` is an interface library. Its sources are compiled into the
consuming firmware target, which supplies the environment they expect:

- `kernel/rtos.h`, `kernel/net_mux.h`, `log.h`, `stm32f4xx.h` — the board
  kernel;
- lwIP 2.2 (`NO_SYS=1`) headers, `netif/ethernet.h`;
- `utils/dma_rx_ring.h`, `driver/pin.h`, `driver/uart.h` — board drivers.

`NETLINK_TRANSPORT` (`uart` default, or `spi`) selects the physical link and
sets `NETLINK_TRANSPORT_SPI` for every consumer, so the firmware and the bridge
image agree on the handshake. The UART link is USART3 at 460800 bit/s with a
DMA RX ring; the SPI link is SPI2 slave at 5 MHz.

A firmware project pulls the component in with FetchContent:

```cmake
include(FetchContent)
FetchContent_Declare(netbridge
  GIT_REPOSITORY <netbridge-url>
  GIT_TAG        v0.1.0)
FetchContent_MakeAvailable(netbridge)
target_link_libraries(appcore PRIVATE netbridge::stm32)
```

## Builds

Host tests (any platform with CMake and a C++17 compiler):

```sh
cmake -S . -B build && cmake --build build && ctest --test-dir build
```

ESP32-C3 (Windows or Linux, ESP-IDF 5.5 with the `esp32c3` target):

```sh
idf.py -C bridges/esp32c3/app -DNETLINK_TRANSPORT=uart build
```

BW16 (Linux or WSL; needs the AmebaD SDK and the `asdk` toolchain):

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
