# Changelog

## 2026-12-20

### Added

- When both peers set `kFeatureAck`, Data frames carry a sequence number and Window carries a cumulative ACK. An unacknowledged frame is sent again after 40 ms. A peer without `Ack` keeps the old Data path.

### Changed

- The credit each side grants the peer is 11680 bytes (`kRxWindowBytes` and `NB_RX_WINDOW_BYTES`), matching the STM32 TCP window of 8 × 1460. The previous value was 8192 bytes.
- ESP32-C3 UART transmit queues a frame in an 8 KiB TX ring and does not wait for the shifter. The baud change still drains the transmitter first.
- The C3 bridge loop yields while UART receive data is waiting, and otherwise sleeps 1 ms.
- STM32 UART transmit uses DMA and returns before the last byte leaves the shifter. A baud change still waits for transfer complete.
- The STM32 lwIP send path no longer sleeps 2 ms while it waits for TCP acknowledgements or netlink credit.
- The default ESP32-C3 build leaves BLE off. Host-driven GATT is enabled with `-DNETBRIDGE_BLE=ON` and `CONFIG_BT_ENABLED=y`.
- SPI rings on the STM32, ESP32 host, ESP32-C3 bridge, and BW16 are 16384 bytes. The STM32 SPI transmit FIFO is 16384 bytes.
- The STM32 host accepts `NETLINK_SPI_CLOCK_HZ` as a CMake cache value and passes it to the firmware. The source default is 5000000.
- The ESP32-C3 bridge holds Wi-Fi frames that the driver refuses and returns credit only after a frame is queued.
- The C3 SPI master stops clocking when its receive ring cannot hold another chunk.
- The STM32 lwIP driver defers received frames while a link transmit is on the stack, and skips lwIP timers during that transmit.
- A periodic full credit refresh is sent only after the peer has been quiet.

### Why

Long HTTP downloads stalled because frames were dropped when a ring filled, because credit was returned before Wi-Fi accepted the bytes, and because lwIP input could re-enter `tcp_output`. The larger window needs rings that can hold the encoded bytes. Holding refused frames and deferring receive delivery keeps acknowledgements and data in order.

The credit window was raised from 8192 to 11680 bytes so a sender stops on the TCP window instead of stopping earlier on netlink credit. ACK exists because a bad CRC frame was dropped and only TCP retransmitted it, with an initial timeout of 3000 ms.

UART transmit waited for every frame to leave the wire, and the C3 loop slept 2 ms even when receive data was already queued. Those waits kept `/cat.jpg` well below the 4666667 baud line rate.

SPI at 5 MHz and 8 MHz completed single downloads, and a 20 s soak did not stay clean. The last SPI clock kept for that bench was 4 MHz. The bench images are now built for UART. At 8 MHz the link reported that rate, and downloads stalled after a few seconds. At 4 MHz, `/fireplace.mp4` downloaded steadily at about 220 KB/s.

## 2026-12-19

### Added

- STM32H743 support in the UART netlink host, with DMAMUX request routing.

The same STM32 SPI driver now contains STM32H743xx branches for SPI2, DMA, and DMAMUX, added together with the larger buffers on 2026-12-20. Both UART and SPI therefore run on the H743.

## 2026-12-17

### Changed

- ANSI log colors are enabled by default, and link log tags are short.

## 2026-12-16

### Added

- ESP32-C3 bridge dual-listen on SPI and UART, with SPI preferred and UART as backup.
- Host-driven BLE GATT over netlink on the ESP32-C3 and BW16 bridges.
- Configurable SPI clock.
- STM32 host BLE API.

### Why

One C3 image can serve a host built for either PHY. BLE on the bridge lets the host provision and advertise when the radio is on the coprocessor.
