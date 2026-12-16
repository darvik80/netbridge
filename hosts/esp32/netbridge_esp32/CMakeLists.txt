# Reusable ESP32 host component: the host half of a netlink link.
#
# NETLINK_TRANSPORT selects the physical link. Both ends of one bench must use
# the same value; the bridge firmware and the STM32 host are configured with
# the same option name. Supported targets: esp32, esp32s3, esp32c3.

set(NETLINK_TRANSPORT "uart" CACHE STRING
    "netlink physical link: uart (UART driver) or spi (SPI slave)")
if(NOT NETLINK_TRANSPORT MATCHES "^(uart|spi)$")
    message(FATAL_ERROR "NETLINK_TRANSPORT must be uart or spi")
endif()

if(NETLINK_TRANSPORT STREQUAL "spi")
    set(NETLINK_LINK_SRC "net/net_link_spi.cpp")
else()
    set(NETLINK_LINK_SRC "net/net_link_uart.cpp")
endif()

idf_component_register(
    SRCS "net/net_link.cpp"
         "${NETLINK_LINK_SRC}"
         "net/net_link_task.cpp"
         "../../../proto/netlink/net_link_codec.cpp"
    INCLUDE_DIRS "." "include" "../../../proto"
    REQUIRES esp_netif esp_event lwip esp_timer
             esp_driver_uart esp_driver_spi esp_driver_gpio
)

if(NETLINK_TRANSPORT STREQUAL "spi")
    target_compile_definitions(${COMPONENT_LIB} PUBLIC NETLINK_TRANSPORT_SPI=1)
else()
    target_compile_definitions(${COMPONENT_LIB} PUBLIC NETLINK_TRANSPORT_SPI=0)
endif()

# Board-specific SPI clock (Kconfig). Falls back to net_link_config.h default.
if(CONFIG_NETBRIDGE_SPI_CLOCK_HZ)
    target_compile_definitions(${COMPONENT_LIB} PUBLIC
        NETLINK_SPI_CLOCK_HZ=${CONFIG_NETBRIDGE_SPI_CLOCK_HZ})
endif()
