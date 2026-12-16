# Reusable ESP32-C3 netlink bridge component.
#
# NETLINK_TRANSPORT selects the physical link. Both ends of one bench must use
# the same value; the STM32 side is configured with the same option name.

set(NETLINK_TRANSPORT "uart" CACHE STRING
    "netlink physical link: uart (UART1) or spi (SPI2 master)")
if(NOT NETLINK_TRANSPORT MATCHES "^(uart|spi)$")
    message(FATAL_ERROR "NETLINK_TRANSPORT must be uart or spi")
endif()

option(NETBRIDGE_BLE "Build NimBLE host-driven GATT (FeatureBle)" ON)

if(NETLINK_TRANSPORT STREQUAL "spi")
    set(NETLINK_LINK_SRC "spi_link.cpp")
else()
    set(NETLINK_LINK_SRC "uart_link.cpp")
endif()

set(NETBRIDGE_SRCS
    "bridge.cpp"
    "${NETLINK_LINK_SRC}"
    "wifi_sta.cpp"
    "log_forward.cpp"
    "../../../proto/netlink/net_link_codec.cpp")
set(NETBRIDGE_REQUIRES
    esp_wifi nvs_flash esp_event esp_netif driver esp_driver_spi
    esp_timer mbedtls app_update)

if(NETBRIDGE_BLE)
    list(APPEND NETBRIDGE_SRCS "bridge_ble.cpp")
    list(APPEND NETBRIDGE_REQUIRES bt)
endif()

idf_component_register(
    SRCS ${NETBRIDGE_SRCS}
    INCLUDE_DIRS "." "../../../proto"
    REQUIRES ${NETBRIDGE_REQUIRES}
)

if(NETLINK_TRANSPORT STREQUAL "spi")
    target_compile_definitions(${COMPONENT_LIB} PUBLIC NETLINK_TRANSPORT_SPI=1)
endif()
if(NETBRIDGE_BLE)
    target_compile_definitions(${COMPONENT_LIB} PUBLIC NETBRIDGE_BLE=1)
else()
    target_compile_definitions(${COMPONENT_LIB} PUBLIC NETBRIDGE_BLE=0)
endif()

# Master-side SPI clock; must match host CONFIG_NETBRIDGE_SPI_CLOCK_HZ.
set(NETLINK_SPI_CLOCK_HZ "5000000" CACHE STRING
    "SPI SCK Hz for the netlink master (bridge)")
if(NETLINK_TRANSPORT STREQUAL "spi")
    target_compile_definitions(${COMPONENT_LIB} PUBLIC
        NETLINK_SPI_CLOCK_HZ=${NETLINK_SPI_CLOCK_HZ})
endif()
