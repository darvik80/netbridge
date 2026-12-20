# Reusable ESP32-C3 netlink bridge component.
#
# The bridge dual-listens on UART1 and SPI2, then locks to the host PHY
# (SPI preferred, UART backup). Hosts remain single-PHY builds.

option(NETBRIDGE_BLE "Build NimBLE host-driven GATT (FeatureBle)" OFF)

set(NETBRIDGE_SRCS
    "bridge.cpp"
    "uart_link.cpp"
    "spi_link.cpp"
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

if(NETBRIDGE_BLE)
    target_compile_definitions(${COMPONENT_LIB} PUBLIC NETBRIDGE_BLE=1)
else()
    target_compile_definitions(${COMPONENT_LIB} PUBLIC NETBRIDGE_BLE=0)
endif()

# Master-side SPI clock; must match host CONFIG_NETBRIDGE_SPI_CLOCK_HZ.
set(NETLINK_SPI_CLOCK_HZ "5000000" CACHE STRING
    "SPI SCK Hz for the netlink master (bridge)")
target_compile_definitions(${COMPONENT_LIB} PUBLIC
    NETLINK_SPI_CLOCK_HZ=${NETLINK_SPI_CLOCK_HZ})
