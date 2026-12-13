set(NETLINK_TRANSPORT "uart" CACHE STRING
    "netlink physical link: uart (UART1) or spi (SPI2 master)")

if(NETLINK_TRANSPORT STREQUAL "spi")
    set(NETLINK_LINK_SRC "spi_link.cpp")
else()
    set(NETLINK_LINK_SRC "uart_link.cpp")
endif()

idf_component_register(
    SRCS "main.cpp"
         "bridge.cpp"
         ${NETLINK_LINK_SRC}
         "wifi_sta.cpp"
         "log_forward.cpp"
         "../../../shared/netlink/net_link_codec.cpp"
    INCLUDE_DIRS "." "../../../shared"
    REQUIRES esp_wifi nvs_flash esp_event esp_netif driver esp_driver_spi
             esp_timer mbedtls app_update
)

if(NETLINK_TRANSPORT STREQUAL "spi")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE NETLINK_TRANSPORT_SPI=1)
endif()
