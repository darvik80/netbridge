#------------------------------------------------------------------------------
# netbridge::stm32 - the STM32 half of a netlink link.
#
# An interface library: the sources are compiled into the consuming firmware
# target, so they see that target's CMSIS, lwIP, RTOS and driver headers. The
# consumer must provide:
#
#   kernel/rtos.h, kernel/net_mux.h, log.h, stm32f4xx.h   (its own kernel)
#   lwip/*.h, netif/ethernet.h                            (lwIP 2.2, NO_SYS=1)
#   utils/dma_rx_ring.h, driver/pin.h, driver/uart.h      (board drivers)
#
# and link the lwIP core plus its own board support, exactly as the original
# firmware did before these files moved here.
#------------------------------------------------------------------------------
set(NETLINK_TRANSPORT "uart" CACHE STRING
    "netlink physical link: uart (USART3) or spi (SPI2 slave)")
if(NOT NETLINK_TRANSPORT MATCHES "^(uart|spi)$")
  message(FATAL_ERROR "NETLINK_TRANSPORT must be uart or spi")
endif()

if(NOT DEFINED NETBRIDGE_PROTO_DIR)
  get_filename_component(NETBRIDGE_PROTO_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../proto" ABSOLUTE)
endif()

add_library(netbridge_stm32 INTERFACE)
add_library(netbridge::stm32 ALIAS netbridge_stm32)

target_include_directories(netbridge_stm32 INTERFACE
  ${CMAKE_CURRENT_SOURCE_DIR}   # net/...
  ${NETBRIDGE_PROTO_DIR}        # netlink/...
)

target_sources(netbridge_stm32 INTERFACE
  ${CMAKE_CURRENT_SOURCE_DIR}/net/net_link.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/net/lwip_netifs.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/net/lwip_net_driver.cpp
  ${NETBRIDGE_PROTO_DIR}/netlink/net_link_codec.cpp
)

if(NETLINK_TRANSPORT STREQUAL "spi")
  target_sources(netbridge_stm32 INTERFACE
    ${CMAKE_CURRENT_SOURCE_DIR}/net/net_link_spi.cpp)
  target_compile_definitions(netbridge_stm32 INTERFACE NETLINK_TRANSPORT_SPI=1)
  set(NETLINK_SPI_CLOCK_HZ "5000000" CACHE STRING
      "SPI SCK Hz; must match the bridge NETLINK_SPI_CLOCK_HZ")
  target_compile_definitions(netbridge_stm32 INTERFACE
    NETLINK_SPI_CLOCK_HZ=${NETLINK_SPI_CLOCK_HZ})
else()
  target_sources(netbridge_stm32 INTERFACE
    ${CMAKE_CURRENT_SOURCE_DIR}/net/net_link_uart.cpp)
  target_compile_definitions(netbridge_stm32 INTERFACE NETLINK_TRANSPORT_SPI=0)
endif()

target_compile_features(netbridge_stm32 INTERFACE cxx_std_14)
