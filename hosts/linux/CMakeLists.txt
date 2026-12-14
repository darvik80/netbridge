#------------------------------------------------------------------------------
# Linux host: netbridge-linkd - the POSIX netlink host with a TAP interface.
#
# The daemon selects the transport at run time, so one image serves both the
# UART and the SPI link. The UART side uses termios2/BOTHER for the baud
# ladder; the SPI side expects a controller in slave mode (spi-slave in the
# device tree plus a slave protocol handler).
#------------------------------------------------------------------------------
include(GNUInstallDirs)
find_package(Threads REQUIRED)

add_library(netbridge_linux STATIC
  net/link_engine.cpp
  net/uart_transport.cpp
  net/spi_transport.cpp
  net/tap_device.cpp
  net/log.cpp
  ${NETBRIDGE_PROTO_DIR}/netlink/net_link_codec.cpp
)

target_include_directories(netbridge_linux PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}   # net/...
  ${NETBRIDGE_PROTO_DIR}        # netlink/...
)
target_compile_features(netbridge_linux PUBLIC cxx_std_17)
target_compile_options(netbridge_linux PRIVATE -Wall -Wextra -Wshadow)
target_link_libraries(netbridge_linux PUBLIC Threads::Threads)

add_executable(netbridge-linkd app/main.cpp)
target_link_libraries(netbridge-linkd PRIVATE netbridge_linux)
target_compile_options(netbridge-linkd PRIVATE -Wall -Wextra -Wshadow)

install(TARGETS netbridge-linkd RUNTIME DESTINATION ${CMAKE_INSTALL_SBINDIR})
