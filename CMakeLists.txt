cmake_minimum_required(VERSION 3.21)

#------------------------------------------------------------------------------
# netbridge - coprocessor network bridges and the host-side netlink SDK.
#
# Layout:
#   proto/netlink          wire format shared by every side (C++17, no deps)
#   hosts/stm32            netbridge::stm32, compiled into an STM32 firmware
#   hosts/linux            netbridge-linkd, a TAP host for Linux (optional)
#   bridges/esp32c3        ESP-IDF project (own build)
#   bridges/bw16           AmebaD project, built inside WSL (own build)
#   tools/                 toolchain bootstrap and build helpers
#   tests/                 host unit tests for the protocol and SDK
#
# The C3 and BW16 images are built by their own SDKs; this project only needs
# a host compiler for the tests. Firmware projects pull hosts/stm32 in through
# FetchContent and link netbridge::stm32.
#------------------------------------------------------------------------------
project(netbridge VERSION 0.3.0 LANGUAGES C CXX)

set(NETBRIDGE_PROTO_DIR "${CMAKE_CURRENT_SOURCE_DIR}/proto" CACHE PATH
    "Directory that contains netlink/")

option(NETBRIDGE_BUILD_LINKD "Build the Linux TAP host daemon" OFF)
option(NETBRIDGE_BUILD_TESTS "Build the host unit tests" ON)

add_subdirectory(hosts/stm32)

if(NETBRIDGE_BUILD_LINKD)
  if(NOT UNIX)
    message(FATAL_ERROR "netbridge-linkd is a POSIX daemon; build it on Linux")
  endif()
  add_subdirectory(hosts/linux)
endif()

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR AND NETBRIDGE_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
