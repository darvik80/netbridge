#------------------------------------------------------------------------------
# Host unit tests for the wire codec and the hardware-free SDK headers.
#
# These run on the build machine's own compiler; they never touch the
# cross toolchain and need no board. The protocol sources are compiled
# verbatim; only the headers that the STM32 firmware owns (RTOS, lwIP,
# drivers) are avoided by testing the self-contained pieces.
#
#   cmake -S . -B build && cmake --build build && ctest --test-dir build
#------------------------------------------------------------------------------
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(doctest INTERFACE)
target_include_directories(doctest INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/third_party/doctest)

add_executable(netbridge_tests
  test_main.cpp
  net_link_codec_test.cpp
  net_link_reliable_test.cpp
  kmod_wire_test.cpp
  tx_ready_gate_test.cpp
  net_if_select_test.cpp
  dns_resolve_policy_test.cpp
  ${NETBRIDGE_PROTO_DIR}/netlink/net_link_codec.cpp
)

target_include_directories(netbridge_tests PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}          # doctest entry point
  ${CMAKE_CURRENT_SOURCE_DIR}/../hosts/stm32  # net/...
  ${NETBRIDGE_PROTO_DIR}               # netlink/...
)

target_link_libraries(netbridge_tests PRIVATE doctest)
if(UNIX)
  target_link_libraries(netbridge_tests PRIVATE m)
  find_package(Threads REQUIRED)
  target_sources(netbridge_tests PRIVATE
    linux_link_test.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../hosts/linux/net/link_engine.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../hosts/linux/net/log.cpp
  )
  target_include_directories(netbridge_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../hosts/linux)
  target_link_libraries(netbridge_tests PRIVATE Threads::Threads)
endif()

target_compile_options(netbridge_tests PRIVATE -Wall -Wextra -Wshadow -O1)

add_test(NAME netbridge_tests COMMAND netbridge_tests)
