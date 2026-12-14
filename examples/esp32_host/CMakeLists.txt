cmake_minimum_required(VERSION 3.16)

# The netlink host is a reusable component; add its directory to the build.
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../hosts/esp32")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(netbridge_esp32_host)
