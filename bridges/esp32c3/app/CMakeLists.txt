cmake_minimum_required(VERSION 3.16)

set(IDF_TARGET "esp32c3")

# The bridge implementation is a reusable IDF component (../netbridge_esp32c3);
# this project only adds the boot entry point and the board configuration.
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../netbridge_esp32c3")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(netbridge_esp32c3_app)
