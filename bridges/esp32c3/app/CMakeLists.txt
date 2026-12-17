cmake_minimum_required(VERSION 3.16)

set(IDF_TARGET "esp32c3")

# The bridge implementation is a reusable IDF component (../netbridge_esp32c3);
# this project only adds the boot entry point and the board configuration.
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../netbridge_esp32c3")

# Prefer monorepo tools/sdkconfig.logging.defaults; else inline keys in sdkconfig.defaults.
set(_LOG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/../../../../tools/sdkconfig.logging.defaults")
if(EXISTS "${_LOG_DEFAULTS}")
    set(SDKCONFIG_DEFAULTS "${_LOG_DEFAULTS}" "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults")
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(netbridge_esp32c3_app)
