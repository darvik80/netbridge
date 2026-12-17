cmake_minimum_required(VERSION 3.16)

# The netlink host is a reusable component; add its directory to the build.
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../hosts/esp32")

# Prefer monorepo tools/sdkconfig.logging.defaults; else inline keys in sdkconfig.defaults.
set(_LOG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/../../../tools/sdkconfig.logging.defaults")
if(EXISTS "${_LOG_DEFAULTS}")
    set(SDKCONFIG_DEFAULTS "${_LOG_DEFAULTS}" "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults")
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(netbridge_esp32_host)
