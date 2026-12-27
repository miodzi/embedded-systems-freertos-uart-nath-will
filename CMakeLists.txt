cmake_minimum_required(VERSION 3.16)

option(RTT_MEASUREMENT "Measure RTT" OFF)
if (RTT_MEASUREMENT)
    add_compile_definitions(RTT_MEASUREMENT)
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(tp02_freertos_uart)
