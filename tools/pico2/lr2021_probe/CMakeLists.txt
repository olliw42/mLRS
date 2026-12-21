cmake_minimum_required(VERSION 3.13)

set(PICO_BOARD pico2 CACHE STRING "Board type")
include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(lr2021_probe C CXX ASM)
set(CMAKE_C_STANDARD 11)
pico_sdk_init()

add_executable(lr2021_probe main.c)
target_link_libraries(lr2021_probe pico_stdlib hardware_spi)
pico_enable_stdio_usb(lr2021_probe 1)
pico_enable_stdio_uart(lr2021_probe 0)
pico_add_extra_outputs(lr2021_probe)
