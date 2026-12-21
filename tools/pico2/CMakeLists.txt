# mLRS on Raspberry Pi Pico 2 (RP2350) + Core2021-HF (LR2021)
#
#   export PICO_SDK_PATH=~/pico/pico-sdk
#   cmake -S tools/pico2 -B build-pico2 -DPICO_BOARD=pico2
#   make -C build-pico2 -j8
#
# produces mlrs-tx-pico2-core2021.{elf,uf2} and mlrs-rx-pico2-core2021.{elf,uf2}

cmake_minimum_required(VERSION 3.13)

set(PICO_BOARD pico2 CACHE STRING "Board type")
include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(mlrs_pico2 C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
pico_sdk_init()

set(MLRS ${CMAKE_CURRENT_LIST_DIR}/../../mLRS)

set(MLRS_COMMON
    ${MLRS}/Common/channel_order.cpp
    ${MLRS}/Common/common_stats.cpp
    ${MLRS}/Common/common_types.cpp
    ${MLRS}/Common/setup_types.cpp
    ${MLRS}/Common/diversity.cpp
    ${MLRS}/Common/fhss.cpp
    ${MLRS}/Common/link_types.cpp
    ${MLRS}/Common/lq_counter.cpp
    ${MLRS}/Common/libs/filters.cpp
    ${MLRS}/Common/libs/utils.cpp
    ${MLRS}/Common/crypto.cpp
    ${MLRS}/Common/thirdparty/monocypher/src/monocypher.c
    ${MLRS}/modules/stm32ll-lib/src/stdstm32.c
    ${MLRS}/modules/sx12xx-lib/src/lr20xx.cpp
    ${MLRS}/Common/hal/rp2350/usb/rp-usb.c
)

set(MLRS_TX_SRC
    ${MLRS}/CommonTx/mlrs-tx.cpp
    ${MLRS}/CommonTx/tasks.cpp
    ${MLRS}/CommonTx/config_id.cpp
    ${MLRS}/CommonTx/in.cpp
    ${MLRS}/Common/while.cpp
    ${MLRS}/Common/thirdparty/thirdparty.cpp
    ${MLRS_COMMON}
)

set(MLRS_RX_SRC
    ${MLRS}/CommonRx/mlrs-rx.cpp
    ${MLRS}/CommonRx/out.cpp
    ${MLRS_COMMON}
)

function(mlrs_target name device)
    add_executable(${name} ${ARGN})
    # MLRS_EXTRA_DEFS: extra defines for test builds, e.g.
    #   -DMLRS_EXTRA_DEFS="RX_BIND_MODE_AFTER_POWERUP;RX_BIND_MODE_AFTER_POWERUP_TIME_SEC=10"
    target_compile_definitions(${name} PRIVATE MLRS_RP2350 ${device} ${MLRS_EXTRA_DEFS})
    target_include_directories(${name} PRIVATE
        ${MLRS}/Common/thirdparty/monocypher/src
        ${MLRS}/Common/hal/rp2350/usb  # tusb_config.h
    )
    target_compile_options(${name} PRIVATE
        -O2
        -Wno-unused-parameter -Wno-unused-variable -Wno-unused-function
        $<$<COMPILE_LANGUAGE:CXX>:-fpermissive -Wno-volatile -Wno-register>
    )
    target_link_libraries(${name}
        pico_stdlib pico_unique_id pico_rand pico_flash pico_multicore pico_bootrom
        hardware_spi hardware_gpio hardware_timer hardware_flash hardware_sync
        tinyusb_device tinyusb_board
    )
    # USB is our own two-port CDC device, not the sdk stdio
    pico_enable_stdio_usb(${name} 0)
    pico_enable_stdio_uart(${name} 0)
    pico_add_extra_outputs(${name})
endfunction()

mlrs_target(mlrs-tx-pico2-core2021 TX_PICO2_CORE2021 ${MLRS_TX_SRC})
mlrs_target(mlrs-rx-pico2-core2021 RX_PICO2_CORE2021 ${MLRS_RX_SRC})
