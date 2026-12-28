cmake_minimum_required(VERSION 3.13)

include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(i8251_msxpi_diag3 C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

add_executable(i8251_msxpi_diag3
    src/main.c
    src/usb_descriptors.c
    src/diag.c
)

# v2 と同じ copy-to-RAM 形式（応答側の条件を v2 と揃える）
pico_set_binary_type(i8251_msxpi_diag3 copy_to_ram)

# 応答側の PIO（v2 とバイト同一のファイル）と、
# 観測専用の PIO（PIO1、入力のみ）の両方を生成する
pico_generate_pio_header(i8251_msxpi_diag3
    ${CMAKE_CURRENT_LIST_DIR}/src/i8251_msxpi.pio
)
pico_generate_pio_header(i8251_msxpi_diag3
    ${CMAKE_CURRENT_LIST_DIR}/src/diag_obs.pio
)

target_include_directories(i8251_msxpi_diag3 PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
    ${CMAKE_CURRENT_LIST_DIR}/src
)

target_link_libraries(i8251_msxpi_diag3
    pico_stdlib
    hardware_pio
    hardware_clocks
    hardware_vreg
    tinyusb_device
    tinyusb_board
)

# USB は v2 と同じく TinyUSB アプリケーションとして持つ
# （stdio の CDC は使わない）
pico_enable_stdio_usb(i8251_msxpi_diag3 0)
pico_enable_stdio_uart(i8251_msxpi_diag3 0)

pico_add_extra_outputs(i8251_msxpi_diag3)
