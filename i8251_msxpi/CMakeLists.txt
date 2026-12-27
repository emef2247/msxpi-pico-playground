cmake_minimum_required(VERSION 3.13)

include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(i8251_msxpi C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

add_executable(i8251_msxpi
    src/main.c
    src/usb_descriptors.c
)

# 彼の i8251.uf2 と同じ copy-to-RAM 形式（応答ループを SRAM で実行する）
pico_set_binary_type(i8251_msxpi copy_to_ram)

pico_generate_pio_header(i8251_msxpi
    ${CMAKE_CURRENT_LIST_DIR}/src/i8251_msxpi.pio
)

target_include_directories(i8251_msxpi PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
    ${CMAKE_CURRENT_LIST_DIR}/src
)

target_link_libraries(i8251_msxpi
    pico_stdlib
    hardware_pio
    hardware_clocks
    hardware_vreg
    tinyusb_device
    tinyusb_board
)

# USB は彼の実装と同じく TinyUSB アプリケーションとして持つ
# （stdio の CDC は使わない）
pico_enable_stdio_usb(i8251_msxpi 0)
pico_enable_stdio_uart(i8251_msxpi 0)

pico_add_extra_outputs(i8251_msxpi)
