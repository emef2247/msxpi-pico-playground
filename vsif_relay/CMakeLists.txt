cmake_minimum_required(VERSION 3.13)

include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(vsif_relay C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

add_executable(vsif_relay
    src/main.c
)

pico_generate_pio_header(vsif_relay
    ${CMAKE_CURRENT_LIST_DIR}/src/vsif_relay.pio
)

target_include_directories(vsif_relay PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
)

target_link_libraries(vsif_relay
    pico_stdlib
    pico_multicore
    hardware_timer
    hardware_pio
)

pico_enable_stdio_usb(vsif_relay 1)
pico_enable_stdio_uart(vsif_relay 0)

pico_add_extra_outputs(vsif_relay)
