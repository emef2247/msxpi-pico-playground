cmake_minimum_required(VERSION 3.13)

include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(vsif_relay_diag C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

add_executable(vsif_relay_diag
    src/main.c
)

pico_generate_pio_header(vsif_relay_diag
    ${CMAKE_CURRENT_LIST_DIR}/src/vsif_relay.pio
)

pico_generate_pio_header(vsif_relay_diag
    ${CMAKE_CURRENT_LIST_DIR}/src/observer.pio
)

target_include_directories(vsif_relay_diag PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
)

target_link_libraries(vsif_relay_diag
    pico_stdlib
    pico_multicore
    hardware_timer
    hardware_pio
)

pico_enable_stdio_usb(vsif_relay_diag 1)
pico_enable_stdio_uart(vsif_relay_diag 0)

pico_add_extra_outputs(vsif_relay_diag)
