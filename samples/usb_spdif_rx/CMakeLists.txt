cmake_minimum_required(VERSION 3.13)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)
include($ENV{PICO_EXTRAS_PATH}/external/pico_extras_import.cmake)
pico_sdk_init()

project("usb_spdif_rx" C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

add_subdirectory(../.. pico_spdif_rx)
add_subdirectory(../lib/pico_audio_i2s_32b/src/pico_audio_32b pico_audio_32b)

add_executable(${PROJECT_NAME} main.cpp usb_descriptors.c)
target_include_directories(${PROJECT_NAME} PRIVATE
    ${PICO_TINYUSB_PATH}/src
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_link_libraries(${PROJECT_NAME}
    pico_stdlib
    pico_multicore
    pico_spdif_rx
    pico_audio_32b
    tinyusb_device
    tinyusb_board
)

pico_enable_stdio_usb(${PROJECT_NAME} 1)
pico_add_extra_outputs(${PROJECT_NAME}) # create map/bin/hex/uf2 files
