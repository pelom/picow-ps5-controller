cmake_minimum_required(VERSION 3.13)

# Inclui as definições padrão do Pico SDK
include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(PicoW_PS5_Controller C CXX ASM)
pico_sdk_init()

add_executable(PicoW_PS5_Controller
    src/main.cpp
)

# Vincula as bibliotecas do BTstack e hardware Wi-Fi/Bluetooth do Pico W
target_link_libraries(PicoW_PS5_Controller 
    pico_stdlib
    pico_cyw43_arch_none
    pico_btstack_classic
    pico_btstack_cyw43
)

pico_add_extra_outputs(PicoW_PS5_Controller)