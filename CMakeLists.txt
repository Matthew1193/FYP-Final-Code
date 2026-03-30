cmake_minimum_required(VERSION 3.13)

include(pico_sdk_import.cmake)

project(rd03d_uart C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

add_executable(rd03d_uart
    sensorDataProcessing.cpp
    tracker.cpp
    target.cpp
    globals.cpp
    main.cpp
)

target_link_libraries(rd03d_uart
    pico_stdlib
    hardware_uart
    hardware_gpio
    m
)

pico_enable_stdio_usb(rd03d_uart 1)
pico_enable_stdio_uart(rd03d_uart 0)

pico_add_extra_outputs(rd03d_uart)
