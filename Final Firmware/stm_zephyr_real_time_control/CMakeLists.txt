cmake_minimum_required(VERSION 3.28.0)

set(BOARD_FLASH_RUNNER stm32cubeprogrammer) #use st-link for flashing
set(BOARD blackpill_f411ce) 
set(SNIPPET cdc-acm-console) #enable console output over usb (cdc-acm)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE}) #find Zephyr package for toolchain

project(
    stm_zephyr_uart_i2c 
    VERSION 0.1.0
    DESCRIPTION "A simple Zephyr project to showcase uart and i2c communications."
    LANGUAGES C
    )

target_sources(app PRIVATE src/main.c)
target_include_directories(app PRIVATE include)
