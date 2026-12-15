cmake_minimum_required(VERSION 3.28.0)

set(BOARD_FLASH_RUNNER stm32cubeprogrammer) #use st-link for flashing
set(BOARD blackpill_f411ce)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE}) #find Zephyr package for toolchain

project(
    stm_zephyr_blink_servo 
    VERSION 0.1.0
    DESCRIPTION "A simple Zephyr project to blink an LED and control a servo motor using pwm."
    LANGUAGES C
    )

target_sources(app PRIVATE src/main.c)
