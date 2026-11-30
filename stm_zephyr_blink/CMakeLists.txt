cmake_minimum_required(VERSION 3.28.0)

set(BOARD blackpill_f411ce)

find_package(Zephyr)
project(stm_zephyr_blink)

target_sources(app PRIVATE src/main.c)
