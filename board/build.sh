#!/bin/bash
# Build the two-motor hoverboard board's firmware on Linux -> build/esc_f103.bin
# (motor.c twice: left = MOTOR 0, right = MOTOR 1). Flashing is a separate, deliberate step: see ../README.md.
set -e
cd "$(dirname "$0")"
mkdir -p build
B=build
CC=arm-none-eabi-gcc
F="-mcpu=cortex-m3 -mthumb -Os -g -Wall -Wextra -Wno-unused-parameter -ffunction-sections -fdata-sections -Iesc_f103 -Iesc_f030 -IInc"
$CC $F -DMOTOR=0 -c esc_f103/motor.c -o $B/motor0.o
$CC $F -DMOTOR=1 -c esc_f103/motor.c -o $B/motor1.o
$CC $F esc_f103/main.c esc_f103/startup.c esc_f103/link_f103.c $B/motor0.o $B/motor1.o \
  Src/BLDC_controller.c Src/BLDC_controller_data.c \
  -nostartfiles --specs=nano.specs --specs=nosys.specs -T esc_f103/STM32F103RC_FLASH.ld -Wl,--gc-sections \
  -Wl,-Map=$B/esc_f103.map -o $B/esc_f103.elf -lm
arm-none-eabi-objcopy -O binary $B/esc_f103.elf $B/esc_f103.bin
arm-none-eabi-size $B/esc_f103.elf
