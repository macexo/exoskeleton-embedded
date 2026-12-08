#!/usr/bin/env bash
# Compile an STM32F446 project without CubeIDE. Nothing is flashed.
#
# Usage: compile-firmware.sh <project folder> [extra compiler flags]
set -euo pipefail

cd "$1"
shift

# Same folders and settings as the CubeIDE project; if those change, change these too.
includes=()
while IFS= read -r dir; do
    includes+=("-I$dir")
done < <(find Core/Inc Drivers -type d \( -name Inc -o -name Include -o -name Legacy \) | sort)

sources=()
while IFS= read -r file; do
    sources+=("$file")
done < <(find Core Drivers -type f \( -name '*.c' -o -name 'startup_*.s' \) | sort)

out="$(mktemp -d)"
trap 'rm -rf "$out"' EXIT

arm-none-eabi-gcc \
    -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard \
    -std=gnu11 -Os -ffunction-sections -fdata-sections \
    -Wall -Werror=implicit-function-declaration \
    -DUSE_HAL_DRIVER -DSTM32F446xx "${includes[@]}" "$@" "${sources[@]}" \
    -T STM32F446RETX_FLASH.ld --specs=nano.specs --specs=nosys.specs \
    -Wl,--gc-sections -lm -o "$out/firmware.elf"

arm-none-eabi-size "$out/firmware.elf"
