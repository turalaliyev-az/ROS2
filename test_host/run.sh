#!/bin/bash
# Build and run the host tests of the firmware's drive logic (src/drive_ctrl.c).
set -e
cd "$(dirname "$0")"
mkdir -p build
gcc -std=c11 -O2 -Wall -Wextra -Werror -o build/test_drive test_drive.c ../src/drive_ctrl.c -lm
./build/test_drive
