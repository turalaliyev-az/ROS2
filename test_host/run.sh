#!/bin/bash
# Build and run the host tests of the firmware's drive logic (src/drive_ctrl.c):
# once optimised, once with AddressSanitizer + UndefinedBehaviorSanitizer
# (out-of-bounds, overflow, bad float casts in the firmware's own C code).
set -e
cd "$(dirname "$0")"
mkdir -p build
gcc -std=c11 -O2 -Wall -Wextra -Werror -o build/test_drive test_drive.c ../src/drive_ctrl.c -lm
./build/test_drive
gcc -std=c11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined,float-cast-overflow \
    -fno-sanitize-recover=all -o build/test_drive_san test_drive.c ../src/drive_ctrl.c -lm
# (the tests allocate their scenario names and keep them: no leak check)
ASAN_OPTIONS=detect_leaks=0 ./build/test_drive_san > build/sanitizer.log 2>&1 \
    || { echo "SANITIZER RUN FAILED:"; grep -E "runtime error|ERROR" build/sanitizer.log | head; exit 1; }
echo "sanitizer run: clean"
