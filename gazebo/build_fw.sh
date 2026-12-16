#!/bin/bash
# Compile the two firmwares (through ../test_host/build_sim.sh, the same objects the PC tests use) and
# fw_process.cpp into build/fw_process.
set -e
cd "$(dirname "$0")"
mkdir -p build
T=../test_host
"$T/build_sim.sh" ../board/esc_f103/link_f103.c build/sim
B=../board
g++ -std=c++17 -O1 -g -Wall -Wno-volatile -Wno-int-to-pointer-cast -fno-pie -no-pie -fno-strict-aliasing -fwrapv \
  -I$B/esc_f103 -I$B/esc_f030 -I$B/Inc -I../esp32/src src/fw_process.cpp $T/build/obj_sim/*.o -o build/fw_process -lm -lutil
echo "built $(pwd)/build/fw_process"
