#!/bin/bash
# All tests on the PC, nothing connected: the ESP32's drive logic alone (also with the address and
# undefined-behaviour sanitizers), then both firmwares together against the robot model.
set -e
cd "$(dirname "$0")"
mkdir -p build
S="test_hover.c ../esp32/src/hover_link.c ../esp32/src/hover_drive.c"
W="-std=c11 -Wall -Wextra -Werror -I../esp32/src"
gcc $W -O2 -o build/test_hover $S -lm && ./build/test_hover
gcc $W -O1 -g -fsanitize=address,undefined,float-cast-overflow -fno-sanitize-recover=all -o build/test_hover_san $S -lm && ./build/test_hover_san
./build_sim.sh ../board/esc_f103/link_f103.c build/sim
./build_sim.sh link_f103_original.c build/sim_old
fail=0
while read -r line; do
  [ -z "$line" ] && continue
  ./build/sim $line < /dev/null || { echo "   ^^^ scenario '$line'"; fail=1; }
done <<'LIST'
start
speed 0.05
speed 0.1
speed 0.5
speed 1.389
speed -0.5
trip
stop
cut
cut_tx
cut_rx
hall 1.389
hall 0.3
blocked 0.2
blocked 0.8
board_restart 30
board_restart 400
board_restart 1000
esp_restart 60
esp_restart 300
esp_restart 1000
hot
battery
gyro
uneven 0.1
uneven 0.4
noise 0.002
noise 0.01
slope 0
slope 5
slope 10
push 60
push 150
raw
LIST
./build/sim_old old_board < /dev/null || fail=1
SIM_CFLAGS="-DHOVER_OLD_BOARD_MM_S=100" ./build_sim.sh link_f103_original.c build/sim_slow
for v in 0.05 0.1 -0.1 0.5; do ./build/sim_slow old_slow $v < /dev/null || fail=1; done
for m in 15 60; do for s in trip cut "board_restart 100" "hall 1.0" "slope 5"; do
  MASS=$m ./build/sim $s < /dev/null > build/mass.log || { echo "   ^^^ $m kg, '$s'"; cat build/mass.log; fail=1; }
done; done
# the robot as measured on 2026-12-16: much more resistance between battery and motor than first assumed
export RES=1.5 FS=0.36 FR=0.2
for s in "smooth 0.05" "smooth 0.1" "smooth 0.3" stop trip cut "hall 0.3" "blocked 0.2" "slope 5" "uneven 0.1" raw; do
  ./build/sim $s < /dev/null || { echo "   ^^^ real friction, '$s'"; fail=1; }
done
MASS=15 ./build/sim smooth 0.1 < /dev/null || fail=1
unset RES FS FR
[ $fail = 0 ] && echo "ALL PASSED" || { echo "SOME FAILED"; exit 1; }
