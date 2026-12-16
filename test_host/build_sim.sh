#!/bin/bash
# build_sim.sh <link file> <output>: the board's code + the ESP32's code + the model, for this PC.
set -e
cd "$(dirname "$0")"
LINK=$1; OUT=$2; D=build/obj_$(basename "$OUT"); mkdir -p "$D"
B=../board
# regs.h holds absolute addresses and the code was written for a 32-bit "long": checked sizes off, rest as is.
CF="-O1 -g -w -fno-strict-aliasing -fwrapv -fno-pie -fno-common -include prelude.h -I$B/esc_f103 -I$B/esc_f030 -I$B/Inc -I../esp32/src $SIM_CFLAGS"
python3 -I - "$B/Src/BLDC_controller.c" "$D/BLDC_host.c" <<'PY'
import re, sys
s = open(sys.argv[1], encoding='latin-1', newline='').read().replace('\r\n', '\n')
s, n = re.subn(r'#error Code was generated for compiler with different sized ulong/long\.(?:.*\\\n)+.*\n', '\n', s)
assert n == 1, n
open(sys.argv[2], 'w', encoding='latin-1').write(s)
PY
gcc $CF -DMOTOR=0 -c $B/esc_f103/motor.c -o $D/motor0.o
gcc $CF -DMOTOR=1 -c $B/esc_f103/motor.c -o $D/motor1.o
gcc $CF -c "$LINK" -o $D/link.o
gcc $CF -c $D/BLDC_host.c -o $D/bldc.o
gcc $CF -c $B/Src/BLDC_controller_data.c -o $D/bldc_data.o
# the board's variables get sections of their own, so that the test can restart the board
for o in motor0 motor1 link bldc bldc_data; do
  objcopy --set-section-flags .bss=alloc,load,contents,data --rename-section .bss=boardbss \
    --rename-section .data=boarddata --rename-section .dbg0=boarddbg --rename-section .dbg1=boarddbg $D/$o.o
done
gcc $CF -c ../esp32/src/hover_link.c -o $D/hl.o; gcc $CF -c ../esp32/src/hover_drive.c -o $D/hd.o
gcc $CF -no-pie sim.c $D/*.o -o "$OUT" -lm
