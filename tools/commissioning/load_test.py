#!/usr/bin/env python3
"""
Stop-and-go drive test with load on the robot, through the firmware's own speed loop.

The robot drives forward RUNS times for SECONDS each at SPEED m/s, stopping for
PAUSE s in between: every start is a break-away under load. No lidar or
people protection: the rover service must be stopped and ~1 m in front of
the robot must be clear.

Safety stops: any firmware drive fault, a wheel faster than MAX_WHEEL, a wheel
not moving for STALL_S while commanded (the firmware should fault first), the
body turning more than MAX_YAW, or more distance than the runs need.
Prints each run in the ROBOT's frame (robot left = drive right channel) and
appends the whole record to logs/load_test.jsonl.

    systemctl --user stop rover
    python3 tools/commissioning/load_test.py [speed=0.1] [seconds=3] [runs=3] [pause=1.5]
"""
import json
import math
import os
import pathlib
import struct
import subprocess
import sys
import threading
import time

import serial

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', 'src', 'motor_bridge'))
from motor_bridge import protocol  # noqa: E402

PORT = '/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C4E000865-if00'
# The robot's front is where the camera looks (robot profile): with the camera
# on the drive's back, a robot-frame speed is the drive's turned round.
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', 'src', 'rover_bringup'))
from rover_bringup import profile as robot_profile  # noqa: E402
PROFILE = robot_profile.load()
REVERSED = robot_profile.motors_reversed(PROFILE)
DRIVE = PROFILE['drive']
SIGN = -1.0 if REVERSED else 1.0
# metres per tick, drive channels: 0 = drive left, 1 = drive right
MPT = (math.pi * DRIVE['wheel_diameter'] / DRIVE['ticks_per_rev_left'],
       math.pi * DRIVE['wheel_diameter'] / DRIVE['ticks_per_rev_right'])
# robot wheel -> drive channel
CH = {'left': 1, 'right': 0} if REVERSED else {'left': 0, 'right': 1}

args = [float(a) for a in sys.argv[1:]]
SPEED, SECONDS, RUNS, PAUSE = (args + [0.1, 3.0, 3, 1.5][len(args):])[:4]
RUNS = int(RUNS)
if not 0.0 < SPEED <= 0.2:
    sys.exit('speed must be in (0, 0.2] m/s for this test')
ACCEL, DECEL = 0.5, 1.0
MAX_WHEEL = max(0.3, 2.5 * SPEED)
STALL_S = 4.0
MAX_YAW = 15.0
MAX_DIST = min(1.5, RUNS * SECONDS * SPEED + 0.3)

lock = threading.Lock()
tele, dbg, status, drive_state = [], [], [], []
running = True


def reader(ser):
    buf = bytearray()
    while running:
        try:
            buf.extend(ser.read(max(1, ser.in_waiting)))
        except (serial.SerialException, OSError, TypeError):
            return
        while True:
            i = buf.find(bytes([protocol.SYNC]))
            if i < 0:
                buf.clear()
                break
            del buf[:i]
            if len(buf) < protocol.FRAME_LEN:
                break
            f = bytes(buf[:protocol.FRAME_LEN])
            if not protocol.frame_ok(f):
                del buf[:1]
                continue
            now = time.monotonic()
            with lock:
                if f[1] == protocol.TELEMETRY:
                    yaw = struct.unpack_from('<h', f, 18)[0] / 100.0
                    tele.append((now, yaw) + struct.unpack_from('<ii', f, 20))
                elif f[1] == protocol.DEBUG:
                    dbg.append((now,) + struct.unpack_from('<12h', f, 2) + (f[26],))
                elif f[1] == protocol.STATUS:
                    status.append((now, protocol.parse_status(f)))
                elif f[1] == protocol.DRIVE_STATE:
                    drive_state.append((now, protocol.parse_drive_state(f)))
            del buf[:protocol.FRAME_LEN]


def send(kind, a, b):
    p = struct.pack('<hh', int(round(a)), int(round(b)))
    ser.write(bytes([0xCC, kind]) + p + bytes([protocol.xor_checksum(p)]))


def slew(cur, tgt, dt):
    up = cur * tgt >= 0 and abs(tgt) > abs(cur)
    step = (ACCEL if up else DECEL) * dt
    return cur + max(-step, min(step, tgt - cur))


def dyaw(a, b):
    return (b - a + 180.0) % 360.0 - 180.0


if subprocess.run(['systemctl', '--user', 'is-active', '--quiet', 'rover']).returncode == 0:
    sys.exit('the rover service is running: systemctl --user stop rover')

ser = serial.Serial(PORT, 115200, timeout=0.05)
threading.Thread(target=reader, args=(ser,), daemon=True).start()
reason = 'done'
runs = []
try:
    end = time.monotonic() + 1.0
    while time.monotonic() < end:
        send(0x34, 0, 0)
        time.sleep(0.02)
    with lock:
        if not tele or not status:
            sys.exit('no telemetry/status from the board')
        st0 = status[-1][1]
        _, yaw0, e0l, e0r = tele[-1]
    if st0['fault_code']:
        sys.exit(f"board already in fault: {st0['fault_kind']}")
    print(f"firmware v{st0['firmware']}, imu_ok {st0['imu_ok']}; "
          f'{RUNS} x {SECONDS:.1f} s at {SPEED} m/s, pause {PAUSE} s, '
          f'stop beyond {MAX_DIST:.2f} m')
    send(0x36, 0, 0)
    last_req = time.monotonic()
    t0 = time.monotonic()
    plan = []   # (start, end) of each commanded run
    for k in range(RUNS):
        s = t0 + k * (SECONDS + PAUSE)
        plan.append((s, s + SECONDS))
    finish = plan[-1][1] + 1.5
    last_move = [(t0, e0l), (t0, e0r)]
    v, stopped_at = 0.0, None
    while True:
        now = time.monotonic()
        if now - last_req > 5:
            send(0x36, 0, 0)
            last_req = now
        with lock:
            _, yaw, el, er = tele[-1]
            recent = [x for x in tele if x[0] > now - 0.3]
            st = status[-1][1]
        enc = (el, er)
        dist = ((el - e0l) * MPT[0] + (er - e0r) * MPT[1]) / 2 * SIGN
        want = SPEED if stopped_at is None and any(a <= now < b for a, b in plan) else 0.0
        if stopped_at is None:
            if st['fault_code']:
                reason = f"firmware fault: {st['fault_kind']} (drive wheel {st['fault_wheel']}, " \
                         f"target {st['fault_target_tps']} measured {st['fault_measured_tps']} " \
                         f"pwm {st['fault_pwm']})"
            for ch in (0, 1):
                if enc[ch] != last_move[ch][1] or v == 0.0:
                    last_move[ch] = (now, enc[ch])
                elif now - last_move[ch][0] > STALL_S:
                    side = 'left' if CH['left'] == ch else 'right'
                    reason = f'stall: robot {side} wheel did not move for {STALL_S} s'
            if len(recent) > 3:
                span = max(recent[-1][0] - recent[0][0], 1e-3)
                for ch in (0, 1):
                    w = abs(recent[-1][2 + ch] - recent[0][2 + ch]) * MPT[ch] / span
                    if w > MAX_WHEEL:
                        side = 'left' if CH['left'] == ch else 'right'
                        reason = f'overspeed: robot {side} wheel {w:.2f} m/s'
            if abs(dyaw(yaw0, yaw)) > MAX_YAW:
                reason = f'body turned {dyaw(yaw0, yaw):+.0f} deg'
            if abs(dist) > MAX_DIST:
                reason = f'distance {dist:.2f} m'
            if reason != 'done':
                stopped_at = now
                want = 0.0
        v = slew(v, want, 0.02)
        dv = SIGN * v
        send(0x34, dv / MPT[0], dv / MPT[1])
        if (stopped_at is not None and now - stopped_at > 1.5) or now > finish:
            break
        time.sleep(0.02)
finally:
    for _ in range(10):
        send(0x34, 0, 0)
        time.sleep(0.02)
    time.sleep(0.6)   # one more status / drive state frame
    running = False
    time.sleep(0.1)
    ser.close()

with lock:
    tele_all, dbg_all = list(tele), list(dbg)
    st_end = status[-1][1]
    ds_end = drive_state[-1][1] if drive_state else None
_, yaw1, e1l, e1r = tele_all[-1]

print(f'\nresult: {reason}')
for k, (a, b) in enumerate(plan):
    if stopped_at is not None and a > stopped_at:
        break
    seg = [x for x in tele_all if a <= x[0] <= b + 1.0]
    if not seg:
        continue
    run = {'run': k + 1}
    for side in ('left', 'right'):
        ch = CH[side]
        start = seg[0][2 + ch]
        moved = next((x[0] - a for x in seg if abs(x[2 + ch] - start) >= 3), None)
        rows = [d for d in dbg_all if a <= d[0] <= b]
        run[side] = {
            'start_s': None if moved is None else round(moved, 2),
            'cm': round((seg[-1][2 + ch] - start) * MPT[ch] * SIGN * 100, 1),
            'max_pwm': max((abs(d[5 + ch]) for d in rows), default=0),
            'max_push': max((abs(d[7 + ch]) for d in rows), default=0),
        }
    runs.append(run)
    print(f'run {k + 1}: ' + ', '.join(
        f"{s} wheel moved after {run[s]['start_s']} s, {run[s]['cm']} cm, "
        f"max PWM {run[s]['max_pwm']} (push {run[s]['max_push']})" for s in ('left', 'right')))

total_l = (e1r - e0r if CH['left'] == 1 else e1l - e0l) * MPT[CH['left']] * SIGN
total_r = (e1l - e0l if CH['right'] == 0 else e1r - e0r) * MPT[CH['right']] * SIGN
print(f'total: left {total_l * 100:.0f} cm, right {total_r * 100:.0f} cm, '
      f'body turned {dyaw(yaw0, yaw1):+.1f} deg')
print(f"board: fault {st_end['fault_kind'] or 'none'}, faults since boot {st_end['fault_count']}, "
      f"bad commands {st_end['bad_commands']}, i2c errors {st_end['i2c_errors']}, "
      f"max control gap {st_end['max_ctrl_gap_ms']} ms")
robot_ds = None
if ds_end is not None:
    robot_ds = protocol.to_robot_frame(ds_end, REVERSED)
    print(f"learned start PWM (robot frame): {robot_ds['start_pwm']}, "
          f"rolling load {robot_ds['load_pwm']}, push limit {robot_ds['push_limit']}")

log = pathlib.Path(__file__).resolve().parent / 'logs'
log.mkdir(exist_ok=True)
with open(log / 'load_test.jsonl', 'a') as f:
    f.write(json.dumps({
        'time': time.strftime('%F %T'), 'firmware': st0['firmware'], 'speed': SPEED,
        'seconds': SECONDS, 'runs_planned': RUNS, 'pause': PAUSE, 'reason': reason,
        'runs': runs, 'left_cm': total_l * 100, 'right_cm': total_r * 100,
        'yaw': dyaw(yaw0, yaw1), 'status_end': st_end, 'drive_state_end': robot_ds,
        'debug': [(round(d[0] - t0, 3),) + d[1:] for d in dbg_all if d[0] >= t0]}) + '\n')
sys.exit(0 if reason == 'done' else 1)
