#!/usr/bin/env python3
"""
Read the ESP32 motor board's status without moving anything.

Listens for a few seconds and prints firmware version, last restart reason,
drive fault, IMU, counters and the drive state (break-away PWM per wheel).
Sends nothing to the board. Stop the rover service first (it holds the port):
    systemctl --user stop rover
    python3 tools/commissioning/esp_status.py [seconds]
"""
import os
import struct
import sys
import time

import serial

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', 'src', 'motor_bridge'))
from motor_bridge import protocol  # noqa: E402

PORT = '/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C4E000865-if00'


def main():
    seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 3.0
    ser = serial.Serial(PORT, 115200, timeout=0.05)
    buf = bytearray()
    status = drive = None
    telemetry = []
    t0 = time.monotonic()
    while time.monotonic() - t0 < seconds:
        buf += ser.read(512)
        while True:
            idx = buf.find(bytes([protocol.SYNC]))
            if idx < 0:
                buf.clear()
                break
            del buf[:idx]
            if len(buf) < protocol.FRAME_LEN:
                break
            frame = bytes(buf[:protocol.FRAME_LEN])
            if not protocol.frame_ok(frame):
                del buf[:1]
                continue
            kind = frame[1]
            if kind == protocol.TELEMETRY:
                ax, ay, az, gx, gy, gz = struct.unpack_from('<6h', frame, 2)
                enc = struct.unpack_from('<ii', frame, 20)
                telemetry.append((ax / 1000.0, ay / 1000.0, az / 1000.0, gz / 10.0, enc))
            elif kind == protocol.STATUS:
                status = protocol.parse_status(frame)
            elif kind == protocol.DRIVE_STATE:
                drive = protocol.parse_drive_state(frame)
            del buf[:protocol.FRAME_LEN]
    ser.close()

    print(f'telemetry: {len(telemetry) / seconds:.0f} frames/s')
    if telemetry:
        ax, ay, az, gz, enc = telemetry[-1]
        print(f'  accel {ax:+.3f} {ay:+.3f} {az:+.3f} g, yaw rate {gz:+.1f} deg/s, '
              f'encoders {enc[0]} {enc[1]}')
    if status is None:
        print('NO STATUS FRAME: firmware older than v6, or the board is not running')
        return 1
    print(f"firmware v{status['firmware']}, protocol {status['protocol']}, "
          f"uptime {status['uptime_s']:.1f} s, last restart: {status['reset_text']}")
    print(f"  imu_ok {status['imu_ok']} (chip 0x{status['imu_chip']:02X}), "
          f"drivers_on {status['drivers_on']}, raw_mode {status['raw_mode']}, "
          f"cmd_timeout {status['cmd_timeout']}")
    print(f"  fault: {status['fault_kind'] or 'none'}"
          + (f" wheel {status['fault_wheel']} target {status['fault_target_tps']} "
             f"measured {status['fault_measured_tps']} pwm {status['fault_pwm']}"
             if status['fault_code'] else '')
          + f", faults since boot {status['fault_count']}")
    print(f"  i2c errors {status['i2c_errors']}, bad commands {status['bad_commands']}, "
          f"max control gap {status['max_ctrl_gap_ms']} ms")
    if drive is not None:
        print(f"drive state (drive frame): start PWM {drive['start_pwm']}, "
              f"load {drive['load_pwm']}, push limit {drive['push_limit']}")
    return 0


if __name__ == '__main__':
    sys.exit(main())
