"""
ESP32 motor board serial protocol (firmware v6, protocol 2): board -> PC frames.

29-byte frames: 0xAA, type, 26 data bytes, XOR of the data bytes.
  0x55  telemetry (IMU and encoder totals), ~100 Hz
  0x56  speed-loop diagnostics, only while a commissioning tool asks for them
  0x57  status, 10 Hz: firmware version, last restart reason, drive fault, counters
The board -> PC side is documented in the firmware's main.c.
"""
import struct

FRAME_LEN = 29
SYNC = 0xAA
TELEMETRY = 0x55
DEBUG = 0x56
STATUS = 0x57
PROTOCOL_VERSION = 2

# Firmware drive faults (drive_ctrl.h fault_code_t).
FAULT_KINDS = {
    1: 'stall',            # commanded, the wheel doesn't turn (no power, blocked, dead encoder)
    2: 'reverse',          # turning against the command (motor or encoder wires swapped)
    3: 'overspeed',        # far faster than commanded, or moving by itself (driver)
    4: 'encoder_gyro',     # the body turns but the encoders don't show it (dead encoder)
    5: 'control_timeout',  # the board's control loop stopped running
}

# esp_reset_reason_t
RESET_REASONS = {
    0: 'unknown', 1: 'power-on', 2: 'external reset pin', 3: 'software restart',
    4: 'crash (panic)', 5: 'interrupt watchdog', 6: 'task watchdog', 7: 'watchdog',
    8: 'deep sleep', 9: 'brown-out (supply voltage dropped)', 10: 'SDIO', 11: 'USB',
    12: 'JTAG', 13: 'eFuse', 14: 'power glitch', 15: 'CPU lockup',
}
UNEXPECTED_RESETS = {4, 5, 6, 7, 9, 14, 15}

FLAG_IMU_OK = 0x01
FLAG_DRIVERS_ON = 0x02
FLAG_RAW_MODE = 0x04
FLAG_CMD_TIMEOUT = 0x08


def xor_checksum(data: bytes) -> int:
    chk = 0
    for b in data:
        chk ^= b
    return chk


def frame_ok(frame: bytes) -> bool:
    return len(frame) == FRAME_LEN and frame[0] == SYNC and xor_checksum(frame[2:28]) == frame[28]


def parse_status(frame: bytes) -> dict:
    """Decode a 0x57 status frame (checksum already verified)."""
    proto, major, minor, code, wheel, flags, reset = frame[2:9]
    uptime_ms, = struct.unpack_from('<I', frame, 9)
    i2c_errors, bad_commands, max_gap_ms = struct.unpack_from('<HHH', frame, 13)
    f_target, f_measured, f_pwm, fault_count = struct.unpack_from('<hhhH', frame, 19)
    return {
        'protocol': proto,
        'firmware': f'{major}.{minor}',
        'fault_code': code,
        'fault_kind': FAULT_KINDS.get(code, f'code {code}') if code else '',
        # drive frame: 1 = drive left, 2 = drive right, 0 = not one wheel
        'fault_wheel': {1: 'left', 2: 'right'}.get(wheel),
        'fault_target_tps': f_target,
        'fault_measured_tps': f_measured,
        'fault_pwm': f_pwm,
        'fault_count': fault_count,
        'imu_ok': bool(flags & FLAG_IMU_OK),
        'drivers_on': bool(flags & FLAG_DRIVERS_ON),
        'raw_mode': bool(flags & FLAG_RAW_MODE),
        'cmd_timeout': bool(flags & FLAG_CMD_TIMEOUT),
        'reset_reason': reset,
        'reset_text': RESET_REASONS.get(reset, f'code {reset}'),
        'uptime_s': uptime_ms / 1000.0,
        'i2c_errors': i2c_errors,
        'bad_commands': bad_commands,
        'max_ctrl_gap_ms': max_gap_ms,
        'imu_chip': frame[27],
    }


def build_status(**kw) -> bytes:
    """Encode a status frame (tests and tools)."""
    data = bytearray(26)
    data[0] = kw.get('protocol', PROTOCOL_VERSION)
    data[1], data[2] = kw.get('major', 6), kw.get('minor', 0)
    data[3] = kw.get('fault_code', 0)
    data[4] = kw.get('fault_wheel', 0)
    data[5] = kw.get('flags', FLAG_IMU_OK | FLAG_DRIVERS_ON)
    data[6] = kw.get('reset_reason', 1)
    struct.pack_into('<I', data, 7, kw.get('uptime_ms', 1000))
    struct.pack_into('<HHH', data, 11, kw.get('i2c_errors', 0), kw.get('bad_commands', 0),
                     kw.get('max_gap_ms', 20))
    struct.pack_into('<hhhH', data, 17, kw.get('fault_target', 0), kw.get('fault_measured', 0),
                     kw.get('fault_pwm', 0), kw.get('fault_count', 0))
    data[25] = kw.get('imu_chip', 0xD1)
    return bytes([SYNC, STATUS]) + bytes(data) + bytes([xor_checksum(data)])
