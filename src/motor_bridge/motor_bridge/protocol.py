"""
ESP32 motor board serial protocol (firmware v6, protocol 2): board -> PC frames.

29-byte frames: 0xAA, type, 26 data bytes, XOR of the data bytes.
  0x55  telemetry (IMU and encoder totals), ~100 Hz
  0x56  speed-loop diagnostics, only while a commissioning tool asks for them
  0x57  status, 10 Hz: firmware version, last restart reason, drive fault, counters
  0x58  drive state, 2 Hz (firmware 6.1): PWM each wheel last needed to start, load
  0x59  hoverboard board, 2 Hz (firmware 7: it drives hub motors): battery, temperature, errors
The board -> PC side is documented in the firmware's main.c.
"""
import struct

FRAME_LEN = 29
SYNC = 0xAA
TELEMETRY = 0x55
DEBUG = 0x56
STATUS = 0x57
DRIVE_STATE = 0x58
BOARD = 0x59
PROTOCOL_VERSION = 2

# Firmware drive faults (drive_ctrl.h, from firmware 7 hover_drive.h: fault_code_t).
FAULT_KINDS = {
    1: 'stall',            # commanded, the wheel doesn't turn (no power, blocked, dead encoder)
    2: 'reverse',          # turning against the command (motor or encoder wires swapped)
    3: 'overspeed',        # far faster than commanded, or moving by itself (driver)
    4: 'encoder_gyro',     # the body turns but the encoders don't show it (dead encoder)
    5: 'control_timeout',  # the board's control loop stopped running
    6: 'encoder_accel',    # both wheels show no motion, the accelerometer says the robot moves
    # Firmware 7, hub motors on a hoverboard main board:
    7: 'board_silent',     # that board does not answer the ESP32 (its power, the RX/TX wires)
    8: 'wheel_sensor',     # a motor's hall sensors are dead (its sensor cable)
    9: 'board_hot',
    10: 'battery_low',
    11: 'board_old',       # that board's firmware has no brake of its own for a lost link
    12: 'turn_mismatch',   # the body turns otherwise than the wheels say (slipping, hall sensors)
}

# The hoverboard board's error bits for one wheel.
BOARD_ERRORS = {1: 'hall sensors not connected', 2: 'hall sensors stuck', 4: 'wheel blocked'}


def board_error_text(bits):
    """Spell out a wheel's error bits ('' = none)."""
    known = [text for bit, text in BOARD_ERRORS.items() if bits & bit]
    if bits & ~sum(BOARD_ERRORS):
        known.append(f'code {bits}')
    return ', '.join(known)


# The board's uptime is a 32-bit millisecond count: it wraps after 49.7 days.
UPTIME_WRAP_S = 2 ** 32 / 1000.0


def board_restarted(prev_uptime_s, uptime_s):
    """Tell a restart of the board (uptime went back) from the 49.7-day wrap."""
    if uptime_s >= prev_uptime_s:
        return False
    # Just past the wrap: the previous value was within a minute of it.
    return not (prev_uptime_s > UPTIME_WRAP_S - 60.0 and uptime_s < 60.0)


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


def parse_drive_state(frame: bytes) -> dict:
    """Decode a 0x58 drive state frame (drive frame: 'left' = the drive's left wheel)."""
    lf, lb, rf, rb, load_l, load_r, out_l, out_r, limit = struct.unpack_from('<9h', frame, 2)
    bits = frame[20]
    return {
        'start_pwm': {'left': {'forward': lf, 'backward': lb},
                      'right': {'forward': rf, 'backward': rb}},
        'load_pwm': {'left': load_l, 'right': load_r},
        'out_pwm': {'left': out_l, 'right': out_r},
        'push_limit': limit,
        'stuck': {'left': bool(bits & 1), 'right': bool(bits & 2)},
        'at_limit': {'left': bool(bits & 4), 'right': bool(bits & 8)},
    }


def parse_board(frame: bytes) -> dict:
    """Decode a 0x59 hoverboard board frame (drive frame: 'left' = the drive's left wheel)."""
    version, flags, battery, temp, err_l, err_r, uptime, lost_there, lost_here, restarts = \
        struct.unpack_from('<BBHhBBHHHH', frame, 2)
    bits = frame[22]
    return {
        'version': version,
        'answers': bool(bits & 1),
        'ready': bool(bits & 2),
        'switched_off': bool(bits & 4),
        'battery_v': battery / 100.0,
        'temp_c': temp / 10.0,
        'error': {'left': board_error_text(err_l), 'right': board_error_text(err_r)},
        'uptime_s': uptime,
        'bad_frames': {'board': lost_there, 'esp32': lost_here},
        'restarts': restarts,
        'flags': flags,
    }


def build_board(version=2, flags=0x83, battery=2500, temp=300, errors=(0, 0), uptime=10,
                bad=(0, 0), restarts=0, speeds=(0, 0), bits=3) -> bytes:
    """Encode a hoverboard board frame (tests and tools)."""
    data = bytearray(26)
    struct.pack_into('<BBHhBBHHHHhhB', data, 0, version, flags, battery, temp, *errors, uptime,
                     *bad, restarts, *speeds, bits)
    return bytes([SYNC, BOARD]) + bytes(data) + bytes([xor_checksum(data)])


def to_robot_frame(state: dict, reversed_drive: bool) -> dict:
    """
    Name wheels and directions as the robot sees them.

    A drive mounted turned round has its left wheel on the robot's right and
    its forward is the robot's backward.
    """
    if not reversed_drive:
        return state
    side = {'left': 'right', 'right': 'left'}
    way = {'forward': 'backward', 'backward': 'forward'}
    out = {}
    for key, value in state.items():
        if isinstance(value, dict) and set(value) == {'left', 'right'}:
            out[key] = {}
            for wheel, v in value.items():
                if isinstance(v, dict):
                    out[key][side[wheel]] = {way[d]: x for d, x in v.items()}
                else:
                    out[key][side[wheel]] = v
        else:
            out[key] = value
    return out


def fault_to_robot_frame(fault: dict, reversed_drive: bool) -> dict:
    """
    Turn a drive fault (wheel, target and measured m/s, drive frame) into the robot's frame.

    A drive mounted turned round has its left wheel on the robot's right, and
    its forward is the robot's backward: the speeds change sign.
    """
    out = dict(fault)
    if not reversed_drive:
        return out
    if out.get('wheel') in ('left', 'right'):
        out['wheel'] = 'right' if out['wheel'] == 'left' else 'left'
    for key in ('target', 'measured'):
        if isinstance(out.get(key), (int, float)):
            out[key] = -out[key]
    return out


def build_drive_state(start=(0, 0, 0, 0), load=(0, 0), out=(0, 0), limit=850, bits=0) -> bytes:
    """Encode a drive state frame (tests and tools)."""
    data = bytearray(26)
    struct.pack_into('<9h', data, 0, *start, *load, *out, limit)
    data[18] = bits
    return bytes([SYNC, DRIVE_STATE]) + bytes(data) + bytes([xor_checksum(data)])
