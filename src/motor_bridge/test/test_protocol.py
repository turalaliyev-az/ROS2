from motor_bridge import protocol
from motor_bridge.stall_monitor import StallMonitor


def test_status_frame_round_trip():
    frame = protocol.build_status(
        major=6, minor=0, fault_code=2, fault_wheel=2, reset_reason=9, uptime_ms=123456,
        i2c_errors=7, bad_commands=3, max_gap_ms=21, fault_target=-101, fault_measured=55,
        fault_pwm=650, fault_count=4, flags=protocol.FLAG_DRIVERS_ON)
    assert protocol.frame_ok(frame)
    st = protocol.parse_status(frame)
    assert st['firmware'] == '6.0' and st['protocol'] == protocol.PROTOCOL_VERSION
    assert st['fault_kind'] == 'reverse' and st['fault_wheel'] == 'right'
    assert (st['fault_target_tps'], st['fault_measured_tps'], st['fault_pwm']) == (-101, 55, 650)
    assert st['fault_count'] == 4
    assert st['reset_text'].startswith('brown-out')
    assert st['reset_reason'] in protocol.UNEXPECTED_RESETS
    assert st['uptime_s'] == 123.456
    assert (st['i2c_errors'], st['bad_commands'], st['max_ctrl_gap_ms']) == (7, 3, 21)
    assert not st['imu_ok'] and st['drivers_on']


def test_no_fault_and_unknown_codes():
    st = protocol.parse_status(protocol.build_status())
    assert st['fault_kind'] == '' and st['fault_wheel'] is None and st['imu_ok']
    st = protocol.parse_status(protocol.build_status(fault_code=42))
    assert st['fault_kind'] == 'code 42'


def test_uptime_wrap_is_not_a_restart():
    assert protocol.board_restarted(3600.0, 1.2)            # went back: restarted
    assert not protocol.board_restarted(10.0, 10.1)
    wrap = protocol.UPTIME_WRAP_S
    assert not protocol.board_restarted(wrap - 0.05, 0.05)  # 49.7 days: the counter wrapped
    assert protocol.board_restarted(wrap - 600.0, 0.05)
    st = protocol.parse_status(protocol.build_status(fault_code=6))
    assert st['fault_kind'] == 'encoder_accel'


def test_corrupted_frame_is_rejected():
    frame = bytearray(protocol.build_status(fault_code=1))
    frame[7] ^= 0x10
    assert not protocol.frame_ok(bytes(frame))


def test_firmware_fault_latches_like_a_bridge_fault():
    m = StallMonitor(clear_s=0.5)
    fault = {'wheel': 'left', 'kind': 'stall', 'source': 'firmware',
             'target': 0.3, 'measured': 0.0}
    assert m.trip(fault)['source'] == 'firmware'
    # Still commanded: stays latched; a second fault doesn't replace the first.
    assert m.update(0.3, 0.3, 0.0, 0.0, 0.1)['kind'] == 'stall'
    assert m.trip(dict(fault, kind='reverse'))['kind'] == 'stall'
    for _ in range(4):
        assert m.update(0.0, 0.0, 0.0, 0.0, 0.1) is not None
    assert m.update(0.0, 0.0, 0.0, 0.0, 0.1) is None


def test_drive_state_in_the_robots_frame():
    # Drive frame: left fwd 520, left back 480, right fwd 700, right back 650.
    frame = protocol.build_drive_state(start=(520, 480, 700, 650), load=(30, 90), out=(0, 0),
                                       limit=850, bits=0b0110)
    assert protocol.frame_ok(frame)
    st = protocol.parse_drive_state(frame)
    assert st['start_pwm']['right']['forward'] == 700 and st['push_limit'] == 850
    assert st['stuck'] == {'left': False, 'right': True}
    assert st['at_limit'] == {'left': True, 'right': False}
    same = protocol.to_robot_frame(st, reversed_drive=False)
    assert same == st
    # Drive turned round: its right wheel is the robot's left, its forward the robot's backward.
    robot = protocol.to_robot_frame(st, reversed_drive=True)
    assert robot['start_pwm']['left'] == {'forward': 650, 'backward': 700}
    assert robot['start_pwm']['right'] == {'forward': 480, 'backward': 520}
    assert robot['load_pwm'] == {'left': 90, 'right': 30}
    assert robot['push_limit'] == 850


def test_drive_fault_in_the_robots_frame():
    # 2026-11-25: the robot drove forward, the panel said "commanded -0.58 m/s".
    fault = {'wheel': 'right', 'kind': 'stall', 'target': -0.58, 'measured': 0.0, 'pwm': -850}
    robot = protocol.fault_to_robot_frame(fault, reversed_drive=True)
    assert robot['wheel'] == 'left' and robot['target'] == 0.58 and robot['kind'] == 'stall'
    assert fault['wheel'] == 'right'                       # the original is left alone
    assert protocol.fault_to_robot_frame(fault, reversed_drive=False) == fault
    assert protocol.fault_to_robot_frame({'wheel': None, 'kind': 'encoder_accel'}, True)[
        'wheel'] is None


def test_hoverboard_board_frame():
    frame = protocol.build_board(battery=2431, temp=412, errors=(1, 0), uptime=70,
                                 bad=(3, 5), restarts=1, bits=3)
    assert len(frame) == protocol.FRAME_LEN and protocol.frame_ok(frame)
    board = protocol.parse_board(frame)
    assert board['version'] == 2 and board['answers'] and board['ready']
    assert not board['switched_off']
    assert board['battery_v'] == 24.31 and board['temp_c'] == 41.2
    assert board['bad_frames'] == {'board': 3, 'esp32': 5} and board['restarts'] == 1
    assert board['error'] == {'left': 'hall sensors not connected', 'right': ''}
    # Drive left is the robot's right wheel when the drive is mounted turned round.
    assert protocol.to_robot_frame(board, True)['error'] == {
        'left': '', 'right': 'hall sensors not connected'}


def test_board_error_bits():
    assert protocol.board_error_text(0) == ''
    assert protocol.board_error_text(5) == 'hall sensors not connected, wheel blocked'
    assert protocol.board_error_text(8) == 'code 8'


def test_firmware_7_faults_have_names():
    for code, kind in ((7, 'board_silent'), (8, 'wheel_sensor'), (9, 'board_hot'),
                       (10, 'battery_low'), (11, 'board_old'), (12, 'turn_mismatch')):
        st = protocol.parse_status(protocol.build_status(major=7, fault_code=code))
        assert st['fault_kind'] == kind
