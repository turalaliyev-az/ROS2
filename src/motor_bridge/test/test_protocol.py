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
