from motor_bridge.stall_monitor import StallMonitor

DT = 0.05


def run(monitor, seconds, target_l, target_r, measured_l, measured_r):
    fault = None
    for _ in range(round(seconds / DT)):
        fault = monitor.update(target_l, target_r, measured_l, measured_r, DT)
    return fault


def test_following_wheels_never_fault():
    m = StallMonitor()
    assert run(m, 10, 0.2, 0.2, 0.19, 0.21) is None
    assert run(m, 10, -0.3, 0.3, -0.25, 0.28) is None


def test_slow_commands_and_rest_are_ignored():
    m = StallMonitor()
    assert run(m, 10, 0.03, 0.03, 0.0, 0.0) is None   # below the minimum: may legitimately sit
    assert run(m, 10, 0.0, 0.0, 0.0, 0.0) is None


def test_a_stuck_wheel_faults_after_the_hold_time():
    m = StallMonitor(hold_s=1.5)
    assert run(m, 1.4, 0.2, 0.2, 0.2, 0.0) is None
    fault = run(m, 0.2, 0.2, 0.2, 0.2, 0.0)
    assert fault['wheel'] == 'right' and fault['target'] == 0.2 and fault['measured'] == 0.0


def test_wrong_direction_counts_as_stuck():
    m = StallMonitor()
    assert run(m, 2.0, 0.2, 0.2, -0.1, 0.2)['wheel'] == 'left'


def test_brief_stalls_reset():
    m = StallMonitor(hold_s=1.5)
    for _ in range(5):
        assert run(m, 1.0, 0.2, 0.2, 0.0, 0.2) is None   # stuck for 1 s ...
        assert run(m, 0.2, 0.2, 0.2, 0.2, 0.2) is None   # ... then rolls again


def test_fault_latches_until_commanded_to_zero():
    m = StallMonitor(clear_s=0.5)
    assert run(m, 2.0, 0.2, 0.2, 0.0, 0.0) is not None
    # still commanded: stays faulted even though nothing is measured
    assert run(m, 5.0, 0.2, 0.2, 0.0, 0.0) is not None
    assert run(m, 0.3, 0.0, 0.0, 0.0, 0.0) is not None   # not long enough at zero
    assert run(m, 0.3, 0.0, 0.0, 0.0, 0.0) is None
    assert run(m, 1.0, 0.2, 0.2, 0.2, 0.2) is None        # driving normally again


def test_a_fault_the_esp32_holds_stays_however_long_the_robot_stands():
    m = StallMonitor(clear_s=0.5)
    m.trip({'wheel': None, 'kind': 'battery_low', 'source': 'firmware'})
    for _ in range(200):
        assert m.update(0.0, 0.0, 0.0, 0.0, DT, held=True)['kind'] == 'battery_low'
    # The battery is charged, the board lets go: half a second later it may drive.
    assert run(m, 0.4, 0.0, 0.0, 0.0, 0.0) is not None
    assert run(m, 0.2, 0.0, 0.0, 0.0, 0.0) is None


def test_the_board_holds_its_fault_until_it_says_otherwise():
    import contextlib
    import time
    from types import SimpleNamespace

    from motor_bridge.serial_bridge_node import MotorBridgeNode
    node = SimpleNamespace(_state_lock=contextlib.nullcontext(), _fw_status=None,
                           _fw_status_time=0.0)
    assert not MotorBridgeNode._board_holds_fault(node)   # firmware 5 sends no status
    node._fw_status, node._fw_status_time = {'fault_code': 10}, time.monotonic()
    assert MotorBridgeNode._board_holds_fault(node)
    node._fw_status = {'fault_code': 0}
    assert not MotorBridgeNode._board_holds_fault(node)
    node._fw_status_time -= 3.0   # unplugged: nothing drives, whatever it said last
    assert MotorBridgeNode._board_holds_fault(node)


def test_release_drops_a_latched_fault():
    m = StallMonitor()
    m.trip({'wheel': None, 'kind': 'board_silent'})
    assert m.update(0.5, 0.5, 0.0, 0.0, DT) is not None
    m.release()
    assert m.update(0.5, 0.5, 0.0, 0.0, DT) is None


def test_drive_direction_is_swapped_only_standing_still():
    from motor_bridge.serial_bridge_node import reverse_refusal
    assert reverse_refusal(0.0, 0.0, 0.0, 0.0, 0.05) is None
    assert reverse_refusal(0.0, 0.0, 0.01, -0.01, 0.05) is None   # hall jitter at rest
    assert reverse_refusal(0.1, 0.0, 0.0, 0.0, 0.05) is not None  # being driven
    assert reverse_refusal(0.0, 0.3, 0.0, 0.0, 0.05) is not None  # turning
    assert reverse_refusal(0.0, 0.0, 0.15, 0.15, 0.05) is not None  # still rolling
    # No wheel feedback for a while (board silent): what is sent decides.
    assert reverse_refusal(0.0, 0.0, 0.15, 0.15, 2.0) is None


def test_reverse_drive_is_taken_at_run_time_as_a_bool_only():
    import contextlib
    import time
    from types import SimpleNamespace

    from rclpy.parameter import Parameter

    from motor_bridge.serial_bridge_node import MotorBridgeNode
    sent = []
    node = SimpleNamespace(
        _measured=(time.monotonic(), 0.0, 0.0), _v=0.0, _w=0.0, drive_sign=1.0,
        _target_v=0.0, _target_w=0.0, _cmd_lock=contextlib.nullcontext(),
        reversed_pub=SimpleNamespace(publish=lambda m: sent.append(m.data)),
        get_logger=lambda: SimpleNamespace(warning=lambda text: None))
    ok = MotorBridgeNode._on_set_parameters(node, [Parameter('reverse_drive', value=True)])
    assert ok.successful and node.drive_sign == -1.0 and sent == [True]
    for wrong in (Parameter('reverse_drive', value=1), Parameter('wheel_radius', value=0.1)):
        assert not MotorBridgeNode._on_set_parameters(node, [wrong]).successful
    node._v = 0.2   # being driven
    assert not MotorBridgeNode._on_set_parameters(
        node, [Parameter('reverse_drive', value=False)]).successful
    assert node.drive_sign == -1.0
