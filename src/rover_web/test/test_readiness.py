from rover_web import readiness

LIVE = {'esp32': True, 'lidar': True, 'camera': False}
GOOD_LOC = {'std_xy': 0.05}


def test_all_live_and_localized_may_move():
    assert readiness.blockers(LIVE, True, None, GOOD_LOC) == []


def test_each_safety_input_blocks_with_its_own_reason():
    cases = [
        (dict(LIVE, esp32=False), True, None, 'ESP32'),
        (dict(LIVE, lidar=False), True, None, 'lidar'),
        (LIVE, False, None, 'insan tanıma'),
        (LIVE, True, {'wheel': 'left', 'kind': 'stall'}, 'nasazlığı'),
        (LIVE, True, {'wheel': None, 'kind': 'battery_low'}, 'batareyası boşalıb'),
        (LIVE, True, {'wheel': None, 'kind': 'board_hot'}, 'qızıb'),
    ]
    for sensors, people, fault, word in cases:
        reasons = readiness.blockers(sensors, people, fault, GOOD_LOC)
        assert len(reasons) == 1 and word in reasons[0], reasons


def test_camera_alone_does_not_block():
    # The camera feeds the people detector; its own absence shows as the detector's.
    assert readiness.blockers(dict(LIVE, camera=False), True, None, GOOD_LOC) == []


def test_a_spread_out_amcl_is_no_reason_when_the_scan_confirms_it():
    assert readiness.blockers(LIVE, True, None, {'std_xy': 0.8}, scan_confirmed=True) == []
    assert readiness.blockers(LIVE, True, None, None, scan_confirmed=True)   # no pose at all


def test_localization_needed_only_where_asked():
    assert 'bilinmir' in readiness.blockers(LIVE, True, None, None)[0]
    assert 'dəqiq deyil' in readiness.blockers(LIVE, True, None, {'std_xy': 0.8})[0]
    assert readiness.blockers(LIVE, True, None, None, need_localization=False) == []
    # A running mission is not ended by a growing spread while driving.
    assert readiness.safety_blockers(LIVE, True, None) == []


def test_loss_watch_cancels_only_after_the_hold_and_only_during_a_mission():
    w = readiness.LossWatch(hold_s=3.0)
    lost = ['lidar cavab vermir']
    assert w.update(lost, mission_active=False, now=0.0) is None
    assert w.update(lost, mission_active=True, now=10.0) is None
    assert w.update(lost, mission_active=True, now=12.9) is None
    assert w.update(lost, mission_active=True, now=13.0) == lost
    # A brief drop-out that comes back restarts the count.
    assert w.update(lost, mission_active=True, now=20.0) is None
    assert w.update([], mission_active=True, now=21.0) is None
    assert w.update(lost, mission_active=True, now=22.0) is None
    assert w.update(lost, mission_active=True, now=24.5) is None


def test_refusal_text_lists_every_reason():
    text = readiness.refusal_text(['lidar cavab vermir', 'insan tanıma sistemi cavab vermir'])
    assert text.startswith('Robot hərəkət edə bilməz: lidar') and text.endswith('vermir.')


def test_the_operators_stop_and_the_motion_guard_hold_the_robot():
    reasons = readiness.blockers(LIVE, True, None, GOOD_LOC, operator_stop=True)
    assert reasons == [readiness.OPERATOR_STOP]
    assert readiness.guard_problems({'direction': 'ok'}, True) == []
    assert readiness.guard_problems({'direction': 'unknown'}, True) == []
    wrong = readiness.guard_problems({'direction': 'reversed'}, True)
    assert 'platforma çevrilib' in wrong[0] and '"Düzəlt"' in wrong[0]
    assert readiness.blockers(LIVE, True, None, GOOD_LOC, guard=wrong) == wrong
    assert readiness.safety_blockers(LIVE, True, None, guard=wrong) == wrong


def test_which_way_the_robot_is_put_together_otherwise_than_told():
    cases = {('unknown', 'unknown'): None, ('ok', 'ok'): None, ('ok', 'unknown'): None,
             ('unknown', 'ok'): None,
             ('reversed', 'unknown'): 'platform',   # driven straight only
             ('unknown', 'reversed'): 'platform',   # turned on the spot only
             ('reversed', 'reversed'): 'platform',
             ('reversed', 'ok'): 'motors', ('ok', 'reversed'): 'axle'}
    for (direction, axle), how in cases.items():
        guard = {'direction': direction, 'axle': axle}
        assert readiness.mount_problem(guard) == how
        assert bool(readiness.guard_problems(guard, True)) is bool(how)
    assert readiness.mount_problem(None) is None
    # A guard from before it watched the axle.
    assert readiness.mount_problem({'direction': 'ok'}) is None


def test_a_guard_that_went_silent_holds_one_never_started_does_not():
    assert readiness.guard_problems(None, seen=False) == []
    assert 'motion_guard' in readiness.guard_problems(None, seen=True)[0]
