import math

import pytest

from rover_web import stall_recovery as sr
from rover_web.stall_recovery import bump_point, StallRecovery

GOTO = {'type': 'goto', 'x': 5.0, 'y': 2.0, 'yaw': 0.0, 'label': 'Masa 1', 'kind': 'table'}
STALL = {'wheel': 'left', 'kind': 'stall', 'source': 'firmware', 'target': 0.3, 'measured': 0.0}


def run_to_resume(r, t=0.0):
    """Fault clears at once, backing off works: the actions in order."""
    actions = [r.step(t, fault_present=True)]
    actions.append(r.step(t + 1.0, fault_present=False))
    actions.append(r.step(t + 2.0, fault_present=False))                  # still backing off
    actions.append(r.step(t + 3.0, fault_present=False, backoff_result='ok'))
    actions.append(r.step(t + 3.0 + sr.SETTLE_S, fault_present=False))
    return [a for a in actions if a]


def test_bump_lands_just_ahead_of_the_stalled_wheel():
    pose = {'x': 1.0, 'y': 2.0, 'yaw': 0.0}
    x, y = bump_point(pose, 'left', True, track=0.555, wheel_radius=0.07)
    assert x == pytest.approx(1.0 + 0.07 + sr.AHEAD_M) and y == pytest.approx(2.0 + 0.2775)
    x, y = bump_point(pose, 'right', False, track=0.555, wheel_radius=0.07)
    assert x == pytest.approx(1.0 - 0.07 - sr.AHEAD_M) and y == pytest.approx(2.0 - 0.2775)
    # Facing +y: the robot's left is -x.
    x, y = bump_point({'x': 0.0, 'y': 0.0, 'yaw': math.pi / 2}, 'left', True, 0.555, 0.07)
    assert x == pytest.approx(-0.2775) and y == pytest.approx(0.07 + sr.AHEAD_M)


def test_a_stall_on_a_mission_backs_off_and_resumes():
    r = StallRecovery()
    r.new_mission(GOTO)
    assert r.on_fault(STALL, 0.0) == ('recover', None)
    assert r.forward and r.busy()
    assert run_to_resume(r) == ['backoff', 'backed_off', 'resume']
    assert not r.busy() and r.mission == GOTO and r.attempts == 1


def test_a_stall_going_backward_backs_off_forward():
    r = StallRecovery()
    r.new_mission(GOTO)
    r.on_fault(dict(STALL, target=-0.1), 0.0)
    assert not r.forward


def test_three_attempts_then_a_person_must_look():
    r = StallRecovery()
    r.new_mission(GOTO)
    for k in range(sr.MAX_ATTEMPTS):
        assert r.on_fault(STALL, 10.0 * k)[0] == 'recover'
        assert run_to_resume(r, 10.0 * k) == ['backoff', 'backed_off', 'resume']
    assert r.on_fault(STALL, 100.0) == ('stop', 'attempts')
    assert r.mission is None


def test_a_new_mission_starts_counting_again():
    r = StallRecovery()
    r.new_mission(GOTO)
    for k in range(sr.MAX_ATTEMPTS):
        r.on_fault(STALL, 10.0 * k)
        run_to_resume(r, 10.0 * k)
    r.new_mission(dict(GOTO, label='Masa 2'))
    assert r.on_fault(STALL, 200.0)[0] == 'recover'


def test_other_faults_and_no_mission_stop_at_once():
    r = StallRecovery()
    assert r.on_fault(STALL, 0.0) == ('stop', None)
    r.new_mission(GOTO)
    assert r.on_fault(dict(STALL, kind='reverse'), 0.0) == ('stop', 'not_stall')
    assert r.mission is None
    r.new_mission(GOTO)
    assert r.on_fault(dict(STALL, kind='encoder_gyro'), 0.0) == ('stop', 'not_stall')


def test_a_stall_while_backing_off_ends_it():
    r = StallRecovery()
    r.new_mission(GOTO)
    r.on_fault(STALL, 0.0)
    assert r.step(1.0, fault_present=False) == 'backoff'
    assert r.on_fault(STALL, 2.0) == ('stop', 'backing')
    assert r.mission is None and not r.busy()


def test_a_fault_that_stays_ends_it():
    r = StallRecovery()
    r.new_mission(GOTO)
    r.on_fault(STALL, 0.0)
    assert r.step(sr.CLEAR_TIMEOUT_S - 1.0, fault_present=True) is None
    assert r.step(sr.CLEAR_TIMEOUT_S + 1.0, fault_present=True) == 'fault_stays'
    assert r.mission is None


def test_no_room_to_back_off_goes_on_from_where_it_is():
    # 2026-11-25 simulation: a wall right behind, Nav2's BackUp refused.
    r = StallRecovery()
    r.new_mission(GOTO)
    r.on_fault(STALL, 0.0)
    r.step(1.0, fault_present=False)
    assert r.step(2.0, fault_present=False, backoff_result='failed') == 'no_room'
    assert r.step(2.0 + sr.SETTLE_S, fault_present=False) == 'resume'
    assert r.mission == GOTO


def test_backing_off_that_hangs_ends_it():
    r = StallRecovery()
    r.new_mission(GOTO)
    r.on_fault(STALL, 0.0)
    r.step(1.0, fault_present=False)
    assert r.step(2.0 + sr.BACKOFF_TIMEOUT_S, fault_present=False) == 'backoff_failed'
    assert r.mission is None


def test_navigation_giving_up_gets_one_more_try():
    r = StallRecovery()
    r.new_mission(GOTO)
    assert r.on_abort(0.0) and r.busy()
    assert r.step(sr.RETRY_WAIT_S - 0.5, fault_present=False) is None
    assert r.step(sr.RETRY_WAIT_S + 0.1, fault_present=False) == 'resume'
    assert not r.on_abort(30.0) and r.mission is None    # the second time it stays given up
    assert not StallRecovery().on_abort(0.0)              # nothing to send again


def test_stalls_and_retries_are_counted_apart():
    r = StallRecovery()
    r.new_mission(GOTO)
    assert r.on_abort(0.0)
    r.step(sr.RETRY_WAIT_S + 0.1, fault_present=False)
    assert r.on_fault(STALL, 10.0)[0] == 'recover'
    assert run_to_resume(r, 10.0) == ['backoff', 'backed_off', 'resume']


def test_the_mark_after_backing_off_is_clear_of_the_outline():
    # 2026-11-25 simulation: marked where it stalled, the spot lay inside the
    # footprint and Nav2 refused to move at all.
    from rover_bringup import profile
    from rover_perception.map_changes import BUMP_RADIUS_M
    d = profile.derive(profile.DEFAULT)
    front = d['footprint'][0][0]
    x, _ = bump_point({'x': 0.0, 'y': 0.0, 'yaw': 0.0}, 'left', True, 0.555, d['wheel_radius'])
    assert x - BUMP_RADIUS_M < front                       # where it stalled: inside
    assert x + sr.BACKOFF_M - BUMP_RADIUS_M > front        # after backing off: outside
    shifted, _ = bump_point({'x': 0.0, 'y': 0.0, 'yaw': 0.0}, 'left', True, 0.555,
                            d['wheel_radius'], ahead=front + BUMP_RADIUS_M + 0.02)
    assert shifted - BUMP_RADIUS_M > front
