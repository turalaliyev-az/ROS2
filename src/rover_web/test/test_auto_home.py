"""The trip home on a low PC battery, and the warning about the robot's own battery."""
import contextlib
import time
from types import SimpleNamespace

import pytest
from rover_web import server
from rover_web.server import Controller, ON_BATTERY_S, ROBOT_BATTERY_LOW_S


@pytest.fixture
def clock(monkeypatch):
    """Drive time.monotonic by hand: clock.now += seconds."""
    c = SimpleNamespace(now=1000.0)
    monkeypatch.setattr(server, 'time', SimpleNamespace(monotonic=lambda: c.now, time=time.time))
    return c


def robot(percent=7, confirmed=False, plugged=False, on=True):
    events, trips = [], []
    ros = SimpleNamespace(lock=contextlib.nullcontext(), nav={'active': False, 'kind': None},
                          event=lambda level, text: events.append(text))
    return SimpleNamespace(
        battery={'percent': percent, 'plugged': plugged}, ros=ros, mode='navigation',
        store=SimpleNamespace(settings={'auto_home': on, 'auto_home_level': 20}),
        mode_state='ready', loc_confirmed=confirmed, auto_home_level=None, unplugged_since=None,
        auto_home_refused=False, at_home=lambda: False, go_home=lambda: trips.append(1),
        events=events, trips=trips)


def check(r, clock, seconds, plugged=None):
    """Run the housekeeping check every 2 s for this long."""
    if plugged is not None:
        r.battery = {**r.battery, 'plugged': plugged}
    for _ in range(int(seconds / 2)):
        Controller._check_auto_home(r)
        clock.now += 2.0


def test_stays_while_its_place_is_unknown_and_says_so_once(clock):
    r = robot()
    check(r, clock, ON_BATTERY_S + 20)
    assert r.trips == [] and len(r.events) == 1
    r.loc_confirmed = True
    Controller._check_auto_home(r)
    assert r.trips == [1]


def test_goes_home_once_when_it_knows_its_place(clock):
    r = robot(confirmed=True)
    check(r, clock, ON_BATTERY_S + 60)
    assert r.trips == [1]


def test_stays_with_enough_battery_or_on_the_charger(clock):
    for r in (robot(percent=50, confirmed=True), robot(plugged=True, confirmed=True),
              robot(on=False, confirmed=True)):
        check(r, clock, ON_BATTERY_S + 20)
        assert r.trips == []


def test_a_supply_that_drops_out_for_a_moment_does_not_send_it_home(clock):
    r = robot(confirmed=True)
    for _ in range(20):   # 12 s without the charger, 20 s with it, again and again
        check(r, clock, 12, plugged=False)
        check(r, clock, 20, plugged=True)
    assert r.trips == [] and r.events == []
    check(r, clock, ON_BATTERY_S - 2, plugged=False)
    assert r.trips == []
    check(r, clock, 6)
    assert r.trips == [1]


def powered(volts, answers=True, esp32=True, board=True, auto_home=False, confirmed=True):
    events, trips = [], []
    status = {'firmware': '7.0', 'board': {'answers': answers, 'battery_v': volts}} if board \
        else {'firmware': '6.0'}
    ros = SimpleNamespace(drive_status=status, sensors=lambda: {'esp32': esp32},
                          lock=contextlib.nullcontext(), nav={'active': False, 'kind': None},
                          event=lambda level, text: events.append(text))
    r = SimpleNamespace(ros=ros, robot_battery_low_since=None, robot_battery_said=False,
                        robot_battery_was_up=False, mode='navigation', mode_state='ready',
                        store=SimpleNamespace(settings={'auto_home': auto_home}),
                        loc_confirmed=confirmed, at_home=lambda: False,
                        go_home=lambda: trips.append(1), events=events, trips=trips)
    r.robot_battery = lambda: Controller.robot_battery(r)
    return r


def test_robot_battery_as_the_panel_gets_it():
    assert powered(22.18).robot_battery() == {'volts': 22.2, 'low': False}
    assert powered(21.02).robot_battery() == {'volts': 21.0, 'low': True}
    for r in (powered(22.0, answers=False), powered(22.0, esp32=False), powered(0.0),
              powered(22.0, board=False)):
        assert r.robot_battery() is None
    r = powered(22.0)
    r.ros.drive_status = None   # no news from the ESP32 since the start
    assert r.robot_battery() is None


def run(r, clock, volts, seconds):
    r.ros.drive_status['board']['battery_v'] = volts
    for _ in range(int(seconds / 2)):
        Controller._check_robot_battery(r)
        clock.now += 2.0


def test_low_robot_battery_is_said_once_until_charged(clock):
    r = powered(21.9)
    run(r, clock, 21.9, 60)
    run(r, clock, 21.3, ROBOT_BATTERY_LOW_S - 2)   # a pull on the battery, not a low one
    run(r, clock, 21.8, 4)
    assert r.events == []
    run(r, clock, 21.4, 60)
    assert len(r.events) == 1 and '21.4 V' in r.events[0]
    run(r, clock, 21.6, 20)
    run(r, clock, 21.3, 60)
    assert len(r.events) == 1
    run(r, clock, 24.5, 20)
    run(r, clock, 21.4, 60)
    assert len(r.events) == 2
    assert r.trips == []   # the trip home is off


def test_robot_battery_running_low_sends_it_home_once(clock):
    r = powered(23.0, auto_home=True)
    run(r, clock, 23.0, 20)
    run(r, clock, 21.4, 60)
    run(r, clock, 21.6, 10)
    run(r, clock, 21.2, 60)
    assert r.trips == [1] and len(r.events) == 1 and 'evə qayıdır' in r.events[0]
    run(r, clock, 25.0, 60)   # charged, sent out, down again
    run(r, clock, 21.4, 60)
    assert r.trips == [1, 1]


def test_robot_battery_low_from_the_start_never_starts_a_trip(clock):
    # Started on an empty battery, then put on the charger: it must not pull
    # the cable along while the voltage climbs.
    r = powered(20.9, auto_home=True)
    for volts in (20.9, 21.2, 21.4, 21.6, 21.4, 21.9):
        run(r, clock, volts, 30)
    assert r.trips == [] and len(r.events) == 1 and 'şarja qoyun' in r.events[0]


def test_robot_battery_low_with_its_place_unknown_or_at_home(clock):
    lost, home = powered(23.0, auto_home=True, confirmed=False), powered(23.0, auto_home=True)
    home.at_home = lambda: True
    for r in (lost, home):
        run(r, clock, 23.0, 20)
        run(r, clock, 21.4, 60)
        assert r.trips == [] and len(r.events) == 1
        r.loc_confirmed, r.at_home = True, lambda: False
        run(r, clock, 21.4, 60)   # said to charge it: no trip later, by itself
        assert r.trips == []
