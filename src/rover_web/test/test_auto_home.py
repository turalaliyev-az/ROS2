"""The trip home on a low PC battery: never while the robot's place is unknown."""
import contextlib
from types import SimpleNamespace

from rover_web.server import Controller


def robot(percent=7, confirmed=False, plugged=False, on=True):
    events, trips = [], []
    ros = SimpleNamespace(lock=contextlib.nullcontext(), nav={'active': False, 'kind': None},
                          event=lambda level, text: events.append(text))
    return SimpleNamespace(
        battery={'percent': percent, 'plugged': plugged}, ros=ros, mode='navigation',
        store=SimpleNamespace(settings={'auto_home': on, 'auto_home_level': 20}),
        mode_state='ready', loc_confirmed=confirmed, auto_home_level=None,
        auto_home_refused=False, at_home=lambda: False, go_home=lambda: trips.append(1),
        events=events, trips=trips)


def test_stays_while_its_place_is_unknown_and_says_so_once():
    r = robot()
    for _ in range(5):
        Controller._check_auto_home(r)
    assert r.trips == [] and len(r.events) == 1
    r.loc_confirmed = True
    Controller._check_auto_home(r)
    assert r.trips == [1]


def test_goes_home_once_when_it_knows_its_place():
    r = robot(confirmed=True)
    for _ in range(5):
        Controller._check_auto_home(r)
    assert r.trips == [1]


def test_stays_with_enough_battery_or_on_the_charger():
    for r in (robot(percent=50, confirmed=True), robot(plugged=True, confirmed=True),
              robot(on=False, confirmed=True)):
        Controller._check_auto_home(r)
        assert r.trips == []
