"""loc_keeper says the robot is lost on a trip: it stops, is found from the scan, and goes on."""
import asyncio
import contextlib
from types import SimpleNamespace

import pytest

server = pytest.importorskip('rover_web.server')
Controller = server.Controller


class FakeRecovery:
    def __init__(self, mission):
        self.mission = mission
        self.stalled = False

    def busy(self):
        return self.stalled

    def end_mission(self):
        self.mission = None


class FakeRos:
    def __init__(self, state='lost', mission=None):
        self.lock = contextlib.nullcontext()
        self.nav = {'active': True}
        self.recovery = FakeRecovery(mission or {'type': 'goto', 'label': 'Masa 1'})
        self.state = state
        self.events, self.cancels, self.resumed = [], [], []
        self.amcl = {'x': 1.0, 'y': 2.0, 'yaw': 0.0, 'std_xy': 0.9, 'std_yaw': 0.5}
        self.amcl_count = 0
        self.velocity = (0.0, 0.0)

    def localization_state(self):
        return self.state

    def event(self, level, text):
        self.events.append((level, text))

    def cancel(self, end_mission=True):
        self.cancels.append(end_mission)
        self.nav['active'] = False

    def _resume_mission(self, note=''):
        self.resumed.append(note)
        self.nav['active'] = True


def controller(ros, found):
    c = SimpleNamespace(ros=ros, mode='navigation', mode_state='ready', external_nav=False,
                        loc_confirmed=True, lost_task=None, lost_mission=None, lost_tries=0,
                        LOST_TRIES=Controller.LOST_TRIES, hints=[], applied=[], unsure=None,
                        joy_time=0.0, STANDING_UNSURE_S=0.0, STANDING_AGAIN_S=1000.0)

    async def scan_localize(hint=None):
        c.hints.append(hint)
        return found

    def apply_localization(f):
        c.applied.append(f)
        ros.amcl_count += 1
    c._scan_localize = scan_localize
    c._apply_localization = apply_localization
    c._find_lost_robot = lambda mission: Controller._find_lost_robot(c, mission)
    c._check_standing = lambda state: Controller._check_standing(c, state)
    c._find_standing_robot = lambda *a: Controller._find_standing_robot(c, *a)
    return c


def check(c):
    async def go():
        Controller._check_lost(c)
        if c.lost_task is not None:
            await c.lost_task
    asyncio.run(go())


FOUND = {'x': 4.0, 'y': 5.0, 'yaw': 0.3, 'trusted': True}


def test_found_from_the_scan_it_goes_on_with_the_same_mission():
    ros = FakeRos()
    c = controller(ros, FOUND)
    check(c)
    assert ros.cancels == [False]                     # stopped, the mission kept
    assert c.hints == [(1.0, 2.0, 0.0)]               # where AMCL had it, as a hint
    assert c.applied == [FOUND]
    assert ros.resumed and '4.00' in ros.resumed[0]
    assert ros.recovery.mission is not None and c.mode_state == 'ready'
    assert ros.events[0][0] == 'warn'


def test_not_found_the_mission_ends_and_the_operator_is_asked():
    ros = FakeRos()
    c = controller(ros, dict(FOUND, trusted=False))
    check(c)
    assert ros.recovery.mission is None and not ros.resumed and not c.applied
    assert not c.loc_confirmed
    assert ros.events[-1][0] == 'error' and 'Masa 1' in ros.events[-1][1]


def test_lost_again_and_again_on_one_mission_it_stops_trying():
    ros = FakeRos()
    c = controller(ros, FOUND)
    for _ in range(Controller.LOST_TRIES):
        check(c)
    assert len(ros.resumed) == Controller.LOST_TRIES
    check(c)
    assert len(c.hints) == Controller.LOST_TRIES      # no more searching
    assert ros.recovery.mission is None and ros.events[-1][0] == 'error'


@pytest.mark.parametrize('change', [
    {'state': 'good'}, {'state': None}, {'driving': False}, {'stalled': True},
    {'mode_state': 'localizing'}, {'external_nav': True},
])
def test_nothing_happens_unless_lost_on_a_trip(change):
    ros = FakeRos(state=change.get('state', 'lost'))
    ros.nav['active'] = change.get('driving', True)
    ros.recovery.stalled = change.get('stalled', False)
    c = controller(ros, FOUND)
    c.mode_state = change.get('mode_state', 'ready')
    c.external_nav = change.get('external_nav', False)
    check(c)
    assert not ros.cancels and not c.hints and not ros.events


# ---------------- standing, picked up and put down elsewhere ----------------

BETTER = dict(FOUND, hits=0.9, hint_hits=0.35)


def standing(state, found, **kw):
    ros = FakeRos(state=state)
    ros.nav['active'] = False
    ros.recovery.mission = None
    c = controller(ros, found)
    for key, value in kw.items():
        setattr(c, key, value)
    return ros, c


@pytest.mark.parametrize('state', ['lost', 'weak'])
def test_put_down_elsewhere_while_standing_it_finds_itself(state):
    ros, c = standing(state, BETTER)
    check(c)
    assert c.hints == [(1.0, 2.0, 0.0)] and c.applied == [BETTER]
    assert ros.events == [('info', ros.events[0][1])] and '4.00' in ros.events[0][1]
    assert not ros.cancels and not ros.resumed


def test_a_place_that_fits_no_better_is_not_believed():
    # A hall full of new things: a weak fit where it is, and nowhere a better one.
    ros, c = standing('weak', dict(FOUND, hits=0.5, hint_hits=0.45))
    check(c)
    assert c.hints and not c.applied and not ros.events and c.loc_confirmed
    check(c)
    assert len(c.hints) == 1          # looked once for this standing


def test_found_nowhere_the_operator_is_asked_once():
    ros, c = standing('lost', dict(BETTER, trusted=False), STANDING_AGAIN_S=0.0)
    check(c)
    check(c)
    assert len(c.hints) == 2 and not c.applied and not c.loc_confirmed
    assert [level for level, _ in ros.events] == ['warn']


def test_not_while_it_drives_nor_before_it_stood_a_while():
    ros, c = standing('lost', BETTER, STANDING_UNSURE_S=60.0)
    check(c)
    assert not c.hints and c.unsure is not None
    ros.velocity = (0.1, 0.0)         # by hand
    check(c)
    assert c.unsure is None
    ros, c = standing('good', BETTER)
    check(c)
    assert not c.hints and c.unsure is None


def test_sent_off_during_the_search_it_is_left_alone():
    ros, c = standing('weak', BETTER)
    looked = c._scan_localize

    async def then_sent_off(hint=None):
        ros.nav['active'] = True
        return await looked(hint)
    c._scan_localize = then_sent_off
    check(c)
    assert not c.applied and not ros.events
