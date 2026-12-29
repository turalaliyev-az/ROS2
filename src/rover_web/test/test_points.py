"""Points put down by driving: which map they are on, and the drives to them."""
import asyncio
import time
from types import SimpleNamespace

import pytest

server = pytest.importorskip('rover_web.server')
Controller = server.Controller

SPOTS = [{'id': 1, 'name': 'Nöqtə 1', 'x': 1.0, 'y': 0.0, 'yaw': 0.1},
         {'id': 3, 'name': 'Anbar', 'x': 4.0, 'y': 2.0, 'yaw': 1.5}]


class FakeRos:
    def __init__(self):
        self.report = {'map': 'hall', 'maps': ['hall'], 'on': False, 'placed': 0, 'wait': None,
                       'list': SPOTS}
        self.events, self.told, self.goals = [], [], []
        self.active, self.loc, self.pose = False, 'good', {'x': 0, 'y': 0, 'yaw': 0}
        self.journal = None

    def latest_points(self):
        return self.report

    def latest_tracks(self):
        return None

    def point_command(self, cmd, **args):
        self.told.append((cmd, args))

    def event(self, level, text):
        self.events.append((level, text))

    def nav_active(self):
        return self.active

    def localization_state(self):
        return self.loc

    def robot_pose(self):
        return self.pose

    def goto(self, x, y, yaw, label, kind='goto'):
        self.goals.append((x, y, yaw, label))
        return True

    def route(self, points, loops, label):
        self.goals.append((points, loops, label))


def panel(**over):
    c = SimpleNamespace(
        ros=FakeRos(), mode='navigation', mode_state='ready', explorer_on=False,
        loc_confirmed=True, external_nav=False, map_session='', collect_when_ready=False,
        _points_told=0.0, operator_stop=False, blockers=[],
        approach=SimpleNamespace(cancel=lambda: None), _stop_track=lambda why: None,
        store=SimpleNamespace(settings={'active_map': 'hall'}))
    for name in ('points_map', 'points_state', 'collecting', '_end_collecting', 'follow_points',
                 'point_request', 'go_to_points', '_points_adopted', '_watch_recording', 'handle'):
        setattr(c, name, getattr(Controller, name).__get__(c))
    c.motion_blockers = lambda need=None: c.blockers
    for name, value in over.items():
        setattr(c, name, value)
    return c


def do(c, cmd, **args):
    asyncio.run(c.handle({'cmd': cmd, **args}))


def test_to_one_point_as_the_robot_stood_there():
    c = panel()
    do(c, 'point_go', id=3)
    assert c.ros.goals == [(4.0, 2.0, 1.5, 'Anbar')]
    do(c, 'point_go', id=2)
    assert len(c.ros.goals) == 1 and c.ros.events[-1][0] == 'error'


def test_to_all_of_them_and_back():
    c = panel()
    do(c, 'point_route')
    do(c, 'point_route', reverse=True, loops=2)
    assert c.ros.goals[0] == ([(1.0, 0.0, 0.1), (4.0, 2.0, 1.5)], 0, 'Nöqtələr: 2')
    assert c.ros.goals[1][:2] == ([(4.0, 2.0, None), (1.0, 0.0, None)], 2)


def test_no_drive_past_the_checks():
    c = panel(blockers=['lidar yoxdur'])
    do(c, 'point_go', id=1)
    do(c, 'point_route')
    assert c.ros.goals == [] and len(c.ros.events) == 2
    c = panel(mode_state='localizing')
    do(c, 'point_go', id=1)
    assert c.ros.goals == []
    c = panel()
    c.ros.report['map'] = 'other'      # these are not of the map the robot is on
    do(c, 'point_go', id=1)
    assert c.ros.goals == []


def test_works_where_there_is_no_map_yet():
    c = panel(mode='mapping', map_session='@5')
    c.ros.report['map'] = '@5'
    c.ros.loc = None
    do(c, 'point_start')
    do(c, 'point_go', id=1)
    assert c.ros.told == [('start', {})] and len(c.ros.goals) == 1


@pytest.mark.parametrize('over, loc, active', [
    ({'mode_state': 'starting'}, 'good', False), ({'loc_confirmed': False}, 'good', False),
    ({}, 'lost', False), ({}, 'weak', False), ({}, 'good', True),
    ({'explorer_on': True}, 'good', False)])
def test_no_collecting_when_places_or_drives_are_not_the_operators(over, loc, active):
    c = panel(**over)
    c.ros.loc, c.ros.active = loc, active
    do(c, 'point_start')
    assert c.ros.told == [] and c.ros.events[-1][0] == 'error'


def test_sent_off_by_itself_the_robot_puts_down_no_more():
    c = panel()
    c.ros.report['on'] = True
    do(c, 'point_go', id=1)
    assert c.ros.told == [('finish', {})] and len(c.ros.goals) == 1


def test_a_lost_robot_puts_down_no_more():
    c = panel()
    c.ros.report['on'] = True
    c._watch_recording()
    assert c.ros.told == []
    c.ros.loc = 'lost'
    c._watch_recording()
    assert c.ros.told == [('finish', {})]


def test_the_map_is_told_and_a_new_one_begun_on():
    c = panel(mode='mapping', mode_state='starting', map_session='@7', collect_when_ready=True)
    c.follow_points()
    c.follow_points()
    assert c.ros.told == [('map', {'map': '@7'})]     # once a second
    c.ros.report['map'] = '@7'
    c.follow_points()
    assert len(c.ros.told) == 1                       # SLAM is not up yet
    c.mode_state = 'ready'
    c.follow_points()
    c.follow_points()
    assert c.ros.told[1:] == [('start', {})]
    c.mode = 'idle'
    c._points_told = 0.0
    c.follow_points()
    assert c.ros.told[-1] == ('map', {'map': ''})


def test_names_are_cleaned_and_a_dead_program_is_said():
    c = panel()
    do(c, 'point_rename', id='3', name='  Qapı  ')
    do(c, 'point_delete', id=1)
    assert c.ros.told == [('rename', {'id': 3, 'name': 'Qapı'}), ('delete', {'id': 1})]
    c.ros.report = None
    do(c, 'point_start')
    assert len(c.ros.told) == 2 and c.ros.events[-1][0] == 'error'


def test_saving_the_map_waits_for_its_points():
    c = panel()
    c.ros.report['maps'] = ['yeni']
    begun = time.monotonic()
    asyncio.run(c._points_adopted('yeni'))
    assert time.monotonic() - begun < 0.5 and c.ros.events == []
    asyncio.run(c._points_adopted('other', timeout=0.2))
    assert c.ros.events[-1][0] == 'error'
