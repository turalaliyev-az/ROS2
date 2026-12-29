"""Taught ways: the panel drives the pieces tracks_node wants, and only what may be driven."""
import contextlib
import time
from types import SimpleNamespace

import pytest

server = pytest.importorskip('rover_web.server')
Controller = server.Controller


class FakeRos:
    def __init__(self):
        self.lock = contextlib.nullcontext()
        self.report = {'trip': None, 'run': None, 'recording': None, 'sides': {}, 'tracks': [
            {'name': 'A', 'map': 'hall'}, {'name': 'B', 'map': 'other'}]}
        self.orders = {'open': [], 'paused': False}
        self.events, self.told, self.goals, self.stops = [], [], [], []
        self.goal_id, self.last_goal, self.nav = 0, None, {'active': False}
        self.recovery = SimpleNamespace(busy=lambda: False)
        self.loc = 'good'

    def latest_tracks(self):
        return self.report

    def latest_orders(self):
        return self.orders

    def track_command(self, cmd, **args):
        self.told.append((cmd, args))

    def event(self, level, text):
        self.events.append((level, text))

    def nav_active(self):
        return self.nav['active']

    def localization_state(self):
        return self.loc

    def goto(self, x, y, yaw, label, kind='goto'):
        self.goal_id += 1
        self.goals.append((x, y, label, kind))
        self.nav, self.last_goal = {'active': True}, None
        return True

    def end(self, status):
        self.nav = {'active': False}
        self.last_goal = {'id': self.goal_id, 'status': status, 'kind': 'track'}

    def cancel(self):
        self.stops.append('own')
        self.end('canceled')

    def cancel_everything(self):
        self.stops.append('all')
        self.end('canceled')

    def drive(self, v, w):
        assert (v, w) == (0.0, 0.0)


def panel(**over):
    c = SimpleNamespace(
        ros=FakeRos(), mode='navigation', mode_state='ready', operator_stop=False,
        explorer_on=False, track_trips=server.WantedTrips('gone'), table_done=(None, False),
        lost_task=None, battery=None, loc_confirmed=True, external_nav=False,
        approach=SimpleNamespace(active=False, cancel=lambda: None),
        store=SimpleNamespace(settings={'active_map': 'hall', 'auto_home': True,
                                        'auto_home_level': 20}),
        motion_blockers=lambda: [], robot_battery=lambda: None, collecting=lambda: False,
        _why_unreachable=lambda report: '; yol dardır')
    c.track_trips.met = True
    for name, value in over.items():
        setattr(c, name, value)
    for name in ('_follow_trips', '_cannot_start_trip', '_start_track_trip', '_trip_end',
                 '_battery_low', 'track_running', '_stop_track', 'track_request',
                 '_watch_recording', 'tracks_state'):
        setattr(c, name, getattr(Controller, name).__get__(c))
    return c


def want(c, seq, x=5.0, where='hall'):
    c.ros.report['trip'] = {'seq': seq, 'x': x, 'y': 1.0, 'yaw': 0.0, 'text': 'Yol "A"',
                            'map': where}
    c.ros.report['run'] = {'name': 'A', 'stage': 'follow'}


def step(c):
    Controller.follow_tracks(c)
    return [a for cmd, a in c.ros.told if cmd == 'trip']


def test_each_piece_is_one_goal_and_its_end_is_told():
    c = panel()
    want(c, 7)
    for _ in range(4):
        assert step(c) == []
    assert c.ros.goals == [(5.0, 1.0, 'Yol "A"', 'track')]
    c.ros.end('reached')
    assert step(c) == [{'seq': 7, 'result': 'arrived', 'why': ''}]
    want(c, 8, 9.0)
    step(c)
    assert len(c.ros.goals) == 2 and c.ros.stops == []
    c.ros.end('failed')
    assert step(c)[-1] == {'seq': 8, 'result': 'failed', 'why': 'yol dardır'}


def test_the_robot_stops_when_the_way_is_stopped_or_its_program_dies():
    for gone in (False, True):
        c = panel()
        want(c, 7)
        step(c)
        if gone:
            c.ros.report = None
        else:   # over a border: tracks_node wants no trip any more
            c.ros.report['trip'] = None
        step(c)
        assert c.ros.stops == ['all']
        assert ('error', 'gone') in c.ros.events if gone else not c.ros.events


@pytest.mark.parametrize('over, where, result', [
    ({'operator_stop': True}, 'hall', 'stopped'),
    ({'mode_state': 'localizing'}, 'hall', 'refused'),
    ({'motion_blockers': lambda: ['lidar yoxdur']}, 'hall', 'refused'),
    ({}, 'other', 'refused')])
def test_a_piece_is_not_driven(over, where, result):
    c = panel(**over)
    want(c, 7, where=where)
    assert [t['result'] for t in step(c)] == [result] and c.ros.goals == []


def test_stop_ends_a_way_between_two_pieces_too():
    c = panel()
    c.ros.report['run'] = {'name': 'A', 'stage': 'opening'}
    c._stop_track('STOP basıldı')
    assert c.ros.told == [('stop', {'why': 'STOP basıldı'})]
    c.ros.report['run']['stage'] = 'stopped'
    c._stop_track('STOP basıldı')
    assert len(c.ros.told) == 1


def test_go_and_resume_are_checked_first():
    c = panel()
    c.track_request('track_go', {'name': 'A', 'reverse': True})
    assert c.ros.told == [('go', {'map': 'hall', 'name': 'A', 'reverse': True})]
    for over in ({'operator_stop': True}, {'mode': 'mapping'}, {'mode_state': 'starting'},
                 {'motion_blockers': lambda: ['lidar yoxdur']},
                 {'battery': {'percent': 15, 'plugged': False}}):
        for command in ('track_go', 'track_resume'):
            c = panel(**over)
            c.track_request(command, {'name': 'A'})
            assert c.ros.told == [] and c.ros.events[-1][0] == 'error', over
    c = panel()
    c.ros.orders['open'] = [{'id': 1}]
    c.track_request('track_go', {'name': 'A'})
    assert c.ros.told == [], 'a delivery is under way'
    c.ros.orders['paused'] = True
    c.track_request('track_go', {'name': 'A'})
    assert c.ros.told[0][0] == 'go'


def test_recording_needs_a_sure_place():
    c = panel()
    c.track_request('track_record', {})
    assert c.ros.told == [('record', {'map': 'hall'})]
    for over, loc in (({'loc_confirmed': False}, 'good'), ({}, 'lost'), ({}, 'weak')):
        c = panel(**over)
        c.ros.loc = loc
        c.track_request('track_record', {})
        assert c.ros.told == [] and c.ros.events[-1][0] == 'error'


def test_a_recording_ends_when_the_robot_is_lost():
    c = panel()
    c.ros.report['recording'] = {'on': True}
    c._watch_recording()
    assert c.ros.told == []
    c.ros.loc = 'lost'
    c._watch_recording()
    assert c.ros.told == [('finish', {})] and c.ros.events[-1][0] == 'warn'


def test_saving_passes_on_a_clean_name_and_both_borders():
    c = panel()
    c.track_request('track_save', {'name': '  Anbar ' + 'x' * 50, 'left': '1', 'right': 0.8})
    cmd, args = c.ros.told[0]
    assert cmd == 'save' and args['left'] == 1.0 and args['right'] == 0.8
    assert args['name'].startswith('Anbar') and len(args['name']) == 30
    c.ros.report = None
    c.track_request('track_save', {'name': 'B', 'left': 1, 'right': 1})
    assert len(c.ros.told) == 1 and c.ros.events[-1][0] == 'error'


def test_the_pages_get_only_this_maps_ways():
    c = panel()
    assert [t['name'] for t in c.tracks_state('hall')['tracks']] == ['A']
    c.ros.report = None
    assert c.tracks_state('hall') is None


def test_a_trip_that_never_says_how_it_ended_is_given_up():
    c = panel()
    want(c, 7)
    step(c)
    c.ros.nav = {'active': False}
    step(c)
    c.track_trips.trip['quiet'] = time.monotonic() - server.TRIP_SILENT_S - 0.1
    assert step(c)[0]['result'] == 'canceled'
