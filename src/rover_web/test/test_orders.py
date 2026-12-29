"""Delivery orders: the panel drives the trips orders_node wants, and says how they ended."""
import contextlib
import time
from types import SimpleNamespace

import pytest

server = pytest.importorskip('rover_web.server')
Controller = server.Controller


class FakeRos:
    def __init__(self):
        self.lock = contextlib.nullcontext()
        self.journal = None
        self.report = {'paused': False, 'trip': None, 'open': [], 'locked_for': 0}
        self.events, self.told, self.goals, self.stops = [], [], [], []
        self.goal_id, self.last_goal, self.nav = 0, None, {'active': False}
        self.recovery = SimpleNamespace(busy=lambda: False)
        self.ready = True

    def latest_orders(self):
        return self.report

    def order_command(self, cmd, **args):
        self.told.append((cmd, args))

    def event(self, level, text):
        self.events.append((level, text))

    def nav_active(self):
        return self.nav['active']

    def goto(self, x, y, yaw, label, kind='goto'):
        if not self.ready:
            return False
        self.goal_id += 1
        self.goals.append((x, y, label, kind))
        self.nav, self.last_goal = {'active': True}, None
        return True

    def end(self, status, kind='table'):
        self.nav = {'active': False}
        self.last_goal = {'id': self.goal_id, 'status': status, 'kind': kind}

    def cancel(self):
        self.stops.append('own')
        self.end('canceled')

    def cancel_everything(self):
        self.stops.append('all')
        self.end('canceled')

    def drive(self, v, w):
        assert (v, w) == (0.0, 0.0)


def panel(**over):
    tables = {'A': {'x': 1.0, 'y': 2.0, 'yaw': 0.0}, 'B': {'x': 5.0, 'y': 2.0, 'yaw': 0.0}}
    c = SimpleNamespace(
        ros=FakeRos(), mode='navigation', mode_state='ready', operator_stop=False,
        explorer_on=False, order_trips=server.WantedTrips('gone'), table_done=(None, False),
        track_running=lambda: False, collecting=lambda: False,
        pending_table=None, lost_task=None, battery=None,
        approach=SimpleNamespace(active=False, cancel=lambda: None),
        store=SimpleNamespace(settings={'active_map': 'hall', 'auto_home': True,
                                        'auto_home_level': 20},
                              tables=lambda name: tables if name == 'hall' else {}),
        motion_blockers=lambda: [], at_home=lambda: False, robot_battery=lambda: None,
        home=lambda: {'x': 0.0, 'y': 0.0, 'yaw': 0.0},
        _why_unreachable=lambda report: '; yol dardır')
    c.order_trips.met = True
    for name, value in over.items():
        setattr(c, name, value)
    for name in ('_follow_trips', '_cannot_start_trip', '_start_order_trip', '_trip_end',
                 '_battery_low'):
        setattr(c, name, getattr(Controller, name).__get__(c))
    return c


def want(c, seq, place='A', purpose='pickup', where='hall'):
    c.ros.report['trip'] = {'seq': seq, 'order': 1, 'purpose': purpose, 'place': place,
                            'map': where}


def step(c):
    Controller.follow_orders(c)
    return [a for cmd, a in c.ros.told if cmd == 'trip']


def test_a_trip_is_driven_once_and_its_arrival_told_after_the_approach():
    c = panel()
    step(c)
    want(c, 7)
    for _ in range(5):
        assert step(c) == []
    assert c.ros.goals == [(1.0, 2.0, 'Sifariş #1: A', 'table')] and c.pending_table == 'A'
    c.ros.end('reached')
    assert step(c) == [], 'the camera approach at the place is still to come'
    c.table_done = (c.ros.goal_id, True)
    assert step(c) == [{'seq': 7, 'result': 'arrived', 'why': ''}]
    assert len(step(c)) == 1, 'told again only after a second'
    want(c, 8, 'B', 'dropoff')
    step(c)
    assert c.ros.goals[-1][2] == 'Sifariş #1: B' and c.ros.stops == []


@pytest.mark.parametrize('happens, result', [
    (lambda c: c.ros.end('failed'), 'failed'),
    (lambda c: c.ros.end('canceled'), 'canceled'),
    (lambda c: c.ros.goto(9.0, 9.0, 0.0, 'somewhere else'), 'canceled')])
def test_other_endings_are_told(happens, result):
    c = panel()
    want(c, 7)
    step(c)
    happens(c)
    assert [t['result'] for t in step(c)] == [result]


def test_an_approach_stopped_by_the_operator_is_no_arrival():
    c = panel()
    want(c, 7)
    step(c)
    c.ros.end('reached')
    c.operator_stop = True
    c.table_done = (c.ros.goal_id, False)
    assert step(c)[0]['result'] == 'canceled' and 'STOP' in step(c)[0]['why']


def test_a_trip_that_ends_without_a_word_is_not_waited_for_forever():
    c = panel()
    want(c, 7)
    step(c)
    c.ros.nav = {'active': False}   # Nav2 refused the goal: no result ever comes
    assert step(c) == []
    c.order_trips.trip['quiet'] = time.monotonic() - server.TRIP_SILENT_S - 0.1
    assert step(c)[0]['result'] == 'canceled'
    # Finding its place again on the way is no end.
    c = panel()
    want(c, 7)
    step(c)
    c.ros.nav, c.mode_state = {'active': False}, 'localizing'
    step(c)
    assert c.order_trips.trip['quiet'] is None


def test_a_canceled_order_stops_the_robot_but_not_somebody_elses_trip():
    c = panel()
    want(c, 7)
    step(c)
    c.ros.report['trip'] = None
    step(c)
    assert c.ros.stops == ['all'] and c.order_trips.trip is None
    c = panel()
    want(c, 7)
    step(c)
    c.ros.goto(9.0, 9.0, 0.0, 'the operator')
    c.ros.report['trip'] = None
    step(c)
    assert c.ros.stops == []


def test_a_new_place_on_the_way_does_not_cancel_the_new_goal():
    c = panel()
    want(c, 7, '', 'home', '')
    step(c)
    assert c.ros.goals[-1][3] == 'home'
    want(c, 8, 'B')
    step(c)
    assert c.ros.stops == ['own'] and c.ros.goals[-1][2] == 'Sifariş #1: B'


def test_the_robot_stops_when_the_order_program_dies():
    c = panel()
    want(c, 7)
    step(c)
    c.ros.report = None
    step(c)
    assert c.ros.stops == ['all'] and c.ros.events[-1][0] == 'error'


def test_a_trip_asked_of_the_panel_before_this_one_is_not_driven():
    c = panel(order_trips=server.WantedTrips('gone'))
    want(c, 7)
    assert step(c)[0]['result'] == 'canceled' and c.ros.goals == []


@pytest.mark.parametrize('over, trip, result', [
    ({'operator_stop': True}, {}, 'stopped'),
    ({'mode_state': 'localizing'}, {}, 'refused'),
    ({'mode': 'mapping'}, {}, 'refused'),
    ({'motion_blockers': lambda: ['lidar yoxdur']}, {}, 'refused'),
    ({'track_running': lambda: True}, {}, 'refused'),
    ({'collecting': lambda: True}, {}, 'refused'),
    ({'battery': {'percent': 15, 'plugged': False}}, {}, 'refused'),
    ({'robot_battery': lambda: {'volts': 21.2, 'low': True}}, {}, 'refused'),
    ({}, {'where': 'another'}, 'refused'),
    ({}, {'place': 'gone'}, 'impossible'),
    ({'home': lambda: None}, {'place': '', 'purpose': 'home', 'where': ''}, 'impossible'),
    ({'at_home': lambda: True}, {'place': '', 'purpose': 'home', 'where': ''}, 'arrived')])
def test_it_does_not_set_off(over, trip, result):
    c = panel(**over)
    want(c, 7, **trip)
    assert [t['result'] for t in step(c)] == [result] and c.ros.goals == []


def test_the_operator_s_own_trip_goes_first():
    c = panel()
    c.ros.goto(9.0, 9.0, 0.0, 'the operator')
    want(c, 7)
    assert step(c)[0]['result'] == 'refused' and len(c.ros.goals) == 1


def test_requests_are_checked_and_passed_on():
    c = panel()
    Controller.order_request(c, 'order_new', {'from': 'A', 'to': 'nowhere'})
    assert c.ros.told == [] and c.ros.events[-1][0] == 'error'
    Controller.order_request(c, 'order_new', {'from': 'A', 'to': 'B', 'recipient': ' Əli '})
    assert c.ros.told[-1] == ('submit', {'map': 'hall', 'from': 'A', 'to': 'B',
                                         'recipient': 'Əli', 'note': ''})
    Controller.order_request(c, 'order_code', {'id': 1, 'code': ' 4821 '})
    assert c.ros.told[-1] == ('code', {'id': 1, 'code': '4821'})
    Controller.order_request(c, 'order_taken', {'id': 1})
    Controller.order_request(c, 'order_pause', {})
    assert [t[0] for t in c.ros.told[-2:]] == ['taken', 'pause']


def test_the_robots_own_screen_never_gets_the_code():
    c = panel()
    assert Controller.screen_order(c) is None
    order = {'id': 1, 'stage': 'queued', 'from': 'A', 'to': 'B', 'recipient': 'Əli',
             'note': '', 'code': '4821'}
    c.ros.report['open'] = [order]
    assert Controller.screen_order(c) is None
    order['stage'] = 'handover'
    shown = Controller.screen_order(c)
    assert shown['recipient'] == 'Əli' and '4821' not in str(shown)
