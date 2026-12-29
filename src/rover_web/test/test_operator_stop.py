"""The panel's STOP holds the robot until "Davam et"; "forward" is always the camera's side."""
import asyncio
import contextlib
import time
from types import SimpleNamespace

import pytest

server = pytest.importorskip('rover_web.server')
Controller = server.Controller


class FakeRos:
    def __init__(self):
        self.events, self.drives, self.held = [], [], []
        self.lock = contextlib.nullcontext()
        self.journal = None
        self.cancels = 0
        self.navigating = False

    def event(self, level, text):
        self.events.append((level, text))

    def drive(self, v, w):
        self.drives.append((v, w))

    def cancel_everything(self, end_mission=True):
        self.cancels += 1

    def cancel(self):
        self.cancels += 1

    def nav_active(self):
        return self.navigating

    def set_operator_stop(self, held):
        self.held.append(held)


def panel(ros=None, blockers=()):
    ros = ros or FakeRos()
    store = SimpleNamespace(settings={'active_map': 'm', 'manual_speed': 0.15})

    def store_set(key, value):
        store.settings[key] = value
        c.saved_settings += 1
    store.set = store_set
    c = SimpleNamespace(
        ros=ros, store=store, saved_settings=0,
        approach=SimpleNamespace(cancel=lambda: None), mode_state='ready', mode='navigation',
        driving=False,
        operator_stop=False, _stop_said=0.0, joy=(0.0, 0.0), joy_time=0.0, explorer_on=False,
        track_stops=[])
    c._stop_track = c.track_stops.append
    c.motion_blockers = lambda need_localization=None: (
        [server.readiness.OPERATOR_STOP] if c.operator_stop else []) + list(blockers)
    return c


def run(c, **cmd):
    asyncio.run(Controller.handle(c, cmd))


def test_stop_holds_until_resume_and_a_fresh_joystick_drives_at_once():
    c = panel()
    run(c, cmd='joy', x=0.0, y=0.8)
    assert c.joy == (0.0, 0.8)
    run(c, cmd='stop')
    assert c.operator_stop and c.ros.held == [True]
    assert c.joy == (0.0, 0.0) and c.joy_time == 0.0 and c.ros.drives == [(0.0, 0.0)] * 3
    # While held the joystick does nothing (and is told so, not on every message).
    for _ in range(5):
        run(c, cmd='joy', x=0.0, y=0.8)
    assert c.joy == (0.0, 0.0)
    assert sum('Davam et' in t for _, t in c.ros.events) == 2   # the STOP itself, one reminder
    run(c, cmd='resume')
    assert not c.operator_stop and c.ros.held == [True, False]
    run(c, cmd='joy', x=0.0, y=0.5)
    assert c.joy == (0.0, 0.5) and time.monotonic() - c.joy_time < 1.0


def test_goals_are_refused_while_stopped():
    c = panel()
    run(c, cmd='stop')
    run(c, cmd='relocalize')
    assert c.ros.events[-1][0] == 'error' and 'STOP' in c.ros.events[-1][1]


def test_resume_never_releases_what_the_guard_holds():
    # Resume only lifts the operator's own STOP: the obstacle checks are
    # motion_guard's and do not go through the panel at all.
    c = panel()
    run(c, cmd='resume')   # nothing held: nothing sent, nothing said
    assert c.ros.held == [] and c.ros.events == []


def test_cancel_ends_the_mission_without_holding_the_robot():
    c = panel()
    c.ros.navigating = True
    run(c, cmd='cancel')
    assert not c.operator_stop and c.ros.held == [] and c.ros.cancels == 1
    assert c.ros.drives == [(0.0, 0.0)] * 3


def test_an_old_pages_forward_switch_changes_nothing_and_says_where_it_went():
    # The joystick-only flip of 2026-12-18 fought the robot profile's front.
    c = panel()
    run(c, cmd='orientation', reversed=True)
    assert c.saved_settings == 0 and c.ros.drives == []
    assert c.ros.events[-1][0] == 'warn' and 'Ayarlar → Robot → Kamera' in c.ros.events[-1][1]


def drive_once(c, joy):
    """One pass of the joystick loop: what it sends for a fresh joystick position."""
    c.joy, c.joy_time, c.driving = joy, time.monotonic(), False
    c.speed_range = lambda low: (low, 1.0)

    async def one():
        task = asyncio.create_task(Controller.joystick_loop(c))
        await asyncio.sleep(0.02)
        task.cancel()
    asyncio.run(one())
    return c.ros.drives[-1]


def test_forward_drives_forward_and_left_turns_left():
    # The panel never flips: motor_bridge turns the drive round when the
    # robot profile has the camera on its back.
    c = panel()
    v, w = drive_once(c, (0.5, 1.0))    # stick up and to the right
    assert v > 0 and w < 0
    v, w = drive_once(c, (-0.5, -1.0))  # down and to the left
    assert v < 0 and w > 0


def test_the_retired_forward_switch_is_dropped_from_the_settings(tmp_path, monkeypatch):
    store_module = pytest.importorskip('rover_web.store')
    monkeypatch.setattr(store_module, 'ROOT', tmp_path)
    (tmp_path / 'settings.yaml').write_text('manual_reversed: true\nmanual_speed: 0.2\n')
    store = store_module.Store()
    assert 'manual_reversed' not in store.settings and store.settings['manual_speed'] == 0.2
    assert 'manual_reversed' not in (tmp_path / 'settings.yaml').read_text()


def test_a_taught_way_ends_with_the_same_commands():
    c = panel()
    run(c, cmd='joy', x=0.0, y=0.02)   # a finger resting on the page
    assert c.track_stops == []
    run(c, cmd='joy', x=0.0, y=0.5)
    run(c, cmd='stop')
    run(c, cmd='cancel')
    assert c.track_stops == ['manual idarə', 'STOP basıldı', 'operator başqa əmr verdi']
