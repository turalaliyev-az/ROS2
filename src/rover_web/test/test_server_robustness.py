import asyncio
import json
import os

import pytest

server = pytest.importorskip('rover_web.server')


def test_to_json_turns_bad_numbers_into_null():
    text = server.to_json({'velocity': [float('nan'), 0.5], 'pose': {'x': float('inf')},
                           'ok': 1.25, 'name': 'T1'})
    assert json.loads(text) == {'velocity': [None, 0.5], 'pose': {'x': None},
                                'ok': 1.25, 'name': 'T1'}
    assert 'NaN' not in text and 'Infinity' not in text


class Recorder:
    """Stands in for the ROS logger."""

    def __init__(self):
        self.errors = []

    def error(self, text):
        self.errors.append(text)


def test_supervised_loop_restarts_after_an_exception():
    calls = []
    log = Recorder()

    async def flaky_loop():
        calls.append(len(calls))
        if len(calls) < 3:
            raise RuntimeError('boom')
        await asyncio.sleep(10)  # the healthy loop runs on

    async def run():
        task = asyncio.create_task(server.supervised('flaky', flaky_loop, log))
        await asyncio.sleep(2.5)
        assert not task.done()
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task

    asyncio.run(run())
    assert len(calls) == 3
    assert len(log.errors) == 2
    assert 'flaky failed, restarting it' in log.errors[0] and 'boom' in log.errors[0]


class FakeRos:
    def __init__(self):
        self.events = []

    def cancel_everything(self):
        pass

    def event(self, level, text):
        self.events.append((level, text))


def test_navigation_restarts_itself_a_few_times_then_asks_the_operator():
    ctrl = object.__new__(server.Controller)
    ctrl.ros, ctrl.mode, ctrl.mode_state, ctrl.auto_restarts = FakeRos(), 'navigation', 'ready', []
    restarts = []

    async def set_mode(mode):
        restarts.append(mode)
        ctrl.mode_state = 'ready'
    ctrl.set_mode = set_mode

    async def crash_times(n):
        for _ in range(n):
            await ctrl._mode_process_died()
    asyncio.run(crash_times(server.Controller.AUTO_RESTARTS + 1))
    assert restarts == ['navigation'] * server.Controller.AUTO_RESTARTS
    assert ctrl.mode_state == 'error'
    assert ctrl.ros.events[-1][0] == 'error'


def test_mapping_is_not_restarted_automatically():
    ctrl = object.__new__(server.Controller)
    ctrl.ros, ctrl.mode, ctrl.mode_state, ctrl.auto_restarts = FakeRos(), 'mapping', 'ready', []

    async def set_mode(mode):
        raise AssertionError('mapping restarted: the map being drawn would be lost')
    ctrl.set_mode = set_mode
    asyncio.run(ctrl._mode_process_died())
    assert ctrl.mode_state == 'error'


def test_index_names_the_panel_files_by_version(tmp_path):
    # A phone must never run an old app.js under a new index.html (2026-12-18:
    # the new direction buttons did nothing).
    (tmp_path / 'index.html').write_text(
        '<link rel="stylesheet" href="/static/style.css">\n'
        '<script src="/static/app.js"></script>\n<img src="/static/gone.png">\n')
    (tmp_path / 'style.css').write_text('a {}')
    (tmp_path / 'app.js').write_text('let a;')
    os.utime(tmp_path / 'app.js', (1797590000, 1797590000))
    html = server.index_html(str(tmp_path))
    assert 'src="/static/app.js?v=1797590000"' in html
    assert 'href="/static/style.css?v=' in html
    assert 'src="/static/gone.png"' in html   # no such file: left as it is
