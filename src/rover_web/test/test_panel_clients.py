"""Who may use the panel, and that one lost phone holds up nobody else."""
import asyncio
import collections
import contextlib
import json
from types import SimpleNamespace

from aiohttp.test_utils import TestClient, TestServer
import pytest

server = pytest.importorskip('rover_web.server')

KEY = 'the-key'


class Panel:
    """A Controller with nothing behind it but the web app."""

    def __init__(self):
        log = SimpleNamespace(info=print, warning=print, error=print)
        self.store = SimpleNamespace(settings={'access_key': KEY})
        self.ros = SimpleNamespace(get_logger=lambda: log, journal=None,
                                   event=lambda level, text: None)
        self.clients, self.port, self.joy_time, self.saved = {}, 8080, 0.0, []
        self.robot = {}

    def state(self):
        return {'t': 'state'}

    def drop_client(self, ws):
        self.clients.pop(ws, None)

    def robot_info(self, robot, errors=()):
        return {'profile': robot}

    def update_robot(self, data, save, apply):
        self.saved.append(data)
        return {}


def ask(panel, *requests):
    """Send (method, path, headers) to the panel from this machine; the status codes."""
    async def run():
        codes = []
        async with TestClient(TestServer(server.build_app(panel))) as client:
            for method, path, headers in requests:
                body = {'data': json.dumps({'profile': {}})} if method == 'POST' else {}
                async with client.request(method, path, headers=headers,
                                          allow_redirects=False, **body) as resp:
                    codes.append(resp.status)
        return codes
    return asyncio.run(run())


def test_the_robots_own_screen_needs_no_key():
    hosts = ('localhost:8080', '127.0.0.1:8080', '[::1]:8080', 'LOCALHOST')
    assert ask(Panel(), *[('GET', '/api/robot', {'Host': h}) for h in hosts]) == [200] * 4


def test_a_site_whose_name_points_here_does():
    evil = {'Host': 'evil.example:8080'}
    cookie = {**evil, 'Cookie': f'{server.COOKIE}={KEY}'}
    assert ask(Panel(), ('GET', '/api/robot', evil), ('GET', '/qr.json', evil),
               ('GET', '/ws', {**evil, 'Origin': 'http://evil.example:8080'}),
               ('GET', '/api/robot', cookie)) == [401, 401, 401, 200]


def test_another_sites_page_cannot_change_the_robot():
    here = {'Host': 'localhost:8080'}
    panel = Panel()
    assert ask(panel, *[('POST', '/api/robot', {**here, 'Origin': o})
                        for o in ('https://evil.example', 'null')]) == [403, 403]
    assert panel.saved == []
    assert ask(panel, ('POST', '/api/robot', {**here, 'Origin': 'http://localhost:8080'}),
               ('POST', '/api/robot', here)) == [200, 200]   # the panel; a script
    assert len(panel.saved) == 2


def test_the_platform_turned_round_is_shown_first_and_saved_as_any_change():
    profile = server.robot_profile
    panel = Panel()
    panel.robot = profile.validate({'drive': {'type': 'diff2', 'center_x': 0.17},
                                    'camera': {'x': -0.246, 'yaw': 180.0}})[0]
    panel.robot_running = panel.robot
    panel.robot_info = lambda robot, errors=(): server.Controller.robot_info(panel, robot, errors)
    panel.remounted = lambda how: server.Controller.remounted(panel, how)

    async def run():
        async with TestClient(TestServer(server.build_app(panel))) as client:
            async def post(body):
                async with client.post('/api/robot', data=json.dumps(body),
                                       headers={'Host': 'localhost:8080'}) as resp:
                    return resp.status, await resp.json() if resp.status == 200 else None
            return [await post({'remount': how})
                    for how in ('platform', 'motors', 'axle', 'up', [])]
    (_, platform), (_, motors), (_, axle), *wrong = asyncio.run(run())
    assert panel.saved == []          # only shown
    assert platform['profile'] == profile.remounted(panel.robot, motors=True, axle=True)
    assert platform['derived']['reverse_drive'] is False
    assert platform['profile']['drive']['center_x'] == 0.17
    assert motors['profile'] == profile.turned_round(panel.robot)
    assert axle['profile']['camera'] == panel.robot['camera']
    assert axle['profile']['drive']['center_x'] == -0.17
    assert [status for status, _ in wrong] == [400, 400]


class Phone:
    """A panel's WebSocket: `gone` takes nothing any more, as out of the Wi-Fi's reach."""

    def __init__(self, gone=False):
        self.gone, self.got, self.aborted = gone, [], False

    async def send_str(self, text):
        if self.gone:
            await asyncio.sleep(3600)
        self.got.append(json.loads(text))

    def abort(self):
        self.aborted = True


def controller(phones):
    c = server.Controller.__new__(server.Controller)
    c.clients, c.sending, c.unsent = {p: p for p in phones}, {}, {}
    c.state = lambda: {'t': 'state'}
    c.ros = SimpleNamespace(events=collections.deque(), lock=contextlib.nullcontext())
    return c


def test_a_lost_phone_holds_up_nobody_and_is_cut_off(monkeypatch):
    monkeypatch.setattr(server, 'SEND_TIMEOUT_S', 1.0)
    here, gone = Phone(), Phone(gone=True)
    c = controller([gone, here])

    async def run():
        loop = asyncio.create_task(c.broadcast_loop())
        await asyncio.sleep(0.7)
        seen = len(here.got)
        assert seen >= 2 and not gone.aborted
        await asyncio.sleep(0.9)
        assert len(here.got) > seen
        loop.cancel()

    asyncio.run(run())
    assert gone.aborted and list(c.clients) == [here] and gone not in c.sending


def test_a_slow_phone_misses_states_but_no_event():
    slow = Phone(gone=True)
    c = controller([slow])

    async def run():
        loop = asyncio.create_task(c.broadcast_loop())
        await asyncio.sleep(0.3)
        c.ros.events.append(('error', 'Təkər ilişdi'))
        await asyncio.sleep(0.5)
        c.ros.events.append(('info', 'Davam edir'))
        await asyncio.sleep(0.3)
        slow.gone = False
        c.sending[slow].cancel()   # what it was stuck on
        await asyncio.sleep(0.5)
        loop.cancel()

    asyncio.run(run())
    assert [m['text'] for m in slow.got if m['t'] == 'event'] == ['Təkər ilişdi', 'Davam edir']


def test_a_map_is_not_saved_over_another():
    said = []
    c = server.Controller.__new__(server.Controller)
    c.mode = 'mapping'
    c.store = SimpleNamespace(list_maps=lambda: ['hall'])
    c.ros = SimpleNamespace(event=lambda level, text: said.append((level, text)),
                            map_msg=object(),
                            robot_pose=lambda: pytest.fail('it went on'))
    assert asyncio.run(c.save_map('hall', activate=True)) is False
    assert said[0][0] == 'error' and 'hall' in said[0][1]


def test_the_operator_is_told_how_far_the_camera_is_off():
    mount = {'height': 0.277, 'profile_height': 0.205, 'roll_deg': 0.4, 'pitch_deg': -0.3}
    text = server.camera_mount_text(mount)
    assert '27.7 sm' in text and '20.5 sm' in text and 'əyilib' not in text
    assert '4° də əyilib' in server.camera_mount_text({**mount, 'pitch_deg': -4.2})
