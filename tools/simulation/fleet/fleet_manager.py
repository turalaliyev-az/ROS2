"""
Fleet dispatcher and fleet panel for several rovers.

Talks to each robot's own web server over its websocket, exactly as the phone
does (so it works the same with real robots on Wi-Fi). Orders go to the nearest
free robot; a robot that delivered serves for a moment, then returns to its
parking spot; a robot with a low battery goes charging; a robot that breaks
down has its order handed to another. The panel (http://localhost:8095) shows
it all live. With --demo it also places orders and causes a breakdown itself.
usage: fleet_manager.py [--demo]
"""
import asyncio
import io
import json
import math
import os
import signal
import subprocess
import sys
import time

from aiohttp import web, WSMsgType
import numpy as np
from PIL import Image
import websockets
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
DEMO = '--demo' in sys.argv
ROBOTS = json.load(open(os.path.join(HERE, 'robots.json')))
COLORS = {'R1': '#0f7b6c', 'R2': '#6a4fd6', 'R3': '#c2571f'}
TABLES = yaml.safe_load(open('/home/tural/.rover/tables/Texnopark.yaml'))
SERVE_S = 6.0          # at the table while the guests take their order
LOW_BATTERY = 20       # % : go charging after the current job
CHARGED = 80           # % : back in service
T0 = time.monotonic()


def now():
    return round(time.monotonic() - T0, 1)


class Robot:
    def __init__(self, rid, cfg):
        self.id, self.cfg = rid, cfg
        self.state = None
        self.seen = 0.0
        self.online = False
        self.status = 'hazırlanır'     # hazırlanır, boş, yolda, xidmət, qayıdır, şarja gedir, şarjda, nasaz
        self.order = None
        self.until = 0.0
        self.ws = None
        self.queue = []                # events not handled yet
        self.distance = 0.0
        self.last_pos = None

    @property
    def pose(self):
        return (self.state or {}).get('pose')

    def healthy(self):
        s = self.state
        return (self.online and s is not None and time.monotonic() - self.seen < 3.0
                and s['mode_state'] == 'ready' and s['sensors']['esp32'] and s['sensors']['lidar'])

    def battery(self):
        b = (self.state or {}).get('battery') or {}
        return b.get('percent', 100), b.get('plugged', False)


class Fleet:
    def __init__(self):
        self.robots = {rid: Robot(rid, cfg) for rid, cfg in ROBOTS.items()}
        self.orders = []
        self.events = []
        self.clients = set()
        self.next_id = 1

    def log(self, text, level='info'):
        self.events.append({'t': now(), 'level': level, 'text': text})
        print(f'{now():7.1f}  {text}', flush=True)

    # ---------------- robots ----------------

    async def link(self, r):
        """Keep a websocket open to one robot's web server; collect its state and events."""
        while True:
            try:
                async with websockets.connect(f'ws://127.0.0.1:{r.cfg["port"]}/ws', max_size=None,
                                              open_timeout=3) as ws:
                    r.ws, r.online = ws, True
                    async for raw in ws:
                        msg = json.loads(raw)
                        if msg['t'] == 'state':
                            r.state, r.seen = msg, time.monotonic()
                            p = msg.get('pose')
                            if p and r.last_pos:
                                r.distance += math.hypot(p['x'] - r.last_pos[0], p['y'] - r.last_pos[1])
                            if p:
                                r.last_pos = (p['x'], p['y'])
                        else:
                            r.queue.append((msg['level'], msg['text']))
            except (OSError, websockets.WebSocketException, asyncio.TimeoutError):
                pass
            r.ws, r.online = None, False
            await asyncio.sleep(1.0)

    async def send(self, r, cmd, **args):
        if r.ws is not None:
            try:
                await r.ws.send(json.dumps({'cmd': cmd, **args}))
                return True
            except websockets.WebSocketException:
                pass
        return False

    # ---------------- orders ----------------

    def add_order(self, table):
        o = {'id': self.next_id, 'table': table, 'state': 'gözləyir', 'robot': None,
             't': now(), 'done': None, 'tries': 0}
        self.next_id += 1
        self.orders.append(o)
        self.log(f'Yeni sifariş #{o["id"]}: {table}')
        return o

    def busy_tables(self):
        return {o['table'] for o in self.orders if o['state'] == 'yolda'}

    async def assign(self):
        free = [r for r in self.robots.values() if r.healthy() and r.status in ('boş', 'qayıdır')
                and r.battery()[0] > LOW_BATTERY]
        for o in [o for o in self.orders if o['state'] in ('gözləyir', 'yenidən')]:
            if not free:
                return
            if o['table'] in self.busy_tables():
                continue  # one robot at a table at a time: both would stop on the same spot
            t = TABLES[o['table']]
            r = min(free, key=lambda r: math.hypot(r.pose['x'] - t['x'], r.pose['y'] - t['y']))
            if await self.send(r, 'goto_table', name=o['table']):
                free.remove(r)
                r.status, r.order = 'yolda', o
                o['state'], o['robot'] = 'yolda', r.id
                o['tries'] += 1
                d = math.hypot(r.pose['x'] - t['x'], r.pose['y'] - t['y'])
                self.log(f'Sifariş #{o["id"]} ({o["table"]}) → {r.id} (ən yaxın boş robot, {d:.1f} m)')

    async def follow(self, r):
        """Move one robot through its job from what its web server reports."""
        events, r.queue = r.queue, []
        # breakdowns first
        if r.status != 'hazırlanır' and r.status != 'nasaz' and not r.healthy():
            o = r.order
            r.status, r.order = 'nasaz', None
            self.log(f'{r.id} nasazdır (sensorlar və ya əlaqə itdi)', 'error')
            await self.send(r, 'stop')
            if o is not None:
                o['state'], o['robot'] = 'yenidən', None
                self.log(f'Sifariş #{o["id"]} ({o["table"]}) başqa robota veriləcək', 'warn')
            return
        if r.status == 'hazırlanır' and r.healthy() and r.state.get('loc_confirmed'):
            r.status = 'boş'
            self.log(f'{r.id} hazırdır, yerini tapdı')
        if r.status == 'nasaz' and r.healthy():
            r.status = 'qayıdır'
            self.log(f'{r.id} yenidən işləyir, parkinqə qayıdır')
            await self.send(r, 'home_go')
        for level, text in events:
            if r.status == 'yolda' and text.startswith('Çatdı'):
                o = r.order
                t = TABLES[o['table']]
                gap = (math.hypot(r.pose['x'] - t['x'], r.pose['y'] - t['y'])
                       if r.pose else float('inf'))
                if gap > 1.0:
                    # never take a robot's word for a delivery it isn't standing at
                    o['state'], o['robot'] = 'yenidən', None
                    r.order, r.status = None, 'qayıdır'
                    self.log(f'{r.id} "çatdı" dedi, amma masadan {gap:.1f} m aralıdır: '
                             f'sifariş #{o["id"]} yenidən növbəyə', 'error')
                    await self.send(r, 'home_go')
                    continue
                o['state'], o['done'] = 'çatdırıldı', now()
                r.status, r.until = 'xidmət', time.monotonic() + SERVE_S
                self.log(f'{r.id} sifariş #{o["id"]} ({o["table"]}) çatdırdı, {o["done"] - o["t"]:.0f} s')
            elif r.status == 'yolda' and level == 'error':
                o = r.order
                o['state'], o['robot'] = 'yenidən', None
                r.order = None
                r.status = 'qayıdır'
                self.log(f'{r.id}: {text}; sifariş #{o["id"]} yenidən növbəyə', 'warn')
                await self.send(r, 'home_go')
            elif r.status in ('qayıdır', 'şarja gedir') and 'evə çatdı' in text:
                if r.status == 'şarja gedir':
                    r.status = 'şarjda'
                    self.log(f'{r.id} şarja qoşuldu')
                else:
                    r.status = 'boş'
        if r.status == 'xidmət' and time.monotonic() > r.until:
            r.order = None
            pct, plugged = r.battery()
            if pct <= LOW_BATTERY and not plugged:
                r.status = 'şarja gedir'
                self.log(f'{r.id} batareyası {pct}%: işi bitirdi, şarja gedir', 'warn')
            else:
                r.status = 'qayıdır'
            await self.send(r, 'home_go')
        if r.status == 'şarjda' and r.battery()[0] >= CHARGED:
            r.status = 'boş'
            set_battery(r.id, r.battery()[0], charging=False)
            self.log(f'{r.id} doldu ({r.battery()[0]}%), yenidən xidmətdə')

    async def run(self):
        for r in self.robots.values():
            asyncio.create_task(self.link(r))
        asyncio.create_task(self.broadcast())
        asyncio.create_task(self.charger())
        if DEMO:
            asyncio.create_task(self.demo())
        while True:
            for r in self.robots.values():
                await self.follow(r)
            await self.assign()
            await asyncio.sleep(0.25)

    async def charger(self):
        """Simulated charging: robots plugged in gain 2 % every second."""
        while True:
            await asyncio.sleep(1.0)
            for r in self.robots.values():
                if r.status == 'şarjda':
                    set_battery(r.id, min(100, r.battery()[0] + 2), charging=True)

    # ---------------- the scripted demonstration ----------------

    async def demo(self):
        while not all(r.status == 'boş' for r in self.robots.values()):
            await asyncio.sleep(0.5)
        self.log('Bütün robotlar hazırdır: nümayiş başlayır')
        await asyncio.sleep(3)
        for t in ('Masa 1', 'Masa 2', 'Masa 3'):
            self.add_order(t)
        await self.wait(lambda: all(o['state'] == 'çatdırıldı' for o in self.orders), 300)
        await asyncio.sleep(4)
        set_battery('R2', 15, charging=False)
        self.log('R2-nin batareyası 15%-ə düşdü (simulyasiya)', 'warn')
        await asyncio.sleep(2)
        for t in ('Masa 3', 'Masa 1'):
            self.add_order(t)
        # a breakdown while delivering: R3 if it got an order, else whoever did
        await self.wait(lambda: any(r.status == 'yolda' for r in self.robots.values()), 60)
        await asyncio.sleep(9)
        victim = next((r for r in self.robots.values() if r.status == 'yolda' and r.id == 'R3'),
                      next((r for r in self.robots.values() if r.status == 'yolda'), None))
        if victim:
            self.log(f'{victim.id}: təkər mühərriki sıradan çıxır (simulyasiya)', 'error')
            break_robot(victim.id)
        await self.wait(lambda: all(o['state'] == 'çatdırıldı' for o in self.orders), 400)
        await asyncio.sleep(3)
        self.add_order('Masa 2')
        await self.wait(lambda: all(o['state'] == 'çatdırıldı' for o in self.orders), 300)
        await self.wait(lambda: all(r.status in ('boş', 'şarjda', 'nasaz') for r in self.robots.values()), 200)
        self.log('Nümayiş bitdi: bütün sifarişlər çatdırıldı')
        summary = {'orders': self.orders, 'events': self.events,
                   'robots': {r.id: {'status': r.status, 'distance_m': round(r.distance, 1)}
                              for r in self.robots.values()}}
        json.dump(summary, open(os.path.join(HERE, 'logs', 'fleet_summary.json'), 'w'),
                  ensure_ascii=False, indent=1)

    async def wait(self, cond, timeout):
        t = time.monotonic()
        while time.monotonic() - t < timeout and not cond():
            await asyncio.sleep(0.5)

    # ---------------- panel ----------------

    def snapshot(self):
        return {
            't': now(),
            'robots': [{'id': r.id, 'color': COLORS[r.id], 'status': r.status, 'online': r.online,
                        'pose': r.pose, 'battery': r.battery()[0],
                        'charging': r.status == 'şarjda',
                        'order': r.order['table'] if r.order else None,
                        'nav': (r.state or {}).get('nav', {}).get('text', '')
                        if (r.state or {}).get('nav', {}).get('active') else '',
                        'park': {'x': r.cfg['x'], 'y': r.cfg['y']},
                        'distance': round(r.distance, 1)} for r in self.robots.values()],
            'orders': self.orders[-12:],
            'events': self.events[-14:],
        }

    async def broadcast(self):
        while True:
            await asyncio.sleep(0.2)
            text = json.dumps(self.snapshot(), ensure_ascii=False)
            for ws in list(self.clients):
                try:
                    await ws.send_str(text)
                except (ConnectionResetError, RuntimeError):
                    self.clients.discard(ws)


def set_battery(rid, pct, charging):
    d = os.path.join(HERE, rid, 'battery')
    open(os.path.join(d, 'capacity'), 'w').write(f'{int(pct)}\n')
    open(os.path.join(d, 'status'), 'w').write('Charging\n' if charging else 'Discharging\n')


def break_robot(rid):
    """Stop one robot's simulated drive and lidar: as if its motor board died."""
    home = f'ROVER_HOME={os.path.join(HERE, rid, "home")}'.encode()
    out = subprocess.run(['pgrep', '-f', 'loopback_simulator'], capture_output=True, text=True)
    for pid in out.stdout.split():
        try:
            with open(f'/proc/{pid}/environ', 'rb') as f:
                if home in f.read().split(b'\0'):
                    os.kill(int(pid), signal.SIGKILL)
        except OSError:
            pass


def map_meta():
    meta = yaml.safe_load(open('/home/tural/.rover/maps/Texnopark.yaml'))
    grid = np.array(Image.open('/home/tural/.rover/maps/Texnopark.pgm'))
    res, (ox, oy) = meta['resolution'], meta['origin'][:2]
    h = grid.shape[0]
    xs = [t['x'] for t in TABLES.values()] + [r['x'] for r in ROBOTS.values()]
    ys = [t['y'] for t in TABLES.values()] + [r['y'] for r in ROBOTS.values()]
    x0, x1, y0, y1 = min(xs) - 4, max(xs) + 4, min(ys) - 4, max(ys) + 4
    c0, c1 = int((x0 - ox) / res), int((x1 - ox) / res)
    r0, r1 = h - int((y1 - oy) / res), h - int((y0 - oy) / res)
    crop = grid[r0:r1, c0:c1]
    buf = io.BytesIO()
    Image.fromarray(crop).save(buf, format='PNG')
    return buf.getvalue(), {'ox': ox + c0 * res, 'oy': oy + (h - r1) * res,
                            'w_m': crop.shape[1] * res, 'h_m': crop.shape[0] * res,
                            'tables': TABLES}


async def main():
    fleet = Fleet()
    png, meta = map_meta()
    page = open(os.path.join(HERE, 'fleet.html'), encoding='utf-8').read()

    async def index(_r):
        return web.Response(text=page, content_type='text/html')

    async def map_png(_r):
        return web.Response(body=png, content_type='image/png')

    async def map_json(_r):
        return web.json_response(meta)

    async def ws_handler(request):
        ws = web.WebSocketResponse(heartbeat=10)
        await ws.prepare(request)
        fleet.clients.add(ws)
        async for msg in ws:
            if msg.type == WSMsgType.TEXT:
                cmd = json.loads(msg.data)
                if cmd.get('cmd') == 'order' and cmd.get('table') in TABLES:
                    fleet.add_order(cmd['table'])
        fleet.clients.discard(ws)
        return ws

    app = web.Application()
    app.router.add_get('/', index)
    app.router.add_get('/map.png', map_png)
    app.router.add_get('/map.json', map_json)
    app.router.add_get('/ws', ws_handler)
    runner = web.AppRunner(app)
    await runner.setup()
    await web.TCPSite(runner, '0.0.0.0', 8095).start()
    fleet.log('Flot paneli: http://localhost:8095')
    await fleet.run()


asyncio.run(main())
