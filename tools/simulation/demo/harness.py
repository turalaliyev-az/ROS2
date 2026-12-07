"""
End-to-end scenarios on the simulated robot, driven like the phone drives it.

Commands go to the real web server over its websocket; Nav2, AMCL, the
collision monitor and the web server are the real software. Simulated: the
hardware (nav2_loopback_sim) and the camera's people detector (this script
publishes exactly the topics rover_perception's detector publishes, built
with its own geometry functions, for people within the camera's view).

Ground truth: the simulator's map->odom is the start pose, so the robot's true
pose is start * (odom -> base_footprint). Everything is recorded for replay.
usage: harness.py OUT_DIR
"""
import asyncio
import json
import math
import os
import subprocess
import sys
import threading
import time
import urllib.request

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.msg import CollisionMonitorState
from nav_msgs.msg import Path
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rover_bringup import profile as robot_profile
from rover_perception.detector import make_cloud
from rover_perception.geometry import clearing_ring, person_disks, person_rings
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
import websockets

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = sys.argv[1]
START = (17.366, 16.888, 2.2214)          # the saved home pose: the robot starts there
BOX = (14.7, 19.54, 0.8)                  # in the world, not on the robot's map
CAMERA_X, CAMERA_HALF_FOV, CAMERA_RANGE = 0.246, math.radians(43.5), 6.0
PERSON_SEEN_AGE, PERSON_MEMORY = 1.0, 3.0  # the detector's person_max_age / memory_age
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)

PROFILE = robot_profile.load()
GEO = robot_profile.derive(PROFILE)
PAD = PROFILE['safety']['padding']
# the robot's physical outline (the footprint without the safety padding)
BODY = [(x - math.copysign(PAD, x), y - math.copysign(PAD, y)) for x, y in GEO['footprint']]


def compose(a, b):
    x, y, t = a
    return (x + math.cos(t) * b[0] - math.sin(t) * b[1],
            y + math.sin(t) * b[0] + math.cos(t) * b[1], t + b[2])


def inverse(a):
    x, y, t = a
    return (-math.cos(t) * x - math.sin(t) * y, math.sin(t) * x - math.cos(t) * y, -t)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def body_polygon(pose):
    return [compose(pose, (x, y, 0.0))[:2] for x, y in BODY]


def seg_dist(p, a, b):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    t = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / (dx * dx + dy * dy or 1)))
    return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)


def inside(p, poly):
    c = False
    for i in range(len(poly)):
        (x1, y1), (x2, y2) = poly[i], poly[i - 1]
        if (y1 > p[1]) != (y2 > p[1]) and p[0] < (x2 - x1) * (p[1] - y1) / (y2 - y1) + x1:
            c = not c
    return c


def point_to_body(p, pose):
    """Gap between a point and the robot's body (negative: inside it)."""
    poly = body_polygon(pose)
    d = min(seg_dist(p, poly[i], poly[i - 1]) for i in range(len(poly)))
    return -d if inside(p, poly) else d


def segments_cross(a, b, c, d):
    def side(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    return (side(a, b, c) * side(a, b, d) < 0) and (side(c, d, a) * side(c, d, b) < 0)


def box_to_body(pose):
    """Gap between the unmapped box and the robot's body (0 when they touch)."""
    x, y, s = BOX
    h = s / 2
    box = [(x - h, y - h), (x + h, y - h), (x + h, y + h), (x - h, y + h)]
    body = body_polygon(pose)
    edges_a = [(box[i], box[i - 1]) for i in range(4)]
    edges_b = [(body[i], body[i - 1]) for i in range(4)]
    if any(inside(v, body) for v in box) or any(inside(v, box) for v in body) or             any(segments_cross(a, b, c, d) for a, b in edges_a for c, d in edges_b):
        return 0.0
    return min(min(min(seg_dist(v, a, b) for a, b in edges_b) for v in box),
               min(min(seg_dist(v, a, b) for a, b in edges_a) for v in body))


class Sim(Node):
    """Ground truth, the simulated detector, and what Nav2 does, recorded."""

    def __init__(self):
        super().__init__('demo_harness')
        self.lock = threading.Lock()
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.people = {}          # id -> (x, y) in the true map
        self.seen = {}            # id -> monotonic time last in the camera's view
        self.perception_on = True
        self.destination = None
        self.cmd = (0.0, 0.0)
        self.monitor = (0, '')
        self.monitor_log = []
        self.plan = None
        self.plan_time = 0.0
        self.truth = None
        self.truth_hist = []      # (t, x, y, yaw)
        self.rings = self.create_publisher(PointCloud2, 'perception/people_cloud', 10)
        self.disks = self.create_publisher(PointCloud2, 'perception/people_obstacles', 10)
        self.clear = self.create_publisher(PointCloud2, 'perception/people_clearing', 10)
        self.objects = self.create_publisher(String, 'perception/objects', 10)
        self.status = self.create_publisher(String, 'perception/status', LATCHED)
        # What motor_bridge publishes when the motor board stops a stalled wheel.
        self.fault_pub = self.create_publisher(String, 'drive/fault', LATCHED)
        self.status.publish(String(data='ok'))
        self.ring = clearing_ring(6.0, 0.05, 0.5)
        self.create_subscription(Twist, 'cmd_vel', self._on_cmd, 10)
        self.create_subscription(CollisionMonitorState, 'collision_monitor_state',
                                 self._on_monitor, 10)
        self.create_subscription(Path, 'plan', self._on_plan, 10)
        self.create_subscription(PoseStamped, 'perception/destination', self._on_dest, LATCHED)
        self.create_timer(0.1, self._perceive)
        self.create_timer(0.05, self._track)

    def _on_cmd(self, m):
        self.cmd = (m.linear.x, m.angular.z)

    def stall(self, wheel):
        """The motor board's STALL on one wheel, as motor_bridge reports it."""
        self.fault_pub.publish(String(data=json.dumps({
            'wheel': wheel, 'kind': 'stall', 'source': 'firmware', 'target': 0.2,
            'measured': 0.0, 'pwm': 850, 'time': time.time()})))

    def stall_clear(self):
        """The fault clears once the commands are zero and the wheels still."""
        self.fault_pub.publish(String(data=''))

    def _on_monitor(self, m):
        self.monitor = (m.action_type, m.polygon_name)
        self.monitor_log.append((time.monotonic(), m.action_type, m.polygon_name))

    def _on_plan(self, m):
        pts, last = [], None
        for p in m.poses:
            q = (p.pose.position.x, p.pose.position.y)
            if last is None or math.hypot(q[0] - last[0], q[1] - last[1]) >= 0.2:
                pts.append(q)
                last = q
        if m.poses:
            pts.append((m.poses[-1].pose.position.x, m.poses[-1].pose.position.y))
        with self.lock:
            self.plan, self.plan_time = pts, time.monotonic()

    def _on_dest(self, m):
        self.destination = ((m.pose.position.x, m.pose.position.y)
                            if m.header.frame_id else None)

    def _track(self):
        try:
            t = self.tf.lookup_transform('odom', 'base_footprint', rclpy.time.Time()).transform
        except TransformException:
            return
        q = t.rotation
        odom = (t.translation.x, t.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        pose = compose(START, odom)
        pose = (pose[0], pose[1], wrap(pose[2]))
        with self.lock:
            self.truth = pose
            self.truth_hist.append((time.monotonic(), *pose))
            del self.truth_hist[:-400]

    def speed(self, window=0.3):
        with self.lock:
            h = [p for p in self.truth_hist if p[0] >= time.monotonic() - window]
        if len(h) < 2:
            return 0.0
        return math.hypot(h[-1][1] - h[0][1], h[-1][2] - h[0][2]) / max(h[-1][0] - h[0][0], 1e-3)

    def _perceive(self):
        """Publish what rover_perception's detector would, for the simulated people."""
        stamp = self.get_clock().now().to_msg()
        if not self.perception_on:
            return  # a detector that has gone silent
        robot = self.truth
        now = time.monotonic()
        visible, objects = [], []
        if robot is not None:
            cam = compose(robot, (CAMERA_X, 0.0, 0.0))
            for pid, (px, py) in list(self.people.items()):
                dx, dy = px - cam[0], py - cam[1]
                bearing = wrap(math.atan2(dy, dx) - robot[2])
                if math.hypot(dx, dy) <= CAMERA_RANGE and abs(bearing) <= CAMERA_HALF_FOV:
                    self.seen[pid] = now
                    base = compose(inverse(robot), (px, py, 0.0))
                    u = 0.5 - bearing / (2 * CAMERA_HALF_FOV)
                    objects.append({'cls': 'person', 'conf': 0.9,
                                    'box': [round(u - 0.06, 3), 0.15, round(u + 0.06, 3), 0.95],
                                    'dist': round(math.hypot(dx, dy) - 0.25, 2),
                                    'base': [round(base[0], 2), round(base[1], 2)],
                                    'map': [round(px, 2), round(py, 2)]})
                    visible.append(pid)
        recent = [p for pid, p in self.people.items() if now - self.seen.get(pid, -1e9)
                  <= PERSON_SEEN_AGE]
        remembered = recent + [p for pid, p in self.people.items()
                               if PERSON_SEEN_AGE < now - self.seen.get(pid, -1e9) <= PERSON_MEMORY
                               and pid not in visible]
        to_odom = inverse(START)
        # the collision monitor's rings: in odom, as the detector sends them
        rings = person_rings([compose(to_odom, (x, y, 0))[:2] for x, y in recent], 0.3, 12, 0.5,
                             compose(to_odom, (*self.destination, 0))[:2]
                             if self.destination else None, 1.2)
        self.rings.publish(make_cloud(rings, 'odom', stamp))
        # the costmaps' disks: in base_footprint
        disks = np.zeros((0, 3), dtype=np.float32)
        if robot is not None and remembered:
            inv = inverse(robot)
            local = [compose(inv, (x, y, 0))[:2] for x, y in remembered]
            dest = (compose(inv, (*self.destination, 0))[:2] if self.destination else None)
            disks = person_disks(local, 0.35, 0.1, 0.5, dest, 1.2)
        self.clear.publish(make_cloud(self.ring, 'base_footprint', stamp))
        self.disks.publish(make_cloud(disks, 'base_footprint', stamp))
        self.objects.publish(String(data=json.dumps(
            {'t': time.time(), 'size': [640, 480], 'depth': True, 'objects': objects})))


class Panel:
    """The phone: the web server's websocket, plus a real browser for screenshots."""

    def __init__(self):
        self.state = None
        self.events = []
        self.ws = None
        self.cdp = None
        self.chrome = None
        self._seq = 0

    async def connect(self):
        self.ws = await websockets.connect('ws://127.0.0.1:8090/ws', max_size=None)
        asyncio.create_task(self._reader())

    async def _reader(self):
        async for raw in self.ws:
            msg = json.loads(raw)
            if msg['t'] == 'state':
                self.state = msg
            else:
                self.events.append((time.monotonic(), msg['level'], msg['text']))
                print(f'    [panel {msg["level"]}] {msg["text"]}', flush=True)

    async def send(self, cmd, **args):
        await self.ws.send(json.dumps({'cmd': cmd, **args}))

    async def browser(self):
        prof = os.path.join(HERE, 'chrome')
        self.chrome = subprocess.Popen(
            ['google-chrome', '--headless=new', '--no-sandbox', '--disable-gpu',
             '--hide-scrollbars', '--remote-debugging-port=9344', f'--user-data-dir={prof}',
             'about:blank'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        for _ in range(60):
            try:
                tabs = json.load(urllib.request.urlopen('http://127.0.0.1:9344/json'))
                page = next(t for t in tabs if t['type'] == 'page')
                break
            except Exception:  # noqa: BLE001 - chrome starting
                await asyncio.sleep(0.25)
        self.cdp = await websockets.connect(page['webSocketDebuggerUrl'], max_size=None)
        await self._call('Emulation.setDeviceMetricsOverride', width=412, height=860,
                         deviceScaleFactor=2, mobile=True)
        await self._call('Page.navigate', url='http://127.0.0.1:8090/#map')
        await asyncio.sleep(4)
        await self.js('view.scale = 28; requestDraw(); 1')

    async def _call(self, method, **params):
        self._seq += 1
        await self.cdp.send(json.dumps({'id': self._seq, 'method': method, 'params': params}))
        while True:
            msg = json.loads(await self.cdp.recv())
            if msg.get('id') == self._seq:
                return msg.get('result', {})

    async def js(self, expr):
        return await self._call('Runtime.evaluate', expression=expr)

    async def shot(self, name, tab='map'):
        await self.js(f"showTab('{tab}'); 1")
        await asyncio.sleep(0.8)
        res = await self._call('Page.captureScreenshot', format='jpeg', quality=80)
        import base64
        with open(os.path.join(OUT, 'shots', f'{name}.jpg'), 'wb') as f:
            f.write(base64.b64decode(res['data']))
        return f'shots/{name}.jpg'

    def close(self):
        if self.chrome:
            self.chrome.terminate()


class Run:
    def __init__(self, sim, panel):
        self.sim, self.panel = sim, panel
        self.last_estimate = self.last_loc = None
        self.t0 = time.monotonic()
        self.frames = []
        self.scenarios = []
        self.current = None

    def t(self):
        return round(time.monotonic() - self.t0, 2)

    async def record(self):
        """5 Hz recording for the replay."""
        last_plan = None
        while True:
            s, st = self.sim, self.panel.state
            truth = s.truth
            if truth is not None:
                f = {'t': self.t(), 'x': round(truth[0], 3), 'y': round(truth[1], 3),
                     'a': round(truth[2], 3), 'v': round(s.cmd[0], 3), 'w': round(s.cmd[1], 3),
                     'm': s.monitor[1] if s.monitor[0] else '',
                     'p': [[round(x, 2), round(y, 2)] for x, y in s.people.values()],
                     'sc': self.current}
                if st and st.get('pose'):
                    f['e'] = [round(st['pose']['x'], 3), round(st['pose']['y'], 3),
                              round(st['pose']['yaw'], 3)]
                if st:
                    f['n'] = st['nav']['text'] if st['nav']['active'] else ''
                    f['ms'] = st['mode_state']
                with s.lock:
                    plan = s.plan if s.plan and time.monotonic() - s.plan_time < 3 else None
                if plan != last_plan:
                    f['plan'] = [[round(x, 2), round(y, 2)] for x, y in plan] if plan else []
                    last_plan = plan
                self.frames.append(f)
            await asyncio.sleep(0.2)

    async def nav_done(self, timeout, ok_words=('Çatdı', 'evə çatdı')):
        """Wait for the trip the panel shows to end; (succeeded, final event text, seconds)."""
        start = time.monotonic()
        n_events = len(self.panel.events)
        await asyncio.sleep(1.0)
        while time.monotonic() - start < timeout:
            for _, level, text in self.panel.events[n_events:]:
                if any(w in text for w in ok_words):
                    return True, text, time.monotonic() - start
                if level == 'error':
                    return False, text, time.monotonic() - start
            st = self.panel.state
            if st and not st['nav']['active'] and time.monotonic() - start > 3:
                evs = [e for e in self.panel.events[n_events:]]
                return (any(any(w in e[2] for w in ok_words) for e in evs),
                        evs[-1][2] if evs else '', time.monotonic() - start)
            await asyncio.sleep(0.1)
        return False, 'timeout', timeout

    def scenario(self, key, title):
        self.current = key
        sc = {'key': key, 'title': title, 't_start': self.t(), 'checks': [], 'metrics': {},
              'shots': []}
        self.scenarios.append(sc)
        print(f'\n=== {title}', flush=True)
        return sc

    def check(self, sc, text, ok, detail=''):
        sc['checks'].append({'text': text, 'ok': bool(ok), 'detail': detail})
        print(f'  [{"PASS" if ok else "FAIL"}] {text} {detail}', flush=True)

    def end(self, sc):
        sc['t_end'] = self.t()
        sc['passed'] = all(c['ok'] for c in sc['checks'])

    def watch(self):
        """Track stops and clearances while a trip runs: returns a dict filled in the background."""
        w = {'stopped': 0.0, 'min_people': 1e9, 'min_box': 1e9, 'moving': False,
             'max_monitor': set(), 'run': True}

        async def loop():
            last = time.monotonic()
            while w['run']:
                await asyncio.sleep(0.05)
                now = time.monotonic()
                s, truth = self.sim, self.sim.truth
                if truth is None:
                    continue
                st = self.panel.state
                active = st and st['nav']['active']
                if active and abs(s.cmd[0]) < 0.01 and abs(s.cmd[1]) < 0.02 and w['moving']:
                    w['stopped'] += now - last
                if abs(s.cmd[0]) > 0.05:
                    w['moving'] = True
                for p in s.people.values():
                    w['min_people'] = min(w['min_people'], point_to_body(p, truth))
                w['min_box'] = min(w['min_box'], box_to_body(truth))
                if s.monitor[0]:
                    w['max_monitor'].add(s.monitor[1])
                last = now
        w['task'] = asyncio.create_task(loop())
        return w

    async def stop_watch(self, w):
        w['run'] = False
        await w['task']

    def arrival(self, target):
        truth = self.sim.truth
        d = math.hypot(truth[0] - target[0], truth[1] - target[1])
        a = abs(math.degrees(wrap(truth[2] - target[2])))
        est = (self.panel.state or {}).get('pose')
        self.last_estimate = (math.hypot(est['x'] - target[0], est['y'] - target[1])
                              if est else None)
        self.last_loc = (math.hypot(est['x'] - truth[0], est['y'] - truth[1]) if est else None)
        return d, a

    def split(self):
        """The last arrival as text: true error = what Nav2 accepted + localization error."""
        if self.last_estimate is None:
            return ''
        return (f'robotun öz hesabına {self.last_estimate * 100:.0f} sm (Nav2 dözümü 15 sm), '
                f'lokallaşma xətası {self.last_loc * 100:.0f} sm')


async def wait_for(cond, timeout, step=0.1):
    start = time.monotonic()
    while time.monotonic() - start < timeout:
        if cond():
            return True
        await asyncio.sleep(step)
    return False


async def main():
    os.makedirs(os.path.join(OUT, 'shots'), exist_ok=True)
    rclpy.init()
    sim = Sim()
    ex = SingleThreadedExecutor()
    ex.add_node(sim)
    threading.Thread(target=ex.spin, daemon=True).start()
    panel = Panel()
    run = Run(sim, panel)
    tables = {}
    import yaml
    tables = yaml.safe_load(open(os.path.join(HERE, 'home', 'tables', 'Texnopark.yaml')))
    home = yaml.safe_load(open(os.path.join(HERE, 'home', 'home.yaml')))['Texnopark']

    # ---------- S0: cold start ----------
    sc = run.scenario('start', 'Enerji verilir: sistem özü qalxır və robot yerini özü tapır')
    t_boot = time.monotonic()
    # The harness plays the people detector itself (simulated people).
    up = subprocess.run([os.path.join(HERE, 'up.sh'), str(START[0]), str(START[1]), str(START[2])],
                        capture_output=True, text=True, env=dict(os.environ, SIM_DETECTOR='0'))
    print(up.stdout.strip())
    await panel.connect()
    asyncio.create_task(run.record())
    ready = await wait_for(lambda: panel.state and panel.state['mode_state'] == 'ready'
                           and panel.state.get('pose'), 120)
    boot = time.monotonic() - t_boot
    await asyncio.sleep(2.0)
    st = panel.state
    err = (math.hypot(st['pose']['x'] - sim.truth[0], st['pose']['y'] - sim.truth[1]),
           abs(math.degrees(wrap(st['pose']['yaw'] - sim.truth[2]))))
    run.check(sc, 'Naviqasiya 60 saniyə ərzində hazır oldu', ready and boot < 60, f'{boot:.0f} s')
    run.check(sc, 'Saxlanmış mövqe olmadan robot yerini lidarla tapdı',
              st['loc_confirmed'] and err[0] < 0.15 and err[1] < 5,
              f'xəta {err[0] * 100:.0f} sm, {err[1]:.1f}°')
    sc['metrics'] = {'Hazır olma vaxtı': f'{boot:.0f} s', 'Mövqe xətası': f'{err[0] * 100:.1f} sm',
                     'Bucaq xətası': f'{err[1]:.1f}°'}
    await panel.browser()
    sc['shots'].append(await panel.shot('s0_ready'))
    run.end(sc)

    async def trip(sc, start_cmd, target, timeout=150, label=''):
        w = run.watch()
        t = time.monotonic()
        await start_cmd()
        ok, text, secs = await run.nav_done(timeout)
        await run.stop_watch(w)
        await asyncio.sleep(1.5)
        d, a = run.arrival(target)
        return ok, text, time.monotonic() - t, d, a, w

    # ---------- S1: unmapped obstacle ----------
    sc = run.scenario('box', 'Masa 1-ə get: yolda xəritədə olmayan qutu var')
    m1 = tables['Masa 1']
    ok, text, secs, d, a, w = await trip(sc, lambda: panel.send('goto_table', name='Masa 1'),
                                         (m1['x'], m1['y'], m1['yaw']))
    run.check(sc, 'Masaya çatdı', ok, text)
    run.check(sc, 'Qutuya toxunmadı (lidar gördü, yolu dəyişdi)', w['min_box'] > 0.05,
              f'ən yaxın məsafə {w["min_box"] * 100:.0f} sm')
    run.check(sc, 'Dayanma nöqtəsi dəqiqdir (≤ 20 sm, ≤ 15°)', d < 0.2 and a < 15,
              f'{d * 100:.0f} sm, {a:.0f}°: {run.split()}')
    sc['metrics'] = {'Vaxt': f'{secs:.0f} s', 'Qutuya ən yaxın': f'{w["min_box"] * 100:.0f} sm',
                     'Hədəf xətası': f'{d * 100:.0f} sm / {a:.0f}°',
                     'Yolda dayanma': f'{w["stopped"]:.1f} s'}
    sc['shots'].append(await panel.shot('s1_box'))
    run.end(sc)

    # ---------- S1b: the box goes on the map as a static obstacle ----------
    sc = run.scenario('learned', 'Xəritədə olmayan qutu statik maneə kimi xəritəyə əlavə olunur')

    def learned():
        return (((panel.state or {}).get('map_changes') or {}).get('learned')) or []

    found = await wait_for(lambda: any(math.hypot(o['x'] - BOX[0], o['y'] - BOX[1]) < BOX[2]
                                       for o in learned()), 30)
    stray = [o for o in learned() if math.hypot(o['x'] - BOX[0], o['y'] - BOX[1]) > BOX[2]]
    run.check(sc, 'Qutu öyrənilmiş (statik) maneədir', found,
              ', '.join(f"({o['x']:.1f}, {o['y']:.1f}) {o['w']:.2f}×{o['h']:.2f} m"
                        for o in learned()) or 'yoxdur')
    run.check(sc, 'Başqa yerdə yanlış maneə yoxdur', not stray,
              f'{len(stray)} yanlış' if stray else 'yoxdur')
    sc['metrics'] = {'Öyrənilmiş maneələr': str(len(learned()))}
    run.end(sc)

    # ---------- S1c: a wheel stalls on something nobody sees ----------
    sc = run.scenario('stall', 'Masa 2-yə gedərkən sol təkər görünməyən maneəyə ilişir')
    m2 = tables['Masa 2']
    n0 = len(panel.events)
    w = run.watch()
    t = time.monotonic()
    await panel.send('goto_table', name='Masa 2')
    await wait_for(lambda: sim.speed() > 0.1, 30)
    await asyncio.sleep(1.5)
    at_stall = sim.truth
    sim.stall('left')
    await asyncio.sleep(0.6)
    sim.stall_clear()
    ok, text, secs = await run.nav_done(180)
    await run.stop_watch(w)
    await asyncio.sleep(1.5)
    d, a = run.arrival((m2['x'], m2['y'], m2['yaw']))
    texts = [e[2] for e in panel.events[n0:]]
    bumps = (((panel.state or {}).get('map_changes') or {}).get('bumps')) or []
    run.check(sc, 'Tapşırıq ləğv olunmadı: geri çəkildi və davam etdi',
              any('ilişdi' in e for e in texts) and any('Davam edir' in e for e in texts),
              ' / '.join(texts[-4:]))
    run.check(sc, 'İlişdiyi yer xəritədə maneə kimi qeyd olundu',
              any(math.hypot(b['x'] - at_stall[0], b['y'] - at_stall[1]) < 0.6 for b in bumps),
              f'{len(bumps)} qeyd')
    run.check(sc, 'Masaya çatdı', ok, text)
    run.check(sc, 'Dayanma nöqtəsi dəqiqdir (≤ 20 sm, ≤ 15°)', d < 0.2 and a < 15,
              f'{d * 100:.0f} sm, {a:.0f}°')
    sc['metrics'] = {'Vaxt': f'{time.monotonic() - t:.0f} s',
                     'Hədəf xətası': f'{d * 100:.0f} sm / {a:.0f}°'}
    sc['shots'].append(await panel.shot('s1c_stall'))
    run.end(sc)
    # The bump stays an hour: clear it so the later scenarios start as before.
    await panel.send('map_changes', clear='bumps')

    # ---------- S2: route over tables ----------
    sc = run.scenario('route', 'Marşrut: Masa 2 → Masa 3')
    m3 = tables['Masa 3']
    shot_task = None

    async def mid_shot():
        await asyncio.sleep(12)
        sc['shots'].append(await panel.shot('s2_route'))
    shot_task = asyncio.create_task(mid_shot())
    ok, text, secs, d, a, w = await trip(
        sc, lambda: panel.send('route_tables', names=['Masa 2', 'Masa 3'], loops=0),
        (m3['x'], m3['y'], m3['yaw']), timeout=240)
    await shot_task
    reached = [e[2] for e in panel.events if 'Masa' in e[2] and 'çatmaq olmadı' in e[2]]
    run.check(sc, 'Hər iki masaya çatdı, buraxılan nöqtə yoxdur', ok and not reached, text)
    run.check(sc, 'Son masada dəqiq dayandı (≤ 20 sm)', d < 0.2 and a < 15,
              f'{d * 100:.0f} sm, {a:.0f}°: {run.split()}')
    sc['metrics'] = {'Vaxt': f'{secs:.0f} s', 'Son hədəf xətası': f'{d * 100:.0f} sm / {a:.0f}°',
                     'Yolda dayanma': f'{w["stopped"]:.1f} s'}
    run.end(sc)

    # ---------- S3: person standing in the way ----------
    sc = run.scenario('person', 'Evə qayıt: yolun ortasında insan dayanıb')

    async def place_person_on_plan(ahead=3.2):
        sim.plan = None
        await wait_for(lambda: sim.plan and sim.truth and run.sim.speed() > 0.1, 30)
        with sim.lock:
            plan = list(sim.plan)
        robot = sim.truth
        acc, prev = 0.0, (robot[0], robot[1])
        for p in plan:
            acc += math.hypot(p[0] - prev[0], p[1] - prev[1])
            prev = p
            if acc >= ahead:
                sim.people['A'] = p
                print(f'    person placed on the path at ({p[0]:.2f}, {p[1]:.2f})', flush=True)
                return p
        return None

    placer = asyncio.create_task(place_person_on_plan())

    async def person_shot():
        await placer
        await asyncio.sleep(4.5)
        sc['shots'].append(await panel.shot('s3_person'))
    pshot = asyncio.create_task(person_shot())
    ok, text, secs, d, a, w = await trip(sc, lambda: panel.send('home_go'),
                                         (home['x'], home['y'], home['yaw']))
    await pshot
    placed = placer.result()
    sim.people.clear()
    run.check(sc, 'İnsan yolun üstündə idi', placed is not None)
    run.check(sc, 'Dayanıb gözləmədən ətrafından keçdi', w['stopped'] < 1.0,
              f'yolda dayanma {w["stopped"]:.1f} s')
    run.check(sc, 'İnsana toxunmadı, aralı keçdi', w['min_people'] > 0.35,
              f'robotun kənarından insana {w["min_people"] * 100:.0f} sm')
    run.check(sc, 'Evə çatdı (≤ 20 sm)', ok and d < 0.2, f'{d * 100:.0f} sm: {run.split()}')
    sc['metrics'] = {'Vaxt': f'{secs:.0f} s', 'İnsana ən yaxın (robotun kənarından)':
                     f'{w["min_people"] * 100:.0f} sm', 'Yolda dayanma': f'{w["stopped"]:.1f} s'}
    run.end(sc)

    # ---------- S4: person steps out ----------
    sc = run.scenario('sudden', 'Masa 2-yə gedərkən insan birdən qabağa çıxır')
    m2 = tables['Masa 2']
    brake = {}

    async def step_out():
        await wait_for(lambda: sim.truth and math.hypot(sim.truth[0] - START[0],
                                                        sim.truth[1] - START[1]) > 2.5
                       and sim.speed() > 0.3, 60)
        r = sim.truth
        brake['v_before'] = sim.speed()
        sim.people['B'] = compose(r, (1.3, 0.0, 0.0))[:2]
        brake['t'] = time.monotonic()
        print(f'    person steps out 1.3 m ahead of the robot centre at {brake["v_before"]:.2f} m/s',
              flush=True)
        await asyncio.sleep(1.2)
        sc['shots'].append(await panel.shot('s4_sudden'))
        await asyncio.sleep(9)
        sim.people.clear()
        print('    person walks away', flush=True)
    stepper = asyncio.create_task(step_out())
    ok, text, secs, d, a, w = await trip(sc, lambda: panel.send('goto_table', name='Masa 2'),
                                         (m2['x'], m2['y'], m2['yaw']))
    await stepper
    braked = [m for m in sim.monitor_log if m[0] >= brake.get('t', 1e18) and m[1] in (1, 3)
              and m[2] == 'PeopleApproach']
    run.check(sc, 'Təhlükəsizlik qatı dərhal əyləc etdi', bool(braked),
              f'{(braked[0][0] - brake["t"]) * 1000:.0f} ms sonra' if braked else '')
    run.check(sc, 'İnsana toxunmadı', w['min_people'] > 0.1,
              f'robotun kənarından insana ən yaxın {w["min_people"] * 100:.0f} sm')
    run.check(sc, 'Sonra masaya çatdı (≤ 20 sm)', ok and d < 0.2, f'{d * 100:.0f} sm: {run.split()}')
    sc['metrics'] = {'Sürət (insan çıxanda)': f'{brake.get("v_before", 0):.2f} m/s',
                     'İnsana ən yaxın': f'{w["min_people"] * 100:.0f} sm', 'Vaxt': f'{secs:.0f} s'}
    run.end(sc)

    # ---------- S5: STOP button ----------
    sc = run.scenario('stop', 'Hərəkət zamanı STOP düyməsi')
    await panel.send('goto_table', name='Masa 3')
    await wait_for(lambda: sim.speed() > 0.35, 30)
    await asyncio.sleep(1.0)
    v0, p0, t_stop = sim.speed(), sim.truth, time.monotonic()
    await panel.send('stop')
    stopped = await wait_for(lambda: sim.speed(0.2) < 0.01, 5, 0.02)
    t_rest = time.monotonic() - t_stop
    dist = math.hypot(sim.truth[0] - p0[0], sim.truth[1] - p0[1])
    await asyncio.sleep(2.0)
    still = sim.speed(1.0) < 0.01 and not panel.state['nav']['active']
    run.check(sc, 'Robot dayandı və məqsəd ləğv edildi', stopped and still)
    run.check(sc, 'Dayanma 1 saniyədən tez', t_rest < 1.0, f'{t_rest:.2f} s, {dist * 100:.0f} sm')
    sc['metrics'] = {'Sürət': f'{v0:.2f} m/s', 'Dayanma vaxtı': f'{t_rest:.2f} s',
                     'Dayanma məsafəsi': f'{dist * 100:.0f} sm'}
    sc['shots'].append(await panel.shot('s5_stop'))
    ok, text, secs, d, a, w = await trip(sc, lambda: panel.send('goto_table', name='Masa 3'),
                                         (m3['x'], m3['y'], m3['yaw']))
    run.check(sc, 'Yenidən "Get" ilə davam etdi və çatdı (≤ 20 sm)', ok and d < 0.2,
              f'{d * 100:.0f} sm: {run.split()}')
    run.end(sc)

    # ---------- S6: joystick ----------
    sc = run.scenario('joy', 'Joystik avtonom hərəkəti dayandırır, barmaq buraxılanda robot dayanır')
    await panel.send('home_go')
    await wait_for(lambda: sim.speed() > 0.2, 30)
    await asyncio.sleep(1.5)
    n_ev = len(panel.events)
    p0 = sim.truth
    for _ in range(25):  # 2.5 s of the phone's 100 ms joystick messages: forward, a little left
        await panel.send('joy', x=-0.3, y=0.8)
        await asyncio.sleep(0.1)
    moved = math.hypot(sim.truth[0] - p0[0], sim.truth[1] - p0[1])
    t_lift = time.monotonic()  # the finger leaves (or Wi-Fi drops): no more messages
    rested = await wait_for(lambda: sim.speed(0.2) < 0.01, 5, 0.02)
    t_rest = time.monotonic() - t_lift
    cancelled = any('Manual idarə' in e[2] for e in panel.events[n_ev:])
    run.check(sc, 'Joystik avtonom marşrutu dərhal ləğv etdi', cancelled)
    run.check(sc, 'Robot joystiklə hərəkət etdi', moved > 0.3, f'{moved:.2f} m')
    run.check(sc, 'Barmaq buraxılandan sonra özü dayandı', rested and t_rest < 1.2,
              f'{t_rest:.2f} s')
    sc['metrics'] = {'Joystiklə gedilən': f'{moved:.2f} m', 'Buraxandan dayanmağa': f'{t_rest:.2f} s'}
    sc['shots'].append(await panel.shot('s6_joy', tab='manual'))
    run.end(sc)

    # ---------- S7: impossible goal ----------
    sc = run.scenario('badgoal', 'Divarın içinə hədəf göndərilir')
    n_ev = len(panel.events)
    p0 = sim.truth
    await panel.send('goto', x=25.5, y=40.0, yaw=0.0)   # outside the building
    await asyncio.sleep(3.0)
    msgs = [e for e in panel.events[n_ev:] if e[1] in ('error', 'warn')]
    run.check(sc, 'Hədəf rədd edildi və operatora izah edildi', bool(msgs),
              msgs[0][2] if msgs else '')
    run.check(sc, 'Robot yerindən tərpənmədi', math.hypot(sim.truth[0] - p0[0],
                                                          sim.truth[1] - p0[1]) < 0.02)
    run.end(sc)

    # ---------- S8: detector goes silent ----------
    sc = run.scenario('silent', 'Kamera/tanıma sistemi yolda susur (nasazlıq)')
    w = run.watch()
    await panel.send('home_go')
    await wait_for(lambda: sim.speed() > 0.3, 30)
    await asyncio.sleep(1.0)
    n_ev = len(panel.events)
    sim.perception_on = False
    t_off = time.monotonic()
    print('    perception silent', flush=True)
    halted = await wait_for(lambda: sim.speed(0.2) < 0.01, 6, 0.05)
    t_halt = time.monotonic() - t_off

    def new_errors(words):
        return [(t, text) for t, level, text in panel.events[n_ev:]
                if level == 'error' and words in text]
    # The mission is ended (not left to resume by itself once the detector is back).
    cancelled = await wait_for(lambda: new_errors('Tapşırıq ləğv edildi'), 10, 0.1)
    t_cancel = (new_errors('Tapşırıq ləğv edildi')[0][0] - t_off) if cancelled else float('nan')
    # A new goal while the detector is still silent is refused, with the reason.
    n_ev = len(panel.events)
    await panel.send('home_go')
    refused = await wait_for(lambda: new_errors('insan tanıma'), 3, 0.1)
    sim.perception_on = True
    print('    perception back', flush=True)
    await asyncio.sleep(3.0)
    stayed = sim.speed(2.0) < 0.01 and not (panel.state and panel.state['nav']['active'])
    # The operator sends it again: it goes.
    await panel.send('home_go')
    ok, text, secs = await run.nav_done(150)
    await run.stop_watch(w)
    await asyncio.sleep(1.5)
    d, a = run.arrival((home['x'], home['y'], home['yaw']))
    run.check(sc, 'İnsan məlumatı gəlməyəndə robot özünü təhlükəsiz dayandırdı',
              halted, f'{t_halt:.1f} s sonra')
    run.check(sc, 'Tapşırıq ləğv edildi və operatora səbəbi deyildi', cancelled,
              f'susmadan {t_cancel:.1f} s sonra')
    run.check(sc, 'Sistem susarkən yeni tapşırıq səbəbi göstərilməklə rədd edildi', refused, '')
    run.check(sc, 'Sistem qayıdanda robot özbaşına yola düşmədi', stayed, '')
    run.check(sc, 'Operator yenidən göndərəndə evə çatdı (≤ 20 sm)', ok and d < 0.2,
              f'{d * 100:.0f} sm: {run.split()}')
    sc['metrics'] = {'Dayanma (susmadan sonra)': f'{t_halt:.1f} s',
                     'Ləğv (susmadan sonra)': f'{t_cancel:.1f} s',
                     'Hədəf xətası': f'{d * 100:.0f} sm'}
    run.end(sc)

    # ---------- S9: Nav2 crashes ----------
    sc = run.scenario('crash', 'Naviqasiya proqramı qəfil çökür (Nav2 prosesi öldürülür)')
    n_ev = len(panel.events)
    # Only the simulation's Nav2: its processes carry this demo's ROVER_HOME.
    marker = ('ROVER_HOME=' + os.path.join(HERE, 'home')).encode()
    pids = []
    for pid in subprocess.run(['pgrep', '-f', 'component_container_isolated'],
                              capture_output=True, text=True).stdout.split():
        try:
            with open(f'/proc/{pid}/environ', 'rb') as f:
                if marker in f.read().split(b'\0'):
                    pids.append(pid)
        except OSError:
            pass
    for pid in pids:
        os.kill(int(pid), 9)
    t_kill = time.monotonic()
    print(f'    killed the simulation Nav2 container {pids}', flush=True)
    noticed = await wait_for(lambda: panel.state['mode_state'] != 'ready'
                             or any(e[1] == 'error' for e in panel.events[n_ev:]), 30)
    t_notice = time.monotonic() - t_kill
    auto = noticed and await wait_for(lambda: panel.state['mode_state'] == 'ready', 60)
    if not auto:  # the operator presses "Naviqasiyanı yenidən başlat"
        await panel.send('restart')
        await asyncio.sleep(2)
        back = await wait_for(lambda: panel.state['mode_state'] == 'ready', 120)
    else:
        back = True
    t_back = time.monotonic() - t_kill
    sc['metrics']['Avtomatik bərpa'] = 'bəli' if auto else 'xeyr (operator "yenidən başlat")'
    await asyncio.sleep(3)
    ok, text, secs, d, a, w = await trip(sc, lambda: panel.send('goto_table', name='Masa 1'),
                                         (m1['x'], m1['y'], m1['yaw']))
    run.check(sc, 'Panel çöküşü aşkarladı', noticed, f'{t_notice:.1f} s')
    run.check(sc, 'Naviqasiya operator olmadan özü bərpa olundu', back and auto, f'{t_back:.0f} s')
    run.check(sc, 'Bərpadan sonra tapşırıq yerinə yetirildi (≤ 20 sm)', ok and d < 0.2,
              f'{d * 100:.0f} sm: {run.split()}')
    sc['metrics'].update({'Aşkarlama': f'{t_notice:.1f} s' if noticed else 'aşkarlanmadı',
                          'Bərpa': f'{t_back:.0f} s'})
    sc['shots'].append(await panel.shot('s9_after'))
    run.end(sc)

    # ---------- wrap up ----------
    run.current = None
    # Standing still only: while moving, the panel's 5 Hz pose lags the 20 Hz
    # ground truth by up to 0.2 s, which alone looks like 9 cm at 0.45 m/s.
    loc_err = []
    fr = run.frames
    for i in range(5, len(fr)):
        win = fr[i - 5:i + 1]
        if all('e' in q and q.get('ms') == 'ready' and abs(q['v']) < 0.005 and abs(q['w']) < 0.01
               for q in win) and math.hypot(win[-1]['x'] - win[0]['x'],
                                            win[-1]['y'] - win[0]['y']) < 0.003:
            loc_err.append(math.hypot(fr[i]['e'][0] - fr[i]['x'], fr[i]['e'][1] - fr[i]['y']))
    summary = {
        'scenarios': run.scenarios, 'duration': run.t(),
        'loc_error_cm': {'median': float(np.median(loc_err) * 100),
                         'p95': float(np.percentile(loc_err, 95) * 100),
                         'max': float(np.max(loc_err) * 100)},
        'box': BOX, 'start': START, 'tables': tables, 'home': home, 'body': BODY,
        'events': [(round(t - run.t0, 2), lv, tx) for t, lv, tx in panel.events],
    }
    with open(os.path.join(OUT, 'frames.json'), 'w') as f:
        json.dump(run.frames, f, separators=(',', ':'))
    with open(os.path.join(OUT, 'summary.json'), 'w') as f:
        json.dump(summary, f, ensure_ascii=False, indent=1)
    passed = sum(sc['passed'] for sc in run.scenarios)
    print(f'\n{passed}/{len(run.scenarios)} scenarios passed in {run.t():.0f} s; '
          f'localization error median {summary["loc_error_cm"]["median"]:.1f} cm, '
          f'p95 {summary["loc_error_cm"]["p95"]:.1f} cm', flush=True)
    panel.close()
    await panel.ws.close()
    # Exit status for tools/check_all.sh: 0 only when every scenario passed.
    os._exit(0 if passed == len(run.scenarios) else 1)


asyncio.run(main())
