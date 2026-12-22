"""
Rover control panel: web server + operating-mode manager.

Serves a phone-friendly page on port 8080. Access needs the robot's key, which
is embedded in the QR code shown on the robot's own screen (/qr, localhost
only), so other devices on the same Wi-Fi can't drive the robot.
"""
import asyncio
from datetime import datetime
import glob
import io
import json
import math
import os
import re
import secrets
import socket
import subprocess
import sys
import threading
import time
import traceback

from aiohttp import web, WSMsgType
from ament_index_python.packages import get_package_prefix, get_package_share_directory
import numpy as np
from PIL import Image
import qrcode
import qrcode.image.svg
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions

from rover_bringup import profile as robot_profile
from rover_web import readiness, scan_match, table_finder, versions
from rover_web.approach import table_label, TableApproach
from rover_web.eventlog import EventLog
from rover_web.goal_check import goal_problem
from rover_web.processes import ProcessManager
from rover_web.ros_side import MANUAL_MAX_TURN, RosSide
from rover_web.store import Store, valid_name
import yaml

STATIC_DIR = os.path.join(get_package_share_directory('rover_web'), 'static')
# The panel's own files named in index.html (href="/static/...", src="/static/...").
STATIC_REF = re.compile(r'((?:href|src)="/static/)([^"?#]+)"')
SEED_MAP = os.path.join(get_package_share_directory('rover_bringup'), 'maps',
                        'restaurant_map_v2.yaml')
COOKIE = 'rover_key'
PYTHON_LOCK = os.path.join(get_package_share_directory('rover_web'), 'config', 'python.lock')
# Wrong access keys from one address: after this many in the window, that
# address is refused for the rest of it (guessing the key is pointless anyway).
KEY_FAILS, KEY_FAIL_WINDOW = 10, 300.0
# Commands worth a journal entry; joystick and slider streams are not.
UNJOURNALED = {'joy', 'camera'}
# Slowest settings of the speed sliders; the top is the robot profile's
# max_speed (5 km/h by default), the same for manual and autonomous driving.
NAV_SPEED_MIN = 0.08     # m/s: the loaded wheels stick-slip below this
MANUAL_SPEED_MIN = 0.05  # m/s

QR_PAGE = """<!doctype html>
<html lang="az"><head><meta charset="utf-8"><title>Rover</title>
<style>
body{margin:0;height:100vh;display:flex;flex-direction:column;align-items:center;
  justify-content:center;background:#0f172a;color:#e2e8f0;font-family:sans-serif;
  text-align:center;overflow:hidden;cursor:none}
h1{margin:0 0 16px;font-size:2.2em}
#codes{display:flex;gap:4vw;justify-content:center;align-items:flex-start}
figure{margin:0}
figure img{width:min(58vh,80vw);background:#fff;border-radius:16px;padding:12px;
  box-sizing:border-box}
#codes.two figure img{width:min(44vh,40vw)}
figcaption{font-size:1.4em;margin-top:10px;line-height:1.45}
#urls{opacity:.85;font-size:1.4em;margin:14px 0 4px}
#stable{opacity:.85;font-size:1.25em;margin:0 0 6px;color:#93c5fd}
#hint{font-size:1.2em;margin:0 0 10px;color:#fcd34d;min-height:1.3em}
#status{font-size:1.5em;line-height:1.8}
.on{color:#22c55e}.off{color:#ef4444}
</style></head><body>
<h1 id="title">Sistem başladılır…</h1>
<div id="codes">
  <figure id="wifiBox" hidden><img id="wifiQr" alt="">
    <figcaption id="wifiCap"></figcaption></figure>
  <figure id="panelBox" hidden><img id="qr" alt=""><figcaption id="panelCap"></figcaption></figure>
</div>
<div id="urls"></div>
<div id="stable"></div>
<div id="hint"></div>
<div id="status"></div>
<script>
const MODES = {navigation: 'Naviqasiya', mapping: 'Xəritələmə', idle: 'Gözləmə'};
const STATES = {ready: ['hazır', '#22c55e'], starting: ['başladılır…', '#f59e0b'],
                waiting: ['motor və lidar gözlənilir…', '#f59e0b'],
                error: ['xəta', '#ef4444'], idle: ['', '#94a3b8']};
const SENSORS = [['esp32', 'Motor'], ['lidar', 'Lidar'], ['camera', 'Kamera']];
const $ = id => document.getElementById(id);
const esc = t => String(t).replace(/[&<>"]/g, c => ({'&': '&amp;', '<': '&lt;', '>': '&gt;',
                                                      '"': '&quot;'}[c]));
let shownUrl = null, shownWifi = null, wifiVersion = 0;
let flashText = '', flashUntil = 0, lastW = 0;
function flash(text) {
  flashText = text;
  flashUntil = Date.now() + 8000;
  $('hint').textContent = text;
}
async function poll() {
  try {
    const s = await (await fetch('/qr.json', {cache: 'no-store'})).json();
    const w = s.wifi;   // null: the Wi-Fi keeper isn't running
    const own = !!(w && w.link === 'robot');
    const url = s.urls[0] || '';
    if (url !== shownUrl) {
      shownUrl = url;
      if (url) $('qr').src = '/qr.svg?u=' + encodeURIComponent(url);
    }
    $('panelBox').hidden = !url;
    const wifiNow = own ? [w.ssid, w.password].join('|') : null;
    if (wifiNow !== shownWifi) {
      shownWifi = wifiNow;
      if (own) $('wifiQr').src = '/qr.svg?what=wifi&v=' + (++wifiVersion);
    }
    $('wifiBox').hidden = !own;
    $('codes').className = own && url ? 'two' : '';
    $('wifiCap').innerHTML = own
      ? `1. Wi-Fi: <b>${esc(w.ssid)}</b><br>Parol: <b>${esc(w.password)}</b>` : '';
    $('panelCap').textContent = own ? '2. Paneli açın' : '';
    $('title').textContent =
      own ? 'Robotun öz Wi-Fi-ı: telefonu qoşun, sonra paneli açın'
      : url ? 'Robotu idarə etmək üçün skan edin'
      : w && w.starts_in !== null
        ? `Tanış Wi-Fi yoxdur: robotun öz Wi-Fi-ı ${w.starts_in} saniyəyə açılır`
      : 'Şəbəkə yoxdur — robotu Wi-Fi-a qoşun';
    $('urls').textContent = s.urls.join('  ·  ');
    $('stable').textContent = s.stable && url ? `İstənilən Wi-Fi-da: ${s.stable}` : '';
    $('hint').textContent =
      Date.now() < flashUntil ? flashText
      : !w ? ''
      : own ? 'Tanış Wi-Fi-a qayıtmaq üçün: klaviaturada W düyməsini iki dəfə basın'
      : w.link === 'site' ? 'Telefon robota çatmırsa: klaviaturada W düyməsini iki dəfə basın, ' +
                            'robot öz Wi-Fi-ını açacaq'
      : '';
    const [stateText, color] = STATES[s.mode_state] || ['', '#94a3b8'];
    $('status').innerHTML =
      `<b style="color:${color}">${MODES[s.mode] || s.mode}` +
      `${stateText ? ' · ' + stateText : ''}</b><br>` +
      SENSORS.map(([k, label]) => `<span class="${s.sensors[k] ? 'on' : 'off'}">●</span> ${label}`)
             .join(' &nbsp; ');
  } catch (e) {
    shownUrl = shownWifi = null;
    $('panelBox').hidden = $('wifiBox').hidden = true;
    $('title').textContent = 'Sistem başladılır…';
    for (const id of ['urls', 'stable', 'hint', 'status']) $(id).textContent = '';
  }
}
// W twice within 4 s: the robot's own Wi-Fi on / back to a known one.
document.addEventListener('keydown', async (e) => {
  if (e.code !== 'KeyW' && e.key !== 'w' && e.key !== 'W') return;
  if (Date.now() - lastW > 4000) {
    lastW = Date.now();
    flash('Təsdiq üçün W düyməsini bir daha basın');
    return;
  }
  lastW = 0;
  try {
    const r = await fetch('/qr/wifi', {method: 'POST', headers: {'X-Rover-Kiosk': '1'}});
    flash((await r.json()).text);
  } catch (err) {
    flash('Alınmadı: ' + err);
  }
  poll();
});
poll();
setInterval(poll, 3000);
</script></body></html>
"""


# Interfaces a phone on the robot's Wi-Fi can't reach it through: tunnels
# (this laptop runs OpenVPN servers on tun0/tun1), containers, bridges.
VIRTUAL_IFACES = ('lo', 'tun', 'tap', 'wg', 'docker', 'br-', 'virbr', 'veth', 'zt',
                  'tailscale')


def pick_lan_ips(addr_output, outgoing=None):
    """
    Get the reachable IPv4 addresses from `ip -4 -o addr show` output.

    outgoing: the address the default route leaves from, put first when it
    belongs to a real interface (a VPN may own the default route).
    """
    ips = []
    for line in addr_output.splitlines():
        parts = line.split()
        if len(parts) >= 4 and parts[2] == 'inet' and not parts[1].startswith(VIRTUAL_IFACES):
            ip = parts[3].split('/')[0]
            if ip not in ips:
                ips.append(ip)
    if outgoing in ips:
        ips.remove(outgoing)
        ips.insert(0, outgoing)
    return ips


def lan_ips():
    """Get this machine's addresses on its Wi-Fi/Ethernet, the outgoing one first."""
    outgoing = None
    try:
        # No packet is sent: connect() on UDP only picks the outgoing interface.
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(('192.0.2.1', 80))
            outgoing = s.getsockname()[0]
    except OSError:
        pass
    try:
        out = subprocess.run(['ip', '-4', '-o', 'addr', 'show'], capture_output=True, text=True,
                             timeout=2).stdout
    except (OSError, subprocess.SubprocessError):
        out = ''
    return pick_lan_ips(out, outgoing) or ['127.0.0.1']


def stable_host():
    """
    Get the name this machine has on every network: <hostname>.local.

    avahi-daemon announces it (mDNS) on whatever Wi-Fi the robot joins, so a
    bookmark and the panel's key cookie, both tied to the host name, keep
    working where the IP address changes. None without avahi.
    """
    if not os.path.exists('/run/avahi-daemon/pid'):
        return None
    return socket.gethostname().split('.')[0].lower() + '.local'


# The robot's own Wi-Fi is run by rover_wifi_keeper (C++, user service
# "rover-wifi"): it reports in state.json and takes one request at a time.
WIFI_DIR = os.path.expanduser('~/.rover/wifi')
WIFI_STALE = 30.0   # s without a report: the keeper isn't running


def wifi_state(directory=WIFI_DIR, now=None):
    """Get the Wi-Fi keeper's last report, or None if it isn't running."""
    try:
        with open(os.path.join(directory, 'state.json')) as f:
            state = json.load(f)
        updated = float(state['updated'])
    except (OSError, ValueError, KeyError, TypeError):
        return None
    if abs((time.time() if now is None else now) - updated) > WIFI_STALE:
        return None
    return state


def wifi_request(what, directory=WIFI_DIR):
    """Ask the Wi-Fi keeper for 'mode robot', 'mode auto' or 'probe'."""
    if what not in ('mode robot', 'mode auto', 'probe'):
        raise ValueError(f'unknown Wi-Fi request {what!r}')
    os.makedirs(directory, mode=0o700, exist_ok=True)
    tmp = os.path.join(directory, 'request.web.tmp')
    with open(os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600), 'w') as f:
        f.write(what + '\n')
    os.replace(tmp, os.path.join(directory, 'request'))   # the keeper never sees half


def wifi_qr_text(ssid, password):
    """Get the text of a QR code that joins a WPA network (phone cameras read it)."""
    def esc(s):
        return ''.join('\\' + c if c in '\\;,:"' else c for c in s)
    return f'WIFI:T:WPA;S:{esc(ssid)};P:{esc(password)};;'


def render_map_png(msg):
    info = msg.info
    grid = np.asarray(msg.data, dtype=np.int16).reshape(info.height, info.width)
    img = np.full(grid.shape, 205, dtype=np.uint8)
    known = grid >= 0
    img[known] = (254 - np.clip(grid[known], 0, 100) * 2.54).astype(np.uint8)
    buf = io.BytesIO()
    Image.fromarray(img[::-1], 'L').save(buf, format='PNG')  # row 0 = top = max y
    return buf.getvalue()


def _turbo_lut():
    """Google's Turbo colormap (polynomial fit): 0 = dark blue ... 255 = dark red."""
    x = np.linspace(0.0, 1.0, 256)
    r = 0.13572138 + x * (4.61539260 + x * (-42.66032258 + x * (132.13108234 + x * (
        -152.94239396 + x * 59.28637943))))
    g = 0.09140261 + x * (2.19418839 + x * (4.84296658 + x * (-14.18503333 + x * (
        4.27729857 + x * 2.82956604))))
    b = 0.10667330 + x * (12.64194608 + x * (-60.58204836 + x * (110.36276771 + x * (
        -89.90310912 + x * 27.34824973))))
    return (np.clip(np.stack([r, g, b], axis=1), 0.0, 1.0) * 255).astype(np.uint8)


TURBO = _turbo_lut()
DEPTH_NEAR_MM, DEPTH_FAR_MM = 300.0, 6000.0


def encode_camera(msg, kind, max_width=640):
    """sensor_msgs/Image -> JPEG bytes; depth is coloured red (near) to blue (far)."""
    h, w = msg.height, msg.width
    data = np.frombuffer(msg.data, dtype=np.uint8)
    if kind == 'depth':
        depth = data.view('>u2' if msg.is_bigendian else '<u2').reshape(h, msg.step // 2)[:, :w]
        x = np.clip((depth.astype(np.float32) - DEPTH_NEAR_MM) / (DEPTH_FAR_MM - DEPTH_NEAR_MM),
                    0.0, 1.0)
        rgb = TURBO[(255 - x * 225).astype(np.uint8)]  # far end stops at blue, not near-black
        rgb[depth == 0] = 0  # no reading
    else:
        channels = 4 if msg.encoding in ('rgba8', 'bgra8') else 3
        rgb = data.reshape(h, msg.step)[:, :w * channels].reshape(h, w, channels)[:, :, :3]
        if msg.encoding.startswith('bgr'):
            rgb = rgb[:, :, ::-1]
    img = Image.fromarray(np.ascontiguousarray(rgb), 'RGB')
    if w > max_width:
        img = img.resize((max_width, round(h * max_width / w)))
    buf = io.BytesIO()
    img.save(buf, format='JPEG', quality=70)
    return buf.getvalue()


def read_battery():
    """Read the PC's own battery: {'percent', 'plugged'}, or None without one."""
    override = os.environ.get('ROVER_BATTERY_DIR')  # tests point this at fake files
    for d in [override] if override else sorted(glob.glob('/sys/class/power_supply/BAT*')):
        try:
            with open(os.path.join(d, 'capacity')) as f:
                percent = int(f.read().strip())
            with open(os.path.join(d, 'status')) as f:
                status = f.read().strip()
        except (OSError, ValueError):
            continue
        # "Not charging"/"Full"/"Unknown" also mean the charger is connected.
        return {'percent': percent, 'plugged': status != 'Discharging'}
    return None


def read_goal_tolerance():
    """Nav2's goal tolerance from the installed params: {'xy': m, 'yaw_deg': deg}, or None."""
    path = os.path.join(get_package_share_directory('rover_bringup'), 'config', 'nav2_params.yaml')
    try:
        with open(path) as f:
            checker = (yaml.safe_load(f)['controller_server']['ros__parameters']
                       ['general_goal_checker'])
        return {'xy': float(checker['xy_goal_tolerance']),
                'yaw_deg': round(math.degrees(float(checker['yaw_goal_tolerance'])), 1)}
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError):
        return None


def in_rover_service():
    """Tell whether this runs inside the `rover` systemd unit (so it can restart itself)."""
    try:
        with open('/proc/self/cgroup') as f:
            return 'rover.service' in f.read()
    except OSError:
        return False


def clamp(value, lo, hi):
    return max(lo, min(hi, float(value)))


def index_html(static_dir=None):
    """
    Give index.html with each of the panel's files it names stamped with its version.

    2026-12-18: a phone kept the old app.js from its cache under the new
    index.html, and the new buttons did nothing. Stamped (?v=<mtime>), a
    changed file has a new address and is always fetched anew.
    """
    static_dir = static_dir or STATIC_DIR
    with open(os.path.join(static_dir, 'index.html'), encoding='utf-8') as f:
        text = f.read()

    def stamp(m):
        try:
            version = int(os.stat(os.path.join(static_dir, m.group(2))).st_mtime)
        except OSError:
            return m.group(0)
        return f'{m.group(1)}{m.group(2)}?v={version}"'
    return STATIC_REF.sub(stamp, text)


async def revalidate_static(request, response):
    """Have browsers ask before reusing a panel file (a quick 304 when unchanged)."""
    if request.path.startswith('/static/') and 'Cache-Control' not in response.headers:
        response.headers['Cache-Control'] = 'no-cache'


def to_json(obj):
    """
    Encode a message for the browser as JSON.

    A NaN or infinity (a bad sensor value) would make JSON.parse fail there
    and freeze the panel: those go out as null.
    """
    try:
        return json.dumps(obj, allow_nan=False)
    except ValueError:
        def clean(o):
            if isinstance(o, float):
                return o if math.isfinite(o) else None
            if isinstance(o, dict):
                return {k: clean(v) for k, v in o.items()}
            if isinstance(o, (list, tuple)):
                return [clean(v) for v in o]
            return o
        return json.dumps(clean(obj))


async def supervised(name, loop_fn, logger):
    """
    Run a background loop forever, restarting it if it raises.

    Without this one unexpected exception ended the loop silently: the panel
    froze (broadcast), the joystick stopped (joystick) or auto-home and crash
    detection quietly stopped (housekeeping).
    """
    while True:
        try:
            await loop_fn()
        except asyncio.CancelledError:
            raise
        except Exception:  # noqa: B902 - logged, then the loop starts over
            logger.error(f'{name} failed, restarting it:\n{traceback.format_exc()}')
            await asyncio.sleep(1.0)


def spin_forever(executor, logger):
    """
    Spin the ROS executor until shutdown, surviving exceptions in callbacks.

    An exception raised in any subscription or timer callback ends
    executor.spin(); in a bare thread that silently cut the web server off ROS.
    """
    while rclpy.ok():
        try:
            executor.spin()
        except ExternalShutdownException:
            return
        except Exception:  # noqa: B902 - logged, then spinning resumes
            if not rclpy.ok():
                return
            logger.error(f'ROS callback failed:\n{traceback.format_exc()}')
            time.sleep(0.2)


class Controller:
    """Owns the operating mode and turns browser commands into robot actions."""

    def __init__(self, ros, store, procs, port):
        self.ros = ros
        self.store = store
        self.procs = procs
        self.port = port
        self.mode = 'idle'           # idle | navigation | mapping
        self.mode_state = 'idle'     # waiting (for sensors) | starting | ready | error
        self.explorer_on = False
        self.loc_confirmed = False
        self.external_nav = False  # Nav2 run by someone else (simulator)
        self.mode_task = None
        self.auto_restarts = []   # monotonic times navigation restarted itself
        self.map_updater_started = 0.0  # monotonic: map_updater last started
        self.loss_watch = readiness.LossWatch()
        self.lost_task = None       # finding the robot again mid-trip (_find_lost_robot)
        self.lost_mission = None    # the mission those tries were for
        self.lost_tries = 0
        self.versions = {'software': 'unknown', 'python_env': []}
        self.joy = (0.0, 0.0)
        self.joy_time = 0.0
        self.driving = False
        # The panel's STOP: held (motion_guard passes nothing to the motors)
        # until the operator presses "Davam et". Not kept over a restart.
        self.operator_stop = False
        self._stop_said = 0.0       # monotonic: "STOP is held" last said to a joystick
        self.guard_seen = False     # motion_guard has reported at least once
        self.saved_pose = None
        self.loc_task = None
        self._loc_field = (None, None)   # (map_version, scan_match.MapField)
        self.clients = set()
        self._map_png_cache = (None, b'')
        self._camera_cache = {}      # kind -> (Image msg, jpeg)
        # Robot profile (dimensions, sensor poses): `robot` is what is saved,
        # `robot_running` what the running launch files were started with.
        self.robot = robot_profile.load()
        self.robot_running = self.robot
        self.robot_geometry = robot_profile.derive(self.robot)
        self.goal_tolerance = read_goal_tolerance()
        self.explore_when_ready = False
        self.battery = read_battery()
        self.auto_home_level = None  # battery % at the last automatic trip home
        self.auto_home_refused = False  # said once that it stays: its place is unknown
        # A saved speed above a since-lowered max_speed is used as the max.
        ros.nav_speed = clamp(store.settings['nav_speed'], *self.speed_range(NAV_SPEED_MIN))
        # Object recognition: table candidates for the current map (or the
        # mapping session), and the camera-guided approach at a table.
        self.loop = None
        self.cand_key = store.settings['active_map']
        self.candidates = store.candidates(self.cand_key)
        self.cand_saved = time.monotonic()
        self.cand_dirty = False
        self.approach = TableApproach(ros, store, self._robot_front)
        self.pending_table = None
        ros.on_table_arrived = self._table_arrived
        # A stalled-wheel recovery goes on only while a new mission could start.
        ros.recovery_blockers = lambda: self.motion_blockers(None)

    # ---------------- modes ----------------

    async def set_mode(self, mode, explore=False):
        """explore: in mapping mode, start autonomous exploration as soon as it is ready."""
        if self.mode_task:
            self.mode_task.cancel()
        self.external_nav = False
        self.ros.cancel_everything()
        self.explorer_on = False
        self.explore_when_ready = explore and mode == 'mapping'
        self.approach.cancel()
        self._switch_candidates(
            '__mapping__' if mode == 'mapping' else self.store.settings['active_map'],
            fresh=mode == 'mapping')
        self.ros.monitor_state = (0, '')
        self.ros.tuned_speed = None  # a new controller_server: tune it again
        self.mode, self.mode_state = mode, 'waiting' if mode != 'idle' else 'idle'
        await asyncio.to_thread(self.procs.stop, 'explorer')
        await asyncio.to_thread(self.procs.stop, 'map_updater')
        await asyncio.to_thread(self.procs.stop, 'navigation')
        await asyncio.to_thread(self.procs.stop, 'mapping')
        with self.ros.lock:
            self.ros.map_msg = None
            self.ros.map_version += 1
            self.ros.amcl = None
        if mode == 'navigation':
            active = self.store.settings['active_map']
            if not active:
                self.mode, self.mode_state = 'idle', 'idle'
                self.ros.event('error', 'Xəritə yoxdur: əvvəlcə xəritələmə edin')
                return
            self.mode_task = asyncio.create_task(self._bring_up_navigation(active))
        elif mode == 'mapping':
            self.mode_task = asyncio.create_task(self._bring_up_mapping())

    async def _wait_for_base(self):
        """
        Hold off until the motor board and the lidar are talking.

        Nav2 and slam_toolbox give up if odometry or scans are missing while
        they start, and the robot's electronics may be powered after the PC.
        """
        while not all(self.ros.sensors()[k] for k in ('esp32', 'lidar')):
            await asyncio.sleep(0.5)
        self.mode_state = 'starting'

    async def _start_and_wait(self, name, cmd, ready, attempts=2, timeout=60.0):
        """
        Start a mode's processes and wait until ready() says so.

        Nav2's lifecycle bring-up occasionally loses a race with service
        discovery under load and aborts; a second start almost always works.
        ready(first_poll) is polled every 0.5 s; first_poll is True right
        after each (re)start.
        """
        for attempt in range(attempts):
            if attempt:
                self.ros.event('warn', 'Başlama alınmadı, yenidən cəhd edilir…')
                await asyncio.to_thread(self.procs.stop, name)
            self.procs.start(name, cmd)
            first = True
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline and self.procs.running(name):
                if ready(first):
                    return True
                first = False
                await asyncio.sleep(0.5)
        return False

    async def _bring_up_navigation(self, map_name):
        await self._wait_for_base()
        pose = self.store.last_pose(map_name)
        self.loc_confirmed = pose is not None
        if pose is None:
            # AMCL needs *some* pose before Nav2 finishes starting (the global
            # costmap gives up after ~20 s without map->odom); the operator
            # is asked to set the real one.
            pose = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        seen = {'amcl': 0}

        def ready(first):
            if first:
                seen['amcl'] = self.ros.amcl_count
            if self.ros.amcl_count == seen['amcl']:
                self.ros.set_initial_pose(pose['x'], pose['y'], pose['yaw'],
                                          0.3 if self.loc_confirmed else 1.0)
                return False
            return self.ros.nav_client.server_is_ready()

        cmd = ['ros2', 'launch', 'rover_bringup', 'nav2.launch.py',
               f'map:={self.store.map_yaml(map_name)}']
        if await self._start_and_wait('navigation', cmd, ready):
            self._start_map_updater()
            # The saved pose may be stale (robot pushed while off, pose saved
            # while AMCL drifted): check it against the scan, else search the map.
            self.mode_state = 'localizing'
            hint = (pose['x'], pose['y'], pose['yaw']) if self.loc_confirmed else None
            found = await self._scan_localize(hint)
            if found is None:  # no scan or map yet: one more try
                await asyncio.sleep(2.0)
                found = await self._scan_localize(hint)
            self.mode_state = 'ready'
            if found and found['trusted']:
                self._apply_localization(found)
                moved = math.hypot(found['x'] - pose['x'], found['y'] - pose['y'])
                self.ros.event('info', 'Naviqasiya hazırdır, mövqe skanla təsdiqləndi'
                               if hint and moved < 0.3 else
                               f'Naviqasiya hazırdır, mövqe skanla tapıldı '
                               f'({found["x"]:.2f}, {found["y"]:.2f})')
            elif hint and found and found['hint_hits'] >= 0.5:
                self.ros.event('warn', 'Naviqasiya hazırdır; saxlanmış mövqe skanla tam '
                               'təsdiqlənmədi, xəritədə yoxlayın')
            else:
                self.loc_confirmed = False
                self.ros.event('warn', 'Naviqasiya hazırdır, amma mövqe məlum deyil: '
                               'xəritədə təyin edin və ya "Mövqeyi tap" basın')
            return
        self.mode_state = 'error'
        self.ros.event('error', 'Naviqasiya başlamadı. "Naviqasiyanı yenidən başlat" basın. '
                       'Loq: ~/.rover/logs/navigation.log')

    # ---------------- localization from the scan ----------------

    async def _scan_localize(self, hint=None):
        """
        Find the robot on the map from the lidar alone (scan_match).

        The whole map is searched; hint (x, y, yaw), e.g. the saved pose,
        only settles look-alike places. Returns scan_match.localize_near's
        dict carried forward to where the robot is now, plus 'hint_hits'
        (how well the hint itself fits), or None.
        """
        ros = self.ros
        # Right after Nav2 (re)starts, its map may not have reached us yet: a
        # quick restart once searched with no map and gave up silently.
        deadline = time.monotonic() + 10.0
        while ros.map_msg is None and time.monotonic() < deadline:
            await asyncio.sleep(0.2)
        # merged scans smear while the robot moves: wait (briefly) for it to stand
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and (abs(ros.velocity[0]) > 0.02
                                               or abs(ros.velocity[1]) > 0.05):
            await asyncio.sleep(0.1)
        since = time.monotonic()
        got = None
        deadline = since + 5.0
        while time.monotonic() < deadline and (got is None or got[1] < 10):
            await asyncio.sleep(0.1)
            got = ros.lidar_points(since)
        odom_then = ros.odom_pose()
        with ros.lock:
            msg, version = ros.map_msg, ros.map_version
        if got is None or msg is None:
            why = 'no lidar scans' if got is None else 'no map yet'
            print(f'scan localization skipped: {why}', file=sys.stderr, flush=True)
            return None
        pts = scan_match.thin(got[0])
        clearance = max(0.15, self.robot_geometry['inscribed_radius'] - 0.05)

        def search():
            if self._loc_field[0] != version:
                info = msg.info
                self._loc_field = (version, scan_match.MapField(
                    info.resolution, info.width, info.height,
                    info.origin.position.x, info.origin.position.y, msg.data))
            field = self._loc_field[1]
            found = scan_match.localize_near(field, pts, hint, clearance)
            if found:
                found['hint_hits'] = field.hit_ratio(*hint, pts) if hint else 0.0
            return found

        try:
            found = await asyncio.to_thread(search)
        except Exception as e:  # noqa: B902 - localization must never stop navigation
            print(f'scan localization failed: {e!r}', file=sys.stderr, flush=True)
            return None
        odom_now = ros.odom_pose()
        if found and odom_then and odom_now:
            found['x'], found['y'], found['yaw'] = scan_match.carry(
                (found['x'], found['y'], found['yaw']),
                (odom_then['x'], odom_then['y'], odom_then['yaw']),
                (odom_now['x'], odom_now['y'], odom_now['yaw']))
        if found:
            print(f'scan localization: x {found["x"]:.2f} y {found["y"]:.2f} '
                  f'yaw {math.degrees(found["yaw"]):.0f} hits {found["hits"]:.2f} '
                  f'margin {found["margin"]:.3f} trusted {found["trusted"]} '
                  f'by_hint {found["by_hint"]} '
                  f'hint_hits {found["hint_hits"]:.2f}', file=sys.stderr, flush=True)
        return found

    def _apply_localization(self, found):
        self.ros.set_initial_pose(found['x'], found['y'], found['yaw'], 0.1, math.radians(5))
        self.loc_confirmed = True

    async def _relocalize(self):
        """Operator's "find my position": the scan first, turning in place only if that fails."""
        self.ros.event('info', 'Mövqe skanla axtarılır…')
        self.mode_state = 'localizing'
        try:
            found = await self._scan_localize()
        finally:
            if self.mode == 'navigation' and self.mode_state == 'localizing':
                self.mode_state = 'ready'
        if self.mode != 'navigation' or self.mode_state != 'ready':
            return
        if found and found['trusted']:
            self._apply_localization(found)
            self.ros.event('info', f'Mövqe tapıldı: ({found["x"]:.2f}, {found["y"]:.2f})')
        else:
            self.ros.event('warn', 'Skanla tapılmadı: yerində dönərək axtarılır')
            self.ros.relocalize()
            self.loc_confirmed = True

    async def _bring_up_mapping(self):
        await self._wait_for_base()

        def ready(_first):
            return self.ros.map_msg is not None and self.ros.nav_client.server_is_ready()

        cmd = ['ros2', 'launch', 'rover_bringup', 'mapping.launch.py']
        if await self._start_and_wait('mapping', cmd, ready):
            self.mode_state = 'ready'
            if self.explore_when_ready:
                self.explore_when_ready = False
                await asyncio.to_thread(self.set_explorer, True)
            else:
                self.ros.event('info', 'Xəritələmə hazırdır: robotu sürün və ya '
                               'avtonom kəşfi başladın')
            return
        self.mode_state = 'error'
        self.explore_when_ready = False
        self.ros.event('error', 'Xəritələmə başlamadı. Loq: ~/.rover/logs/mapping.log')

    def set_explorer(self, on):
        if on and not (self.mode == 'mapping' and self.mode_state == 'ready'):
            self.ros.event('error', 'Avtonom kəşf yalnız xəritələmə rejimində işləyir')
            return
        self.ros.cancel()
        self.explorer_on = on
        if on:
            self.ros.explore_status = 'starting'
            self.procs.start('explorer', ['ros2', 'run', 'rover_bringup', 'explorer'])
            self.ros.event('info', 'Avtonom kəşf başladı')
        else:
            # The explorer's own goal would keep the robot driving; cancel it
            # both before (stop now) and after (nothing sent while exiting).
            self.ros.cancel_everything()
            self.procs.stop('explorer')
            self.ros.cancel_everything()
            self.ros.explore_status = ''

    async def save_map(self, name, activate):
        if self.mode != 'mapping' or self.ros.map_msg is None:
            self.ros.event('error', 'Xəritəni yalnız xəritələmə rejimində saxlamaq olar')
            return False
        if not valid_name(name):
            self.ros.event('error', 'Ad yalnız hərf, rəqəm, _ və - ola bilər')
            return False
        pose = self.ros.robot_pose()
        cmd = ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f',
               self.store.map_prefix(name), '--ros-args', '-p', 'save_map_timeout:=10.0']
        result = await asyncio.to_thread(subprocess.run, cmd, capture_output=True, text=True,
                                         timeout=40)
        if result.returncode != 0 or name not in self.store.list_maps():
            self.ros.event('error', 'Xəritəni saxlamaq alınmadı')
            return False
        if pose:
            # The robot is exactly here in the new map; navigation can start
            # already localized instead of asking for a position.
            self.store.save_last_pose(name, pose['x'], pose['y'], pose['yaw'])
        # Tables the camera found while mapping belong to this map now.
        self.store.save_candidates(name, self.candidates)
        self.ros.event('info', f'Xəritə saxlanıldı: {name}')
        if activate:
            self.store.set('active_map', name)
            await self.set_mode('navigation')
        return True

    # ---------------- home (charging spot) ----------------

    def home(self):
        return self.store.home(self.store.settings['active_map'])

    def at_home(self):
        home, pose = self.home(), self.ros.robot_pose()
        return bool(home and pose
                    and math.hypot(pose['x'] - home['x'], pose['y'] - home['y']) < 0.3)

    def go_home(self):
        if self.mode != 'navigation' or self.mode_state != 'ready':
            self.ros.event('error', 'Evə qayıtmaq üçün naviqasiya rejimi hazır olmalıdır')
            return False
        home = self.home()
        if home is None:
            self.ros.event('error', 'Ev nöqtəsi təyin edilməyib (Ayarlar → Ev və şarj)')
            return False
        reasons = self.motion_blockers()
        if reasons:
            self.ros.event('error', readiness.refusal_text(reasons))
            return False
        return self.ros.goto(home['x'], home['y'], home['yaw'], 'Evə qayıdır', kind='home')

    def motion_blockers(self, need_localization=None, with_stop=True):
        """
        Why autonomous motion is impossible now ([] = it is possible).

        with_stop: count the operator's STOP too (the panel shows it on its own).
        """
        ros = self.ros
        if need_localization is None:
            need_localization = self.mode == 'navigation' and not self.external_nav
        with ros.lock:
            amcl = dict(ros.amcl) if ros.amcl else None
        return readiness.blockers(ros.sensors(), ros.people_source_alive(), ros.drive_fault,
                                  amcl, need_localization,
                                  operator_stop=self.operator_stop and with_stop,
                                  guard=self.guard_problems(),
                                  scan_confirmed=ros.localization_state() in ('good', 'corrected'))

    def guard_problems(self):
        """Why motion_guard holds every motion now (direction wrong, the guard gone)."""
        guard = self.ros.latest_guard()
        self.guard_seen = self.guard_seen or guard is not None
        return readiness.guard_problems(guard, self.guard_seen)

    def _watch_safety_inputs(self):
        """End a mission whose safety inputs stay gone: the robot must not resume by itself."""
        ros = self.ros
        active = ros.nav_active() or self.explorer_on
        lost = self.loss_watch.update(
            readiness.safety_blockers(ros.sensors(), ros.people_source_alive(), ros.drive_fault,
                                      guard=self.guard_problems()),
            active, time.monotonic())
        if lost is None:
            return False
        ros.cancel_everything()
        self.approach.cancel()
        ros.event('error', 'Tapşırıq ləğv edildi, robot dayandırıldı: ' + '; '.join(lost)
                  + '. Səbəb aradan qalxandan sonra tapşırığı yenidən verin.')
        return True

    def _check_auto_home(self):
        """Send the robot home when the PC battery runs low (once per 5 % step)."""
        b, s = self.battery, self.store.settings
        if b is None or b['plugged']:
            self.auto_home_level = None  # re-arm for the next discharge
            return
        if not s['auto_home'] or b['percent'] > s['auto_home_level']:
            return
        # The operator may send it out again on purpose; ask again only after
        # another 5 % is gone.
        if self.auto_home_level is not None and b['percent'] > self.auto_home_level - 5:
            return
        if self.mode != 'navigation' or self.mode_state != 'ready':
            return  # tried again once navigation is up
        if not self.loc_confirmed:
            # It does not know where it is: 'home' would be anywhere (2026-12-16
            # it set off by itself 2 s after the start, its place unknown).
            if not self.auto_home_refused:
                self.auto_home_refused = True
                self.ros.event('warn', f'Batareya {b["percent"]}%: robot evə getmir, çünki '
                                       'mövqeyi məlum deyil. Noutbuku şarja qoşun')
            return  # tried again once its place is known
        self.auto_home_refused = False
        self.auto_home_level = b['percent']
        with self.ros.lock:
            going_home = self.ros.nav['active'] and self.ros.nav['kind'] == 'home'
        if going_home or self.at_home():
            return
        self.ros.event('warn', f'Batareya {b["percent"]}%: robot evə qayıdır')
        self.go_home()

    async def activate_map(self, name):
        if name not in self.store.list_maps():
            return
        self.store.set('active_map', name)
        self.ros.event('info', f'Aktiv xəritə: {name}')
        await self.set_mode('navigation')

    # ---------------- periodic work ----------------

    async def joystick_loop(self):
        while True:
            fresh = time.monotonic() - self.joy_time < 0.4
            if fresh:
                v = self.joy[1] * clamp(self.store.settings['manual_speed'],
                                        *self.speed_range(MANUAL_SPEED_MIN))
                w = -self.joy[0] * MANUAL_MAX_TURN
                # "Forward" is the robot's front, where the camera looks: the
                # robot profile has motor_bridge turn the drive round if the
                # camera is on its back, so nothing is flipped here.
                self.ros.drive(v, w)
                self.driving = True
            elif self.driving:
                for _ in range(3):
                    self.ros.drive(0.0, 0.0)
                self.driving = False
            await asyncio.sleep(0.05)

    async def recovery_loop(self):
        """Drive a stalled-wheel recovery on (mark, back off, go again)."""
        while True:
            self.ros.recovery_tick()
            await asyncio.sleep(0.2)

    async def housekeeping_loop(self):
        last_trim = 0.0
        while True:
            await asyncio.sleep(2.0)
            if time.monotonic() - last_trim > 60.0:
                last_trim = time.monotonic()
                await asyncio.to_thread(self.procs.trim_logs)
            self.battery = read_battery()
            if self._watch_safety_inputs() and self.explorer_on:
                self.explorer_on = False
                await asyncio.to_thread(self.procs.stop, 'explorer')
            self._check_auto_home()
            if self.ros.drive_fault is not None and self.explorer_on:
                # A stopped drive can't explore; the explorer would keep sending goals.
                self.explorer_on = False
                await asyncio.to_thread(self.procs.stop, 'explorer')
            if self.explorer_on and self.ros.explore_status == 'done':
                self.explorer_on = False
                await asyncio.to_thread(self.procs.stop, 'explorer')
                name = datetime.now().strftime('xerite_%Y%m%d_%H%M')
                self.ros.event('info', 'Avtonom xəritələmə bitdi, saxlanılır...')
                # The robot is back at its start, which save_map records, so
                # navigation on the new map starts already localized.
                await self.save_map(name, activate=True)
            if self.mode == 'mapping' and self.explorer_on and not self.procs.running('explorer'):
                self.explorer_on = False
                self.ros.event('warn', 'Avtonom kəşf dayandı')
            if self.mode in ('navigation', 'mapping') and self.mode_state == 'ready' and \
                    not self.external_nav and not self.procs.running(self.mode):
                await self._mode_process_died()
            if self.mode == 'navigation' and self.mode_state == 'ready' and \
                    not self.external_nav and not self.procs.running('map_updater') and \
                    time.monotonic() - self.map_updater_started > 30.0:
                self.ros.get_logger().warn('map_updater stopped: starting it again')
                self._start_map_updater()
            self._remember_pose()
            self._check_lost()

    # Finding the robot again on one mission at most this many times: a hall
    # it keeps getting lost in needs a person (and a new map).
    LOST_TRIES = 2

    def _check_lost(self):
        """loc_keeper says the robot is lost on a trip: stop and find it from the scan."""
        if self.mode != 'navigation' or self.mode_state != 'ready' or self.external_nav or \
                (self.lost_task is not None and not self.lost_task.done()):
            return
        with self.ros.lock:
            driving = self.ros.nav['active']
        mission = self.ros.recovery.mission
        if not driving or mission is None or self.ros.recovery.busy() or \
                self.ros.localization_state() != 'lost':
            return
        if mission is not self.lost_mission:
            self.lost_mission, self.lost_tries = mission, 0
        self.lost_tries += 1
        self.lost_task = asyncio.create_task(self._find_lost_robot(mission))

    async def _find_lost_robot(self, mission):
        """
        Stop, find the robot on the map from the lidar alone, and go on.

        Driving on with a wrong position runs the traverse into walls and
        new things in the hall; the robot stops instead. The whole map is
        searched (where AMCL has it only settles look-alike places).
        """
        ros = self.ros
        ros.cancel(end_mission=False)
        if self.lost_tries > self.LOST_TRIES:
            ros.recovery.end_mission()
            self.loc_confirmed = False
            ros.event('error', f"Robot yenə yerini itirdi: {mission['label']} dayandırıldı. "
                               'Xəritədə yerini təyin edin və ya "Mövqeyi tap" basın.')
            return
        ros.event('warn', 'Robot yerini itirdi: dayandı, yerini skanla axtarır')
        with ros.lock:
            amcl = dict(ros.amcl) if ros.amcl else None
        hint = (amcl['x'], amcl['y'], amcl['yaw']) if amcl else None
        self.mode_state = 'localizing'
        try:
            found = await self._scan_localize(hint)
        finally:
            if self.mode == 'navigation' and self.mode_state == 'localizing':
                self.mode_state = 'ready'
        if self.mode != 'navigation' or self.mode_state != 'ready' or \
                ros.recovery.mission is not mission:
            return    # the operator did something else meanwhile
        if not (found and found['trusted']):
            ros.recovery.end_mission()
            self.loc_confirmed = False
            ros.event('error', f"Robot yerini skanla tapa bilmədi: {mission['label']} "
                               'dayandırıldı. Xəritədə yerini təyin edin və ya '
                               '"Mövqeyi tap" basın.')
            return
        count = ros.amcl_count
        self._apply_localization(found)
        deadline = time.monotonic() + 3.0
        while ros.amcl_count == count and time.monotonic() < deadline:
            await asyncio.sleep(0.1)
        await asyncio.sleep(1.0)   # loc_keeper's next look, on the new position
        ros._resume_mission(note=f'yeri tapıldı: ({found["x"]:.2f}, {found["y"]:.2f})')

    def _start_map_updater(self):
        """
        Follow new obstacles on the active map (rover_perception's map_updater).

        Its own process, not part of Nav2's launch: alive there it kept the
        launch running after Nav2 died, and the crash went unnoticed.
        """
        self.map_updater_started = time.monotonic()
        self.procs.start('map_updater', [
            'ros2', 'run', 'rover_perception', 'map_updater', '--ros-args', '-p',
            f"map_yaml:={self.store.map_yaml(self.store.settings['active_map'])}"])

    # Navigation restarts itself after a crash, at most this often: a fault that
    # keeps killing it must not turn into an endless restart loop.
    AUTO_RESTARTS, AUTO_RESTART_WINDOW = 3, 600.0

    async def _mode_process_died(self):
        """Nav2 (or mapping) exited on its own: restart navigation, else ask the operator."""
        self.ros.cancel_everything()
        now = time.monotonic()
        self.auto_restarts = [t for t in self.auto_restarts if now - t < self.AUTO_RESTART_WINDOW]
        if self.mode == 'navigation' and len(self.auto_restarts) < self.AUTO_RESTARTS:
            self.auto_restarts.append(now)
            self.ros.event('warn', 'Naviqasiya prosesi dayandı; avtomatik yenidən başladılır. '
                                   'Cari tapşırıq ləğv olundu.')
            # Starts Nav2 again and finds the robot from the lidar scan (the last
            # good pose, saved every couple of seconds, settles look-alike places).
            await self.set_mode('navigation')
            return
        self.mode_state = 'error'
        self.ros.event('error', 'Naviqasiya prosesi dayandı. "Naviqasiyanı yenidən başlat" basın.'
                       if self.mode == 'navigation' else
                       'Xəritələmə prosesi dayandı. Xəritələməni yenidən başladın.')

    def _remember_pose(self):
        if self.mode != 'navigation' or self.mode_state != 'ready':
            return
        with self.ros.lock:
            amcl = dict(self.ros.amcl) if self.ros.amcl else None
        if not amcl or amcl['std_xy'] > 0.5:
            return
        last = self.saved_pose
        if last and math.hypot(amcl['x'] - last[0], amcl['y'] - last[1]) < 0.05 and \
                abs(amcl['yaw'] - last[2]) < 0.05:
            return
        self.store.save_last_pose(self.store.settings['active_map'],
                                  amcl['x'], amcl['y'], amcl['yaw'])
        self.saved_pose = (amcl['x'], amcl['y'], amcl['yaw'])

    # ---------------- state out ----------------

    def state(self):
        ros = self.ros
        with ros.lock:
            nav = dict(ros.nav)
            last_goal = ros.last_goal
            traverse = ros.traverse
            amcl = dict(ros.amcl) if ros.amcl else None
            map_msg = ros.map_msg
            version = ros.map_version
        map_meta = None
        if map_msg is not None:
            info = map_msg.info
            map_meta = {'version': version, 'width': info.width, 'height': info.height,
                        'resolution': info.resolution,
                        'ox': info.origin.position.x, 'oy': info.origin.position.y}
        if ros.recovery.busy():
            # Between the stall and the mission sent again: still on the mission.
            nav['active'] = True
        pose = ros.robot_pose()
        active = self.store.settings['active_map']
        named_tables = self.store.tables(active) if self.mode != 'mapping' else {}
        return {
            't': 'state',
            'mode': self.mode, 'mode_state': self.mode_state,
            'pose': pose,
            'loc': ({'std_xy': round(amcl['std_xy'], 2),
                     'std_yaw': round(math.degrees(amcl['std_yaw']), 1)} if amcl else None),
            'loc_confirmed': self.loc_confirmed,
            'nav': nav,
            'last_goal': last_goal,
            # The straight legs it follows to the goal (map), while it drives.
            'traverse': ({k: traverse[k] for k in ('points', 'length', 'redrawn')}
                         if traverse and nav.get('active') else None),
            'explorer': {'on': self.explorer_on, 'status': ros.explore_status},
            'sensors': ros.sensors(),
            # Navigation (or mapping) is up but the robot may not move: why.
            'motion_blocked': (self.motion_blockers(with_stop=False)
                               if self.mode in ('navigation', 'mapping')
                               and self.mode_state == 'ready' else []),
            'versions': {'software': self.versions['software'],
                         'firmware': (ros.drive_status or {}).get('firmware'),
                         'python_env_ok': not self.versions['python_env']},
            'velocity': [round(ros.velocity[0], 2), round(ros.velocity[1], 2)],
            'operator_stop': self.operator_stop,
            # motion_guard: what it holds back, which sensor, direction check.
            'guard': ros.latest_guard(),
            # Where "forward" is: always the camera's side. motors_reversed:
            # motor_bridge drives the drive turned round (the camera is on its
            # back), as running; profile_reversed: as the saved profile says
            # (they differ until a restart applies it).
            'drive': {'motors_reversed': ros.drive_reversed,
                      'profile_reversed': self.robot_geometry['reverse_drive']},
            'speed': {'nav': self.store.settings['nav_speed'],
                      'manual': self.store.settings['manual_speed'],
                      'nav_range': self.speed_range(NAV_SPEED_MIN),
                      'manual_range': self.speed_range(MANUAL_SPEED_MIN)},
            'map': map_meta,
            'active_map': active,
            'maps': self.store.list_maps(),
            'tables': named_tables,
            'objects': (ros.latest_objects() or {}).get('objects', []),
            # New obstacles the map updater learned, where wheels stalled, what moves.
            'map_changes': ros.map_changes,
            'nearest': ros.latest_nearest(),
            'recovery': ({'state': ros.recovery.state, 'attempts': ros.recovery.attempts}
                         if ros.recovery.busy() else None),
            'perception': {'status': ros.perception_status,
                           # The collision monitor stops the robot without it.
                           'source_alive': ros.people_source_alive(),
                           'people_guard': self.store.settings['people_guard'],
                           'table_approach': self.store.settings['table_approach'],
                           'table_gap': self.store.settings['table_gap']},
            'people': self._people_state(),
            'candidates': [{k: round(c[k], 2) if isinstance(c[k], float) else c[k]
                            for k in ('id', 'x', 'y', 'r', 'n')}
                           for c in table_finder.offered(self.candidates, named_tables)],
            'home': self.home() if self.mode != 'mapping' else None,
            'battery': self.battery,
            'auto_home': {'on': self.store.settings['auto_home'],
                          'level': self.store.settings['auto_home_level']},
            'explore_pending': self.explore_when_ready,
            'scan': ros.scan_points('map'),
            'robot': {'footprint': self.robot_geometry['footprint'],
                      'wheels': self.robot_geometry['wheels'],
                      'wheel_radius': self.robot_geometry['wheel_radius'],
                      'wheel_width': self.robot['drive']['wheel_width'],
                      'pending_restart': self.robot != self.robot_running},
            # Nav2 calls a goal reached within this: the ring round the goal marker.
            'goal_tolerance': self.goal_tolerance,
        }

    # ---------------- object recognition ----------------

    def _people_state(self):
        """Say what the collision monitor is doing about people: '', 'slow' or 'wait'."""
        action, polygon = self.ros.monitor_state
        # CollisionMonitorState action_type: 1 stop, 2 slowdown, 3 approach, 4 limit.
        if polygon.startswith('PeopleApproach') and action in (1, 3, 4):
            return 'wait'  # heading into someone: braking while the path goes round them
        if polygon.startswith('PeopleSlowdown') and action in (2, 4):
            return 'slow'
        return ''

    def _switch_candidates(self, key, fresh=False):
        if self.cand_dirty:
            self.store.save_candidates(self.cand_key, self.candidates)
        self.cand_key = key
        self.candidates = [] if fresh else self.store.candidates(key)
        self.cand_dirty = fresh

    def _goal_problem(self, x, y):
        """Say why the robot can't go to (x, y) on the loaded map; None if it can (or no map)."""
        with self.ros.lock:
            grid = self.ros.map_msg
        if grid is None or self.mode != 'navigation':
            return None
        info = grid.info
        # The robot's half-length without the safety padding: closer than that
        # to a wall, its centre can't be there at all.
        clearance = self.robot_geometry['inscribed_radius'] - self.robot['safety']['padding']
        return goal_problem(info.resolution, info.width, info.height, info.origin.position.x,
                            info.origin.position.y, grid.data, x, y, clearance)

    def speed_range(self, lowest):
        """Get a speed slider's (min, max): max is the running stack's max_speed."""
        return (lowest, self.robot_running['drive']['max_speed'])

    def _robot_front(self):
        """Robot front (without the safety padding), in metres ahead of the rotation centre."""
        front = max(x for x, _ in self.robot_geometry['footprint'])
        return front - self.robot['safety']['padding']

    async def perception_loop(self):
        """Collect table sightings into candidates; save them now and then."""
        state = {'last': None}
        while True:
            await asyncio.sleep(0.25)
            try:
                self._collect_tables(state)
            except Exception as exc:  # noqa: BLE001 - one bad message must not end collection
                self.ros.get_logger().error(f'table candidates: {exc!r}')

    def _collect_tables(self, state):
        if self.cand_dirty and time.monotonic() - self.cand_saved > 10.0:
            table_finder.prune(self.candidates, time.time())
            self.store.save_candidates(self.cand_key, self.candidates)
            self.cand_dirty = False
            self.cand_saved = time.monotonic()
        objs = self.ros.latest_objects()
        if not objs or objs.get('t') == state['last'] or self.mode_state != 'ready':
            return
        state['last'] = objs.get('t')
        with self.ros.lock:
            amcl = dict(self.ros.amcl) if self.ros.amcl else None
        if self.mode == 'navigation' and (amcl is None or amcl['std_xy'] > 0.3):
            return  # not sure where we are: positions would be wrong
        robot = self.ros.robot_pose()
        if robot is None:
            return
        for o in objs.get('objects', []):
            if o['cls'] != 'table' or 'map' not in o or o.get('dist', 9.0) > 3.0:
                continue
            center, radius = table_finder.table_center(o['map'], (robot['x'], robot['y']),
                                                       o.get('width', 0.8))
            next_id = max((c['id'] for c in self.candidates), default=0) + 1
            table_finder.add_sighting(self.candidates, center, radius,
                                      (robot['x'], robot['y']), next_id, time.time())
            self.cand_dirty = True

    def _table_arrived(self, _label):
        """Hand a table goal Nav2 reached to the camera-guided approach (from the ROS thread)."""
        name, seq = self.pending_table, self.approach.seq
        if self.loop is None:
            self.ros.clear_destination()
            self.ros.event('info', f'Çatdı: Masa {name}')
            return
        self.loop.call_soon_threadsafe(
            lambda: asyncio.ensure_future(self.approach.run(name, seq)))

    # ---------------- robot profile ----------------

    def robot_info(self, profile, errors=()):
        d = robot_profile.derive(profile)
        keys = ('footprint', 'wheels', 'wheel_radius', 'size', 'inscribed_radius',
                'circumscribed_radius', 'inflation_radius', 'lidar', 'camera',
                'reverse_drive')
        return {'profile': profile, 'errors': list(errors),
                'derived': {k: d[k] for k in keys},
                'pending_restart': self.robot != self.robot_running,
                'can_restart': in_rover_service()}

    def update_robot(self, data, save, apply):
        """Validate (preview), optionally save, optionally restart to apply."""
        profile, errors = robot_profile.validate(data)
        if errors or not save:
            return self.robot_info(profile, errors)
        robot_profile.save(profile)
        self.robot = profile
        self.robot_geometry = robot_profile.derive(profile)
        self.ros.event('info', 'Robot quruluşu yadda saxlanıldı')
        if apply:
            self.restart_robot()
        return self.robot_info(profile)

    def restart_robot(self):
        """Restart the whole stack so launch files pick up the new profile."""
        if not in_rover_service():  # e.g. started by hand from a terminal
            self.ros.event('warn', 'Tətbiq etmək üçün sistemi əl ilə yenidən başladın')
            return
        self.ros.cancel_everything()
        for _ in range(3):
            self.ros.drive(0.0, 0.0)
        self.ros.event('warn', 'Robot yenidən başladılır (~20 saniyə)…')
        # --no-block: systemd queues the restart (which stops this process
        # too); the delay lets the event above reach the browsers first.
        asyncio.get_running_loop().call_later(1.0, lambda: subprocess.Popen(
            ['systemctl', '--user', '--no-block', 'restart', 'rover'], start_new_session=True))

    def wifi_change(self, what):
        """
        Switch the robot's Wi-Fi ('mode robot', 'mode auto', 'probe').

        Returns the text to show, and whether it was done. Never while the
        robot moves: the switch cuts every phone off for a while, the
        operator's STOP button with them.
        """
        state = wifi_state()
        if state is None:
            return False, 'Wi-Fi idarəsi işləmir (rover-wifi xidməti)'
        if self.ros.nav_active() or self.explorer_on or time.monotonic() - self.joy_time < 1.0:
            return False, 'Robot hərəkətdədir: Wi-Fi-ı robot dayandıqdan sonra dəyişin'
        wifi_request(what)
        ssid = state.get('ssid', '')
        if what == 'mode robot':
            return True, (f'Robot öz Wi-Fi-ını açır: {ssid}. Telefonu bu şəbəkəyə qoşun, '
                          f'panel ünvanı http://{state.get("address")}:{self.port}')
        return True, ('Robot tanış Wi-Fi axtarır; 45 saniyədə tapmasa, öz Wi-Fi-ını '
                      f'yenidən açacaq ({ssid})')

    def camera_jpeg(self, kind):
        self.ros.want_camera(kind)
        msg = self.ros.camera_msgs.get(kind)
        if msg is None:
            return None
        cached = self._camera_cache.get(kind)
        if cached is None or cached[0] is not msg:
            cached = (msg, encode_camera(msg, kind))
            self._camera_cache[kind] = cached
        return cached[1]

    def map_png(self):
        with self.ros.lock:
            msg, version = self.ros.map_msg, self.ros.map_version
        if msg is None:
            return None
        if self._map_png_cache[0] != version:
            self._map_png_cache = (version, render_map_png(msg))
        return self._map_png_cache[1]

    async def broadcast_loop(self):
        while True:
            await asyncio.sleep(0.2)
            if not self.clients:
                self.ros.events.clear()
                continue
            messages = [to_json(self.state())]
            while self.ros.events:
                level, text = self.ros.events.popleft()
                messages.append(to_json({'t': 'event', 'level': level, 'text': text}))
            for ws in list(self.clients):
                try:
                    for m in messages:
                        await ws.send_str(m)
                except (ConnectionResetError, RuntimeError):
                    self.clients.discard(ws)

    # ---------------- commands from the browser ----------------

    async def handle(self, cmd):
        name = cmd.get('cmd')
        ros = self.ros
        tables_map = self.store.settings['active_map']
        if name not in UNJOURNALED and ros.journal is not None:
            ros.journal.write('command', **{k: v for k, v in cmd.items() if k != 'key'})
        moving_joy = name == 'joy' and (abs(float(cmd.get('x', 0))) > 0.05
                                        or abs(float(cmd.get('y', 0))) > 0.05)
        if moving_joy or name in ('stop', 'cancel', 'goto', 'goto_table', 'route',
                                  'route_tables', 'home_go', 'set_pose', 'relocalize', 'mode',
                                  'restart', 'explore'):
            self.approach.cancel()
        if self.mode_state == 'localizing' and \
                name in ('goto', 'goto_table', 'route', 'route_tables', 'home_go'):
            ros.event('warn', 'Mövqe yoxlanılır: bir neçə saniyə gözləyin')
            return
        # home_go is checked in go_home (the automatic trip home goes there too).
        if name in ('goto', 'goto_table', 'route', 'route_tables', 'relocalize') or \
                (name == 'explore' and cmd.get('on')):
            reasons = self.motion_blockers(None if name != 'explore' else False)
            if reasons:
                ros.event('error', readiness.refusal_text(reasons))
                return

        if name == 'joy':
            x, y = clamp(cmd.get('x', 0), -1, 1), clamp(cmd.get('y', 0), -1, 1)
            if self.operator_stop:
                if (abs(x) > 0.05 or abs(y) > 0.05) and time.monotonic() - self._stop_said > 3.0:
                    self._stop_said = time.monotonic()
                    ros.event('warn', 'STOP basılıb: hərəkət üçün əvvəl "Davam et" basın')
                return
            if abs(x) > 0.05 or abs(y) > 0.05:
                # Operator takes over: autonomy yields immediately.
                if ros.nav_active():
                    ros.cancel()
                    ros.event('warn', 'Manual idarə: avtonom hərəkət dayandırıldı')
                if self.explorer_on:
                    await asyncio.to_thread(self.set_explorer, False)
            self.joy, self.joy_time = (x, y), time.monotonic()
        elif name == 'stop':
            # Held until "Davam et": motion_guard passes nothing to the motors.
            self.operator_stop = True
            ros.set_operator_stop(True)
            self.joy, self.joy_time = (0.0, 0.0), 0.0
            ros.cancel_everything()
            for _ in range(3):
                ros.drive(0.0, 0.0)
            ros.event('warn', 'STOP: robot dayandırıldı. Yenidən hərəkət üçün "Davam et" basın')
            if self.explorer_on:
                await asyncio.to_thread(self.set_explorer, False)
        elif name == 'resume':
            if self.operator_stop:
                # A joystick input from before the STOP must not drive it now:
                # only a fresh one (sent every 100 ms while held) does.
                self.joy, self.joy_time = (0.0, 0.0), 0.0
                self.operator_stop = False
                ros.set_operator_stop(False)
                ros.event('info', 'Hərəkətə icazə verildi (maneə qoruması işləyir)')
        elif name == 'cancel':
            # The navigation bar's "Ləğv et": the mission ends, nothing is held.
            ros.cancel_everything()
            for _ in range(3):
                ros.drive(0.0, 0.0)
            ros.event('info', 'Tapşırıq ləğv edildi')
            if self.explorer_on:
                await asyncio.to_thread(self.set_explorer, False)
        elif name == 'orientation':
            # An old page: the panel's forward/backward switch is gone.
            self.ros.event('warn', '"İrəli" həmişə kameranın baxdığı tərəfdir. Dəyişmək üçün '
                           'kameranın yerini qeyd edin: Ayarlar → Robot → Kamera')
        elif name == 'goto':
            x, y = float(cmd['x']), float(cmd['y'])
            problem = self._goal_problem(x, y)
            if problem:
                ros.event('error', f'Hədəf qəbul edilmədi: ({x:.2f}, {y:.2f}) {problem}')
                return
            yaw = float(cmd['yaw']) if cmd.get('yaw') is not None else ros.goal_yaw(x, y)
            ros.goto(x, y, yaw, cmd.get('label') or f'({x:.2f}, {y:.2f})')
        elif name == 'goto_table':
            t = self.store.tables(tables_map).get(cmd.get('name'))
            if t:
                self.pending_table = cmd['name']
                ros.goto(t['x'], t['y'], t['yaw'], table_label(cmd['name']), kind='table')
        elif name == 'route':
            points = [(float(p[0]), float(p[1]),
                       None if len(p) < 3 or p[2] is None else float(p[2]))
                      for p in cmd.get('points', [])]
            bad = [(k + 1, problem) for k, (x, y, _) in enumerate(points)
                   if (problem := self._goal_problem(x, y))]
            if bad:
                k, problem = bad[0]
                ros.event('error', f'Marşrut qəbul edilmədi: {k}-ci nöqtə {problem}')
                return
            if points:
                ros.route(points, int(cmd.get('loops', 0)), f'Marşrut ({len(points)} nöqtə)')
        elif name == 'route_tables':
            tables = self.store.tables(tables_map)
            names = [n for n in cmd.get('names', []) if n in tables]
            points = [(tables[n]['x'], tables[n]['y'], tables[n]['yaw']) for n in names]
            if points:
                ros.route(points, int(cmd.get('loops', 0)), 'Masalar: ' + ', '.join(names))
        elif name == 'set_pose':
            if self.mode != 'navigation':
                ros.event('error', 'Mövqe yalnız naviqasiya rejimində təyin olunur')
                return
            ros.cancel()
            ros.set_initial_pose(float(cmd['x']), float(cmd['y']), float(cmd['yaw']))
            self.loc_confirmed = True
            ros.event('info', 'Mövqe təyin edildi')
        elif name == 'relocalize':
            if self.mode == 'navigation' and self.mode_state == 'ready' and \
                    not (self.loc_task and not self.loc_task.done()):
                ros.cancel()
                self.loc_task = asyncio.create_task(self._relocalize())
        elif name == 'speed':
            if 'nav' in cmd:
                v = round(clamp(cmd['nav'], *self.speed_range(NAV_SPEED_MIN)), 3)
                self.store.set('nav_speed', v)
                ros.nav_speed = v
            if 'manual' in cmd:
                self.store.set('manual_speed',
                               round(clamp(cmd['manual'], *self.speed_range(MANUAL_SPEED_MIN)), 3))
        elif name == 'mode':
            if cmd.get('mode') in ('navigation', 'mapping', 'idle'):
                await self.set_mode(cmd['mode'], explore=bool(cmd.get('explore')))
                if self.explore_when_ready:
                    ros.event('info', 'Avtonom xəritələmə başlayır: robot hazır olan kimi '
                              'özü hərəkət edəcək')
        elif name == 'home_go':
            self.go_home()
        elif name == 'wifi':
            what = 'probe' if cmd.get('probe') else f'mode {cmd.get("mode")}'
            if what not in ('probe', 'mode robot', 'mode auto'):
                raise ValueError('wifi: mode robot|auto or probe')
            done, text = self.wifi_change(what)   # a small file each way: no thread
            ros.event('warn' if done else 'error', text)
        elif name in ('home_set', 'home_set_here'):
            if self.mode != 'navigation' or not tables_map:
                ros.event('error', 'Ev nöqtəsi naviqasiya rejimində təyin olunur')
                return
            if name == 'home_set_here':
                pose = ros.robot_pose()
                if pose is None:
                    ros.event('error', 'Robotun mövqeyi məlum deyil')
                    return
                x, y, yaw = pose['x'], pose['y'], pose['yaw']
            else:
                x, y = float(cmd['x']), float(cmd['y'])
                yaw = float(cmd['yaw']) if cmd.get('yaw') is not None else \
                    math.radians(float(cmd.get('yaw_deg') or 0.0))
            self.store.set_home(tables_map, x, y, yaw)
            ros.event('info', f'Ev nöqtəsi yadda saxlanıldı ({x:.2f}, {y:.2f})')
        elif name == 'auto_home':
            if 'on' in cmd:
                self.store.set('auto_home', bool(cmd['on']))
            if 'level' in cmd:
                self.store.set('auto_home_level', int(clamp(cmd['level'], 10, 60)))
            self.auto_home_level = None
        elif name == 'restart':
            await self.set_mode(self.mode if self.mode != 'idle' else 'navigation')
        elif name == 'explore':
            await asyncio.to_thread(self.set_explorer, bool(cmd.get('on')))
        elif name == 'save_map':
            await self.save_map(cmd.get('name', ''), bool(cmd.get('activate')))
        elif name == 'activate_map':
            await self.activate_map(cmd.get('name', ''))
        elif name in ('table_set', 'table_here'):
            tname = str(cmd.get('name', '')).strip()
            if not tname or len(tname) > 30 or not tables_map:
                ros.event('error', 'Masa adı düzgün deyil')
                return
            if name == 'table_here':
                pose = ros.robot_pose()
                if pose is None:
                    ros.event('error', 'Robotun mövqeyi məlum deyil')
                    return
                x, y, yaw = pose['x'], pose['y'], pose['yaw']
            else:
                x, y = float(cmd['x']), float(cmd['y'])
                yaw = math.radians(float(cmd.get('yaw_deg') or 0.0))
            self.store.set_table(tables_map, tname, x, y, yaw)
            ros.event('info', f'Masa yadda saxlanıldı: {tname} ({x:.2f}, {y:.2f})')
        elif name == 'map_changes':
            what = {'all': 'clear', 'learned': 'clear_learned', 'bumps': 'clear_bumps'}.get(
                cmd.get('clear'))
            if what is not None:
                ros.clear_map_changes(what)
                ros.event('info', {'clear': 'Öyrənilmiş maneələr və ilişmə yerləri silindi',
                                   'clear_learned': 'Öyrənilmiş maneələr silindi',
                                   'clear_bumps': 'İlişmə yerləri silindi'}[what])
        elif name == 'perception':
            if 'people_guard' in cmd:
                self.store.set('people_guard', bool(cmd['people_guard']))
                ros.set_people_guard(self.store.settings['people_guard'])
            if 'table_approach' in cmd:
                self.store.set('table_approach', bool(cmd['table_approach']))
            if 'table_gap' in cmd:
                self.store.set('table_gap', round(clamp(
                    cmd['table_gap'], robot_profile.TABLE_GAP_MIN, 0.6), 3))
        elif name == 'candidate_accept':
            tname = str(cmd.get('name', '')).strip()
            cand = next((c for c in self.candidates if c['id'] == cmd.get('id')), None)
            if cand is None or not tname or len(tname) > 30 or self.mode != 'navigation':
                ros.event('error', 'Masa saxlanılmadı (ad və naviqasiya rejimi lazımdır)')
                return
            x, y, yaw = table_finder.approach_pose(cand, self._robot_front())
            self.store.set_table(tables_map, tname, x, y, yaw, center=(cand['x'], cand['y']))
            self.candidates.remove(cand)
            self.cand_dirty = True
            ros.event('info', f'Masa yadda saxlanıldı: {tname}')
        elif name == 'candidate_dismiss':
            for c in self.candidates:
                if c['id'] == cmd.get('id'):
                    c['dismissed'] = True
                    self.cand_dirty = True
        elif name == 'table_delete':
            tname = cmd.get('name')
            if tname in self.store.tables(tables_map):
                self.store.delete_table(tables_map, tname)
                ros.event('info', f'Masa silindi: {tname}')


# ---------------- HTTP / WebSocket ----------------

def build_app(ctrl):
    key = ctrl.store.settings['access_key']

    def is_local(request):
        return request.remote in ('127.0.0.1', '::1')

    key_fails = {}   # remote address -> [monotonic times of wrong keys]
    seen = {}        # (remote address, how) -> monotonic time last logged

    def note_access(request, how):
        """
        Log who reaches the panel from the network, and how (each at most every 10 min).

        On a new Wi-Fi the first question is whether the phone reached the
        robot at all (2026-12-10 evening: nothing in any log told).
        """
        remote, now = request.remote or '?', time.monotonic()
        if now - seen.get((remote, how), -1e9) < 600:
            return
        seen[(remote, how)] = now
        ctrl.ros.get_logger().info(f'panel opened from {remote} as {request.host} ({how})')
        if ctrl.ros.journal is not None:
            ctrl.ros.journal.write('access', remote=remote, host=request.host, result=how)

    def locked_out(remote):
        now = time.monotonic()
        recent = [t for t in key_fails.get(remote, []) if now - t < KEY_FAIL_WINDOW]
        key_fails[remote] = recent
        return len(recent) >= KEY_FAILS

    @web.middleware
    async def security_headers(request, handler):
        resp = await handler(request)
        resp.headers.setdefault('X-Content-Type-Options', 'nosniff')
        resp.headers.setdefault('X-Frame-Options', 'DENY')
        # The first visit's URL carries the access key: never send it on.
        resp.headers.setdefault('Referrer-Policy', 'no-referrer')
        return resp

    @web.middleware
    async def auth(request, handler):
        if request.path in ('/qr', '/qr.svg', '/qr.json', '/qr/wifi') and is_local(request):
            return await handler(request)
        remote = request.remote or ''
        if 'key' in request.query and not is_local(request):
            if locked_out(remote):
                return web.Response(status=429, text='Too many wrong keys; try again later.')
            if not secrets.compare_digest(request.query.get('key', ''), key):
                key_fails.setdefault(remote, []).append(time.monotonic())
                ctrl.ros.get_logger().warning(f'wrong panel key from {remote}')
                if ctrl.ros.journal is not None:
                    ctrl.ros.journal.write('auth', result='wrong key', remote=remote)
        if secrets.compare_digest(request.query.get('key', ''), key):
            if not is_local(request):
                note_access(request, 'key')
            resp = web.HTTPFound(request.path)
            resp.set_cookie(COOKIE, key, max_age=365 * 24 * 3600, httponly=True, samesite='Strict')
            resp.headers['Cache-Control'] = 'no-store'
            resp.headers['Referrer-Policy'] = 'no-referrer'
            raise resp
        if is_local(request):
            return await handler(request)
        if secrets.compare_digest(request.cookies.get(COOKIE, ''), key):
            note_access(request, 'cookie')
            return await handler(request)
        note_access(request, 'no key')
        # The key cookie belongs to the address it was given on: a new Wi-Fi
        # gives the robot a new IP, and the phone has no key for it.
        return web.Response(status=401, content_type='text/html', text=(
            '<meta name="viewport" content="width=device-width,initial-scale=1">'
            '<body style="font-family:sans-serif;padding:2em;text-align:center">'
            '<h2>Giriş yoxdur</h2><p>Robotun ekranındakı QR kodu telefonla skan edin.</p>'
            '<p style="color:#666">Robot başqa Wi-Fi-a qoşulubsa, ünvanı dəyişib: QR kod '
            'yenisini göstərir.</p>'))

    async def index(_request):
        return web.Response(text=index_html(), content_type='text/html',
                            headers={'Cache-Control': 'no-cache'})

    async def map_png(_request):
        png = await asyncio.to_thread(ctrl.map_png)
        if png is None:
            raise web.HTTPNotFound()
        return web.Response(body=png, content_type='image/png',
                            headers={'Cache-Control': 'no-store'})

    async def robot_get(_request):
        return web.json_response(ctrl.robot_info(ctrl.robot))

    async def robot_post(request):
        try:
            body = await request.json()
        except ValueError:
            raise web.HTTPBadRequest()
        if not isinstance(body, dict) or not isinstance(body.get('profile'), dict):
            raise web.HTTPBadRequest(text='"profile" (object) required')
        return web.json_response(ctrl.update_robot(
            body.get('profile'), bool(body.get('save')), bool(body.get('apply'))))

    async def camera(request):
        kind = request.query.get('kind', 'color')
        if kind not in ('color', 'depth'):
            raise web.HTTPBadRequest()
        jpeg = await asyncio.to_thread(ctrl.camera_jpeg, kind)
        if jpeg is None:
            # First request after idle: the subscription is being set up.
            return web.Response(status=503, headers={'Retry-After': '1'})
        return web.Response(body=jpeg, content_type='image/jpeg',
                            headers={'Cache-Control': 'no-store'})

    def qr_url():
        return f'http://{lan_ips()[0]}:{ctrl.port}/?key={key}'

    async def qr_svg(request):
        text = qr_url()
        if request.query.get('what') == 'wifi':   # joins the robot's own Wi-Fi
            wifi = wifi_state()
            if wifi is None:
                raise web.HTTPNotFound(text='the Wi-Fi keeper is not running')
            text = wifi_qr_text(wifi['ssid'], wifi['password'])
        img = qrcode.make(text, image_factory=qrcode.image.svg.SvgPathImage, border=2)
        return web.Response(body=img.to_string(), content_type='image/svg+xml',
                            headers={'Cache-Control': 'no-store'})

    def stable_url():
        host = stable_host()
        return f'http://{host}:{ctrl.port}' if host else None

    async def stable(_request):
        # Signed in already (auth above): hand the key over to the address that
        # stays the same on every Wi-Fi, where it becomes that address's cookie.
        url = stable_url()
        if url is None:
            raise web.HTTPNotFound(text='mDNS (avahi-daemon) is not running')
        resp = web.HTTPFound(f'{url}/?key={key}')
        resp.headers['Cache-Control'] = 'no-store'
        raise resp

    async def qr_status(_request):
        wifi = wifi_state()
        if wifi is not None:
            # The panel on the robot's own Wi-Fi, key included: a signed-in
            # phone opens it after joining that network (cookies are per address).
            wifi['panel'] = f'http://{wifi.get("address")}:{ctrl.port}/?key={key}'
        return web.json_response({
            'urls': [f'http://{ip}:{ctrl.port}' for ip in lan_ips() if not ip.startswith('127.')],
            'stable': stable_url(), 'wifi': wifi,
            'mode': ctrl.mode, 'mode_state': ctrl.mode_state, 'sensors': ctrl.ros.sensors(),
        }, headers={'Cache-Control': 'no-store'})

    async def kiosk_wifi(request):
        # W W on the robot's own keyboard: the way out when the site's Wi-Fi
        # keeps phones from reaching the robot (and so from the panel). Only
        # the robot's screen: a page from elsewhere can't send this header
        # without a CORS preflight, which is never answered.
        if not is_local(request) or request.headers.get('X-Rover-Kiosk') != '1':
            raise web.HTTPForbidden()
        # As the screen says: not on the robot's Wi-Fi -> open it; on it -> back
        # to a known network (auto mode; or look again if auto opened it).
        wifi = wifi_state() or {}
        if wifi.get('link') != 'robot':
            what = 'mode robot'
        else:
            what = 'mode auto' if wifi.get('mode') == 'robot' else 'probe'
        if ctrl.ros.journal is not None:
            ctrl.ros.journal.write('command', cmd='wifi', request=what, source='robot screen')
        done, text = ctrl.wifi_change(what)
        if done:
            ctrl.ros.event('warn', f'Robotun ekranından: {text}')
        return web.json_response({'done': done, 'text': text})

    async def qr_page(_request):
        # The robot's own full-screen display. It polls /qr.json rather than
        # reloading, so it rides out server restarts and follows the IP when
        # Wi-Fi comes up late or changes.
        return web.Response(content_type='text/html', text=QR_PAGE)

    async def ws_handler(request):
        # A page from another site, open on a staff phone, must not drive the
        # robot through that phone's cookie.
        origin = request.headers.get('Origin')
        if origin and origin.split('://', 1)[-1] != request.host:
            ctrl.ros.get_logger().warning(f'websocket from foreign origin {origin!r} refused')
            raise web.HTTPForbidden(text='foreign origin')
        ws = web.WebSocketResponse(heartbeat=10)
        await ws.prepare(request)
        ctrl.clients.add(ws)
        try:
            await ws.send_str(to_json(ctrl.state()))
            async for msg in ws:
                if msg.type != WSMsgType.TEXT:
                    continue
                try:
                    await ctrl.handle(json.loads(msg.data))
                except (KeyError, ValueError, TypeError, AttributeError) as exc:
                    ctrl.ros.event('error', f'Yanlış əmr: {exc}')
                except Exception:  # noqa: B902 - a bug must not drop the operator's connection
                    ctrl.ros.get_logger().error(
                        f'command {msg.data[:200]!r} failed:\n{traceback.format_exc()}')
                    ctrl.ros.event('error',
                                   'Əmr yerinə yetirilə bilmədi (daxili xəta, loqa yazıldı)')
        finally:
            ctrl.clients.discard(ws)
            # A phone that drops off Wi-Fi mid-drive must not leave the robot
            # rolling on its last joystick input.
            ctrl.joy_time = 0.0
        return ws

    async def journal_get(request):
        journal = ctrl.ros.journal
        day = request.query.get('day')
        if day is None:
            return web.json_response({'days': journal.days() if journal else []})
        path = journal.path(day) if journal else None
        if path is None:
            raise web.HTTPNotFound(text='no journal for that day')
        return web.FileResponse(path, headers={
            'Content-Type': 'application/x-ndjson; charset=utf-8',
            'Content-Disposition': f'attachment; filename="rover-journal-{day}.jsonl"'})

    app = web.Application(middlewares=[security_headers, auth])
    app.router.add_get('/', index)
    app.router.add_get('/api/journal', journal_get)
    app.router.add_get('/ws', ws_handler)
    app.router.add_get('/api/map.png', map_png)
    app.router.add_get('/api/camera.jpg', camera)
    app.router.add_get('/api/robot', robot_get)
    app.router.add_post('/api/robot', robot_post)
    app.router.add_get('/qr', qr_page)
    app.router.add_get('/qr.svg', qr_svg)
    app.router.add_get('/qr.json', qr_status)
    app.router.add_post('/qr/wifi', kiosk_wifi)
    app.router.add_get('/stable', stable)
    app.router.add_static('/static/', STATIC_DIR)
    app.on_response_prepare.append(revalidate_static)
    app['qr_url'] = qr_url
    app['stable_url'] = stable_url
    return app


def record_versions(ctrl):
    """Software version and Python environment: logged, journalled, shown on the panel."""
    ros = ctrl.ros
    software = versions.software_version(versions.workspace_of(get_package_prefix('rover_web')))
    problems = versions.python_env_problems(PYTHON_LOCK)
    ctrl.versions = {'software': software, 'python_env': problems}
    env = 'as locked' if not problems else 'NOT as locked: ' + '; '.join(problems)
    ros.get_logger().info(f'software version {software}; Python packages {env}')
    if ros.journal is not None:
        ros.journal.write('start', software=software, python_env=problems or 'as locked',
                          python=sys.version.split()[0],
                          user_site=os.environ.get('PYTHONUSERBASE', '~/.local'))
    if problems:
        ros.event('error', 'Robotun Python paketləri sınaqdan keçmiş versiyalardan fərqlidir ('
                  + '; '.join(problems) + '). Bax: tools/python_env/robot_pip.sh')


def main():
    rclpy.init(args=sys.argv, signal_handler_options=SignalHandlerOptions.NO)
    ros = RosSide()
    # Single-threaded: the callbacks are short and never block, and rclpy's
    # MultiThreadedExecutor busy-spins (it took a whole core, starving Nav2's
    # controller to 5-8 Hz; measured 122 % vs 21 % CPU for the same load).
    executor = SingleThreadedExecutor()
    executor.add_node(ros)
    threading.Thread(target=spin_forever, args=(executor, ros.get_logger()), daemon=True).start()

    store = Store(SEED_MAP)
    ros.journal = EventLog(str(store.logs_dir.parent / 'journal'))
    procs = ProcessManager(str(store.logs_dir), ros.get_logger())
    port = ros.get_parameter('port').value
    ctrl = Controller(ros, store, procs, port)
    app = build_app(ctrl)

    async def on_startup(_app):
        ctrl.loop = asyncio.get_running_loop()
        await asyncio.to_thread(record_versions, ctrl)
        ros.set_people_guard(store.settings['people_guard'])
        # A STOP held by a previous run of this server is not carried over.
        ros.set_operator_stop(False)
        # A destination left by a previous run (crash mid-trip) must not keep
        # people near it hidden from the collision monitor.
        ros.clear_destination()
        for loop_fn in (ctrl.joystick_loop, ctrl.broadcast_loop, ctrl.housekeeping_loop,
                        ctrl.perception_loop, ctrl.recovery_loop):
            asyncio.create_task(supervised(loop_fn.__name__, loop_fn, ros.get_logger()))

        start_mode = ros.get_parameter('start_mode').value

        async def start_default_mode():
            await asyncio.sleep(1.0)  # let ROS discovery settle; set_mode waits for the sensors
            if ctrl.mode_task is not None:
                return  # an operator already picked a mode; don't undo it
            if start_mode == 'navigation' and not store.settings['active_map']:
                await ctrl.set_mode('idle')
            elif start_mode in ('navigation', 'mapping', 'idle'):
                await ctrl.set_mode(start_mode)
            else:
                ctrl.mode, ctrl.mode_state = 'navigation', 'ready'
                ctrl.external_nav = True
        asyncio.create_task(start_default_mode())

        qr = qrcode.QRCode(border=1)
        qr.add_data(app['qr_url']())
        out = io.StringIO()
        qr.print_ascii(out=out)
        same_everywhere = app['stable_url']()
        ros.get_logger().info(f'Control panel: {app["qr_url"]()}'
                              + (f'  (on any Wi-Fi: {same_everywhere})' if same_everywhere else '')
                              + f'\n{out.getvalue()}')

    async def on_cleanup(_app):
        for _ in range(3):
            ros.drive(0.0, 0.0)
        await asyncio.to_thread(procs.stop_all)
        executor.shutdown(timeout_sec=2.0)
        if ros.journal is not None:
            ros.journal.write('stop')
            ros.journal.close()
        ros.destroy_node()
        rclpy.try_shutdown()

    app.on_startup.append(on_startup)
    app.on_cleanup.append(on_cleanup)
    web.run_app(app, host='0.0.0.0', port=port, print=None)


if __name__ == '__main__':
    main()
