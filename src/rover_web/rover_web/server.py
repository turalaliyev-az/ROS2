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
from pathlib import Path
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
from rover_web.goal_check import goal_problem, narrowest_on_the_way, place_to_stand
from rover_web.processes import ProcessManager
from rover_web.ros_side import MANUAL_MAX_TURN, RosSide
from rover_web.store import ROOT, Store, valid_name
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
# Commands about delivery orders, passed on to rover_orders' orders_node.
ORDER_COMMANDS = {'order_new', 'order_cancel', 'order_loaded', 'order_taken', 'order_code',
                  'order_pause', 'order_resume'}
TRACK_COMMANDS = {'track_record', 'track_finish', 'track_save', 'track_discard', 'track_delete',
                  'track_sides', 'track_go', 'track_resume', 'track_forget'}
POINT_COMMANDS = {'point_start', 'point_finish', 'point_here', 'point_undo', 'point_delete',
                  'point_rename', 'point_clear'}
# Commands that send the robot off by itself.
GO_COMMANDS = {'goto', 'goto_table', 'route', 'route_tables', 'point_go', 'point_route'}
# Slowest settings of the speed sliders; the top is the robot profile's
# max_speed (5 km/h by default), the same for manual and autonomous driving.
NAV_SPEED_MIN = 0.08     # m/s: the loaded wheels stick-slip below this
MANUAL_SPEED_MIN = 0.05  # m/s

# Room (m) a gap must leave on each side of the padded outline for the robot to
# be sent into it: its own place is known to 2-5 cm (simulation, 2026-12-28).
SIDE_ROOM = 0.05

# A trip for an order that ended without a word (Nav2 refused the goal, the robot
# lost its place) counts as interrupted after this long.
TRIP_SILENT_S = 5.0

# A panel that takes no data for this long is cut off (its page reconnects).
SEND_TIMEOUT_S = 5.0

# The PC counts as "on its battery" after this long without the charger. On the
# robot the charger is a converter on the 24 V battery, and it drops out for up
# to 12 s (2026-12-23: five times in 40 min); one such moment at 7 % sent the
# robot home among people.
ON_BATTERY_S = 30.0
# The robot's own 24 V battery: the ESP32 stops the motors below 21.0 V
# (HOVER_BATT_LOW_CV). Fed from it, the PC took it from 21.5 to 21.0 V in half
# an hour, standing still.
ROBOT_BATTERY_LOW_V = 21.5
ROBOT_BATTERY_FELL_V = 21.7    # seen this high before: it ran down while in use
ROBOT_BATTERY_OK_V = 22.0      # charged again: the next low counts again
ROBOT_BATTERY_LOW_S = 10.0     # accelerating pulls the voltage down for a moment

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
#order{position:fixed;inset:0;z-index:10;background:#0f172a;display:flex;flex-direction:column;
  align-items:center;justify-content:center;gap:2.5vh;padding:0 5vw;cursor:default}
#order[hidden],#order [hidden]{display:none}
#order h1{margin:0;font-size:3em}
#order p{margin:0;font-size:1.7em;line-height:1.4;max-width:26em}
#orderDigits{font:700 4.5em monospace;letter-spacing:.35em;padding-left:.35em}
#orderPad{display:grid;grid-template-columns:repeat(3,min(15vh,7em));gap:1.4vh}
#order button{font-size:1.9em;padding:1.6vh 0;border-radius:14px;border:0;background:#334155;
  color:#fff}
#order button.go{background:#16a34a;padding:2.4vh 2em}
#orderNote{color:#fcd34d;min-height:1.4em}
</style></head><body>
<div id="order" hidden>
  <h1 id="orderTitle"></h1>
  <p id="orderText"></p>
  <div id="orderDigits" hidden></div>
  <div id="orderPad" hidden></div>
  <button id="orderGo" class="go" hidden></button>
  <p id="orderNote"></p>
</div>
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
// A delivery order under way: whoever stands at the robot loads it, or types
// the code and takes the goods. The QR codes (they open the staff's panel) are
// covered meanwhile.
const ORDER_TEXT = {
  to_pickup: o => ['Yükü götürməyə gedir', o.from],
  loading: o => ['Yükü qoyun', `${o.to} üçün. Yükü qoyandan sonra təsdiqləyin.`],
  to_dropoff: o => ['Sifariş aparılır', o.to],
  handover: o => [o.recipient ? `${o.recipient}, sifarişiniz gəldi` : 'Sifarişiniz gəldi',
                  'Sizə verilən 4 rəqəmli kodu yazın'],
  taking: () => ['Kod düzgündür', 'Yükü götürün, sonra təsdiqləyin. Robot bundan sonra gedəcək.'],
  returning: o => ['Yük geri aparılır', o.from],
  unloading: () => ['Yük geri gətirildi', 'Yükü götürün, sonra təsdiqləyin.']};
const ORDER_GO = {loading: ['loaded', 'Yük qoyuldu'], taking: ['taken', 'Götürdüm'],
                  unloading: ['taken', 'Götürdüm']};
let order = null, digits = '', note = '', noteUntil = 0;
function showOrder(o) {
  if (!o || !order || o.id !== order.id || o.stage !== order.stage) { digits = ''; noteUntil = 0; }
  order = o;
  $('order').hidden = !o;
  if (!o) return;
  const [title, text] = ORDER_TEXT[o.stage](o);
  $('orderTitle').textContent = title;
  $('orderText').textContent = text;
  const code = o.stage === 'handover', go = ORDER_GO[o.stage];
  $('orderDigits').hidden = $('orderPad').hidden = !code;
  $('orderDigits').textContent = digits.padEnd(4, '_');
  $('orderGo').hidden = !go;
  if (go) $('orderGo').textContent = go[1];
  $('orderNote').textContent = o.locked_for > 0 ? `Çox səhv kod: ${o.locked_for} saniyə gözləyin`
    : Date.now() < noteUntil ? note
    : o.paused ? 'Robot dayandırılıb, əməkdaşı gözləyin' : '';
}
async function orderSend(what, code) {
  const id = order.id, stage = order.stage;
  try {
    await fetch('/qr/order', {method: 'POST', headers: {'X-Rover-Kiosk': '1'},
                              body: JSON.stringify({what, id, code})});
    await new Promise(done => setTimeout(done, 700));
    await poll();
    if (what === 'code' && order && order.id === id && order.stage === stage) {
      digits = '';
      note = 'Kod səhvdir, yenidən yazın';
      noteUntil = Date.now() + 6000;
    }
  } catch (err) {
    note = 'Alınmadı, yenidən cəhd edin';
    noteUntil = Date.now() + 6000;
  }
  showOrder(order);
}
function orderKey(k) {
  if (!order || order.stage !== 'handover' || order.locked_for > 0) return;
  if (k === '⌫') digits = digits.slice(0, -1);
  else if (digits.length < 4) digits += k;
  noteUntil = 0;
  showOrder(order);
  if (digits.length === 4 && k !== '⌫') orderSend('code', digits);
}
for (const k of ['1', '2', '3', '4', '5', '6', '7', '8', '9', '', '0', '⌫']) {
  const b = document.createElement('button');
  b.textContent = k;
  if (k) b.addEventListener('click', () => orderKey(k)); else b.style.visibility = 'hidden';
  $('orderPad').appendChild(b);
}
$('orderGo').addEventListener('click', () => orderSend(ORDER_GO[order.stage][0]));
document.addEventListener('keydown', (e) => {
  if (!order) return;
  if (/^[0-9]$/.test(e.key)) orderKey(e.key);
  else if (e.key === 'Backspace') orderKey('⌫');
});
async function poll() {
  try {
    const s = await (await fetch('/qr.json', {cache: 'no-store'})).json();
    showOrder(s.order);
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


def damaged_text(name, how):
    """Tell the operator about a data file a power cut damaged (Store.damaged_files)."""
    what = {'settings.yaml': 'Ayarlar', 'home.yaml': 'Ev nöqtələri',
            'robot.yaml': 'Robotun ölçüləri'}.get(name, f'Masalar ({Path(name).stem})')
    if how == 'restored':
        return (f'{what}: fayl zədələnmişdi (qida qəfil kəsilib), son saxlanmış surət bərpa '
                'olundu. Son dəyişiklikləri yoxlayın.')
    more = {'settings.yaml': ' Telefonlar üçün QR kodu yenidən skan edin.'}.get(name, '')
    return f'{what}: fayl zədələnib, surəti yoxdur, yenidən daxil edin.{more}'


def camera_mount_text(mount):
    """Tell the operator how far the camera is from its place in the profile."""
    text = (f'Kamera ayarda yazılan yerdə deyil: yerdən {mount["height"] * 100:.1f} sm '
            f'hündürdədir, ayarda {mount["profile_height"] * 100:.1f} sm yazılıb')
    tilt = max(abs(mount['roll_deg']), abs(mount['pitch_deg']))
    if tilt >= 2.0:
        text += f', {tilt:.0f}° də əyilib'
    return (text + '. Robot olmayan maneələr görə bilər: Ayarlar → Robot → Kamera bölməsində '
            'düzəldin.')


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


class WantedTrips:
    """The trips another program decides on (orders_node, tracks_node), and the one under way."""

    def __init__(self, gone):
        self.trip = None    # {'seq', 'goal_id', 'result', 'why', 'told', 'quiet'}
        self.met = False    # the program has been heard since this one started
        self.gone = gone    # said when it dies in the middle of a trip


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
        self.unsure = None          # standing where the scan does not fit (_check_standing)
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
        self.clients = {}            # each open panel's WebSocket -> its transport
        self.sending = {}            # WebSocket -> the task sending to it
        self.unsent = {}             # WebSocket -> events it still has to get
        self._map_png_cache = (None, b'')
        self._camera_cache = {}      # kind -> (Image msg, jpeg)
        # Robot profile (dimensions, sensor poses): `robot` is what is saved,
        # `robot_running` what the running launch files were started with.
        self.robot, damage = robot_profile.load_checked()
        # Its sizes and sensor places are then the defaults, not this robot's.
        self.profile_lost = damage == 'lost'
        self.robot_running = self.robot
        self.robot_geometry = robot_profile.derive(self.robot)
        self.goal_tolerance = read_goal_tolerance()
        self.explore_when_ready = False
        self.collect_when_ready = False   # as asked: putting down points by driving
        self.map_session = ''             # names the map being drawn, for its points
        self._points_told = 0.0           # monotonic: tracks_node was told the map
        self.battery = read_battery()
        self.auto_home_level = None  # battery % at the last automatic trip home
        self.auto_home_refused = False  # said once that it stays: its place is unknown
        self.unplugged_since = None     # monotonic: the PC has run on its battery since
        self.robot_battery_low_since = None
        self.robot_battery_said = False
        self.robot_battery_was_up = False
        self.warnings = []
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
        # Trips driven for orders_node and tracks_node (see _follow_trips).
        self.order_trips = WantedTrips('Sifariş proqramı dayandı: robot dayandırıldı')
        self.track_trips = WantedTrips('Yol proqramı dayandı: robot dayandırıldı')
        self.orders_started = 0.0   # monotonic: orders_node last started
        self.tracks_started = 0.0   # the same for tracks_node
        self.table_done = (None, False)  # (goal id, approach not interrupted) at a table
        ros.on_table_arrived = self._table_arrived
        ros.why_unreachable = self._why_unreachable
        # A stalled-wheel recovery goes on only while a new mission could start.
        ros.recovery_blockers = lambda: self.motion_blockers(None)

    # ---------------- modes ----------------

    async def set_mode(self, mode, explore=False, collect=False):
        """
        Change the mode; what mapping mode begins with as soon as it is ready.

        explore: autonomous exploration; collect: putting down points by driving.
        """
        if self.mode_task:
            self.mode_task.cancel()
        self.external_nav = False
        self.ros.cancel_everything()
        self.explorer_on = False
        self.explore_when_ready = explore and mode == 'mapping'
        self.collect_when_ready = collect and mode == 'mapping'
        if mode == 'mapping':     # a new map, with points of its own
            self.map_session = f'@{time.time_ns() // 1000000}'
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
            elif not self.collect_when_ready:
                self.ros.event('info', 'Xəritələmə hazırdır: robotu sürün və ya '
                               'avtonom kəşfi başladın')
            return
        self.mode_state = 'error'
        self.explore_when_ready = self.collect_when_ready = False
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
        if name in self.store.list_maps():
            # A new map has its own zero point: under the old name it would
            # take that map's tables and home along, all in wrong places.
            self.ros.event('error', f'"{name}" adlı xəritə artıq var: başqa ad yazın')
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
        # So do the points put down on it.
        points = self.points_state()
        if points is not None and points['list']:
            self.ros.point_command('adopt', map=name)
            await self._points_adopted(name)
        # On the disk now: a map is an hour's work, and batteries get pulled.
        await asyncio.to_thread(os.sync)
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
        self._stop_track('robot evə göndərildi')
        self._end_collecting()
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
        lost = ['robotun ölçüləri faylı (robot.yaml) zədələnib: Ayarlar → Robot bölməsində '
                'yoxlayıb saxlayın və robotu yenidən başladın'] if self.profile_lost else []
        return lost + readiness.guard_problems(guard, self.guard_seen)

    def find_warnings(self):
        """List what the operator must know for as long as it lasts (the panel's yellow bar)."""
        found = [damaged_text(name, how)
                 for name, how in sorted(self.store.damaged_files().items())]
        mount = self.ros.camera_mount()
        if mount:
            found.append(camera_mount_text(mount))
        return found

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

    def robot_battery(self):
        """Give the robot's own battery {'volts', 'low'}, or None: not measured, or no news."""
        board = (self.ros.drive_status or {}).get('board') or {}
        if not board.get('answers') or not board.get('battery_v') or \
                not self.ros.sensors().get('esp32'):
            return None
        return {'volts': round(board['battery_v'], 1),
                'low': board['battery_v'] <= ROBOT_BATTERY_LOW_V}

    def _check_robot_battery(self):
        """
        Say once that the robot's own battery runs low, and drive home if that is on.

        The PC is charged from this battery: its own percentage still looks
        fine when the motors stop (2026-12-23: 60 % at 20.9 V). One try per
        discharge, and none if the battery was low already when the program
        started: the robot may stand on its charger's cable, which nothing here
        can tell.
        """
        b = self.robot_battery()
        if b is None or not b['low']:
            self.robot_battery_low_since = None
            if b is not None and b['volts'] >= ROBOT_BATTERY_FELL_V:
                self.robot_battery_was_up = True
            if b is not None and b['volts'] >= ROBOT_BATTERY_OK_V:
                self.robot_battery_said = False
            return
        if self.robot_battery_low_since is None:
            self.robot_battery_low_since = time.monotonic()
        if self.robot_battery_said or \
                time.monotonic() - self.robot_battery_low_since < ROBOT_BATTERY_LOW_S:
            return
        self.robot_battery_said = True
        with self.ros.lock:
            going_home = self.ros.nav['active'] and self.ros.nav['kind'] == 'home'
        go = (self.store.settings['auto_home'] and self.robot_battery_was_up
              and self.mode == 'navigation' and self.mode_state == 'ready'
              and self.loc_confirmed and not going_home and not self.at_home())
        self.ros.event('warn', f'Robotun batareyası azalıb: {b["volts"]:.1f} V '
                               '(21.0 V-da mühərriklər dayanır). '
                       + ('Robot evə qayıdır, orada şarja qoyun' if go else
                          'Robotu şarja qoyun'))
        if go:
            self.go_home()

    def _check_auto_home(self):
        """Send the robot home when the PC battery runs low (once per 5 % step)."""
        b, s = self.battery, self.store.settings
        if b is None or b['plugged']:
            self.unplugged_since = None
            self.auto_home_level = None  # re-arm for the next discharge
            return
        if self.unplugged_since is None:
            self.unplugged_since = time.monotonic()
        if time.monotonic() - self.unplugged_since < ON_BATTERY_S:
            return  # the supply may only have dropped out for a moment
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
            self._check_robot_battery()
            self.warnings = self.find_warnings()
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
            if not self.procs.running('orders') and \
                    time.monotonic() - self.orders_started > 30.0:
                self.ros.get_logger().warn('orders_node stopped: starting it again')
                self.start_orders()
            if not self.procs.running('tracks') and \
                    time.monotonic() - self.tracks_started > 30.0:
                self.ros.get_logger().warn('tracks_node stopped: starting it again')
                self.start_tracks()
            self._watch_recording()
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
        if not driving and mission is None:
            self._check_standing(self.ros.localization_state())
            return
        self.unsure = None
        if not driving or mission is None or self.ros.recovery.busy() or \
                self.ros.localization_state() != 'lost':
            return
        if mission is not self.lost_mission:
            self.lost_mission, self.lost_tries = mission, 0
        self.lost_tries += 1
        self.lost_task = asyncio.create_task(self._find_lost_robot(mission))

    # A robot standing where the scan does not fit is looked for on the whole
    # map after this long; while nothing fits at all, again every so often.
    STANDING_UNSURE_S, STANDING_AGAIN_S = 6.0, 20.0

    def _check_standing(self, state):
        """
        Notice that the standing robot was picked up and put down elsewhere, or turned round.

        loc_keeper looks only near where the robot was, and near a wall a scan
        the other way round fits there well enough by chance not to call it
        lost: it says 'weak'. So both count, and the search then compares.
        """
        ros, now = self.ros, time.monotonic()
        if state not in ('lost', 'weak') or now - self.joy_time < 2.0 or \
                abs(ros.velocity[0]) > 0.02 or abs(ros.velocity[1]) > 0.05:
            self.unsure = None
            return
        if self.unsure is None:
            self.unsure = {'since': now, 'looked': None}
        looked = self.unsure['looked']
        if now - self.unsure['since'] < self.STANDING_UNSURE_S or \
                looked is not None and (state != 'lost' or now - looked < self.STANDING_AGAIN_S):
            return
        self.unsure['looked'] = now
        self.lost_task = asyncio.create_task(self._find_standing_robot(state, looked is None))

    async def _find_standing_robot(self, state, first):
        """Search the map for the standing robot; believed only where it fits far better."""
        ros = self.ros
        with ros.lock:
            amcl = dict(ros.amcl) if ros.amcl else None
        hint = (amcl['x'], amcl['y'], amcl['yaw']) if amcl else None
        found = await self._scan_localize(hint)
        with ros.lock:
            driving = ros.nav['active']
        if self.mode != 'navigation' or self.mode_state != 'ready' or driving or \
                ros.recovery.mission is not None or self.unsure is None:
            return    # sent off, or driven by hand, meanwhile
        if found and found['trusted'] and found['hits'] > found['hint_hits'] + 0.15:
            self._apply_localization(found)
            ros.event('info', 'Robot başqa yerə və ya başqa tərəfə qoyulub: yeri skanla '
                              f'tapıldı ({found["x"]:.2f}, {found["y"]:.2f})')
        elif state == 'lost' and first and not (found and found['trusted']):
            self.loc_confirmed = False
            ros.event('warn', 'Robot yerini tanımır. Xəritədə yerini təyin edin və ya '
                              '"Mövqeyi tap" basın.')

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
            # The platform (or its motors) mounted the other way than the
            # profile says, found by driving: 'platform', 'motors', 'axle', None.
            'mount': readiness.mount_problem(ros.latest_guard()),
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
            'robot_battery': self.robot_battery(),
            'warnings': self.warnings,
            'auto_home': {'on': self.store.settings['auto_home'],
                          'level': self.store.settings['auto_home_level']},
            'explore_pending': self.explore_when_ready,
            # Delivery orders, codes included (the panel is the staff's); None: not running.
            'orders': ros.latest_orders(),
            'tracks': self.tracks_state(active) if self.mode != 'mapping' else None,
            # Points put down by driving, where there is no map yet, too; None: not ready.
            'points': self.points_state(),
            'collect_pending': self.collect_when_ready,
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
                            info.origin.position.y, grid.data, x, y, clearance, self._passage())

    def _place_to_stand(self, x, y):
        """Get the place the robot is sent to for (x, y): it, or the nearest with room."""
        with self.ros.lock:
            grid = self.ros.map_msg
        if grid is None or self.mode != 'navigation':
            return x, y
        info = grid.info
        return place_to_stand(info.resolution, info.width, info.height, info.origin.position.x,
                              info.origin.position.y, grid.data, x, y, self._passage())

    def _passage(self):
        """Get the narrowest gap (m) the robot drives into: its padded width and SIDE_ROOM."""
        return self.robot_geometry['size']['width'] + 2.0 * SIDE_ROOM

    def _why_unreachable(self, report):
        """Explain a failed trip by the map: a gap on the way too narrow ('' if there is none)."""
        with self.ros.lock:
            grid = self.ros.map_msg
        pose = (report or {}).get('pose')
        if grid is None or pose is None or report.get('x') is None:
            return ''
        info = grid.info
        gap = narrowest_on_the_way(
            info.resolution, info.width, info.height, info.origin.position.x,
            info.origin.position.y, grid.data, (pose['x'], pose['y']), (report['x'], report['y']))
        if gap is None or gap >= self._passage():
            return ''
        if gap < info.resolution:
            return '; xəritədə oraya açıq yol yoxdur'
        return (f'; yol dardır: ən dar yeri təxminən {gap * 100:.0f} sm, '
                f'robota ən azı {self._passage() * 100:.0f} sm lazımdır')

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
        goal_id = self.ros.goal_id
        if self.loop is None:
            self.ros.clear_destination()
            self.ros.event('info', f'Çatdı: Masa {name}')
            return

        async def approach():
            await self.approach.run(name, seq)
            self.table_done = (goal_id, seq == self.approach.seq)
        self.loop.call_soon_threadsafe(lambda: asyncio.ensure_future(approach()))

    # ---------------- delivery orders ----------------

    def start_orders(self):
        """Run rover_orders' orders_node: it decides where to go next, this class drives."""
        self.orders_started = time.monotonic()
        self.procs.start('orders', ['ros2', 'run', 'rover_orders', 'orders_node', '--ros-args',
                                    '-p', f'store:={ROOT / "orders.json"}'])

    async def orders_loop(self):
        while True:
            await asyncio.sleep(0.2)
            self.follow_orders()
            self.follow_tracks()
            self.follow_points()

    def follow_orders(self):
        self._follow_trips(self.order_trips, self.ros.latest_orders(), self._start_order_trip,
                           self.ros.order_command)

    def _follow_trips(self, trips, report, start, command):
        """
        Drive the trip orders_node (or tracks_node) wants, and tell it how the trip ended.

        A trip is an ordinary goal of this panel: refused for the same reasons,
        ended by the same STOP, joystick or new goal. Every such end stops the
        orders (or the taught way) there, so none of it is ever driven on by itself.
        """
        ros = self.ros
        want = report.get('trip') if report else None
        trip = trips.trip
        if trip and (want is None or want['seq'] != trip['seq']):
            trips.trip = None
            if trip['result'] is None and ros.goal_id == trip['goal_id']:
                self.approach.cancel()
                if want is not None:
                    # Another place to go: cancel_everything() here could reach
                    # Nav2 after the new goal and end that one.
                    ros.cancel()
                else:   # canceled or paused there, or the program is gone
                    ros.cancel_everything()
                    for _ in range(3):
                        ros.drive(0.0, 0.0)
                    if report is None:
                        ros.event('error', trips.gone)
            trip = None
        if report is None:
            return
        met, trips.met = trips.met, True
        if want is None:
            return
        if trip is None:
            trip = {'seq': want['seq'], 'goal_id': None, 'result': None, 'why': '',
                    'told': 0.0, 'quiet': None}
            trips.trip = trip
            if met:
                trip['result'], trip['why'] = start(want)
                trip['goal_id'] = ros.goal_id
            else:   # asked of the panel that ran before this one: not driven on
                trip['result'], trip['why'] = 'canceled', 'panel yenidən başladı'
        elif trip['result'] is None:
            trip['result'], trip['why'] = self._trip_end(trip)
        if trip['result'] is not None and time.monotonic() - trip['told'] > 1.0:
            trip['told'] = time.monotonic()
            command('trip', seq=trip['seq'], result=trip['result'], why=trip['why'])

    def _cannot_start_trip(self):
        """Say why no trip can start now, whoever wants it: (result, why), or None."""
        ros = self.ros
        if self.operator_stop:
            return 'stopped', 'STOP basılıb'
        if self.mode != 'navigation' or self.mode_state != 'ready':
            return 'refused', 'naviqasiya hazır deyil'
        reasons = self.motion_blockers()
        if reasons:
            return 'refused', '; '.join(reasons)
        if ros.nav_active() or self.explorer_on or self.approach.active:
            return 'refused', 'robot başqa tapşırıqdadır'
        return None

    def _start_order_trip(self, want):
        """Set off for an order's place: (None, '') if on its way, else (result, why not)."""
        ros = self.ros
        why = self._cannot_start_trip()
        if why:
            return why
        home = want['purpose'] == 'home'
        if not home and want['map'] != self.store.settings['active_map']:
            return 'refused', f'sifariş "{want["map"]}" xəritəsi üçündür'
        place = self.home() if home else \
            self.store.tables(want['map']).get(want['place'])
        if place is None:
            return 'impossible', 'ev nöqtəsi yoxdur' if home else f'"{want["place"]}" silinib'
        if self.track_running():
            return 'refused', 'robot öyrədilmiş yolu gedir'
        if self.collecting():
            return 'refused', 'operator robotu sürüb nöqtə yığır'
        if not home and self._battery_low():
            return 'refused', 'batareya azdır'
        if home and self.at_home():
            return 'arrived', ''
        if home:
            sent = ros.goto(place['x'], place['y'], place['yaw'], 'Evə qayıdır', kind='home')
        else:
            self.pending_table = want['place']
            sent = ros.goto(place['x'], place['y'], place['yaw'],
                            f'Sifariş #{want["order"]}: {want["place"]}', kind='table')
        return (None, '') if sent else ('refused', 'naviqasiya hazır deyil')

    def _trip_end(self, trip):
        """Say how the trip ended: (result, why), or (None, '') while it goes on."""
        ros = self.ros
        if ros.goal_id != trip['goal_id']:
            return 'canceled', 'robot başqa yerə göndərildi'
        with ros.lock:
            active, last = ros.nav['active'], ros.last_goal
        if last and last.get('id') == trip['goal_id']:
            if last['status'] == 'failed':
                return 'failed', self._why_unreachable(last).lstrip('; ')
            if last['status'] == 'canceled':
                return 'canceled', 'STOP basıldı' if self.operator_stop else 'səfər ləğv edildi'
            if last.get('kind') != 'table':
                return 'arrived', ''
            if self.table_done[0] == trip['goal_id']:   # the approach by camera is over, too
                return ('arrived', '') if self.table_done[1] else \
                    ('canceled', 'STOP basıldı' if self.operator_stop else 'səfər kəsildi')
        busy = (active or ros.recovery.busy() or self.approach.active
                or self.mode_state == 'localizing'
                or (self.lost_task is not None and not self.lost_task.done()))
        if busy:
            trip['quiet'] = None
        elif trip['quiet'] is None:
            trip['quiet'] = time.monotonic()
        elif time.monotonic() - trip['quiet'] > TRIP_SILENT_S:
            return 'canceled', 'səfər yarımçıq qaldı'
        return None, ''

    def _battery_low(self):
        """Tell whether a battery is too low to send the robot out with goods."""
        robot, pc = self.robot_battery(), self.battery
        return bool(robot and robot['low']) or bool(
            pc and not pc['plugged'] and self.store.settings['auto_home']
            and pc['percent'] <= self.store.settings['auto_home_level'])

    def order_request(self, name, cmd):
        """Pass an operator's order_* command on to orders_node."""
        ros = self.ros
        if ros.latest_orders() is None:
            ros.event('error', 'Sifariş proqramı işləmir, bir az sonra yenidən cəhd edin')
            return
        if name == 'order_new':
            active = self.store.settings['active_map']
            places = self.store.tables(active) if self.mode == 'navigation' else {}
            start, end = str(cmd.get('from', '')), str(cmd.get('to', ''))
            if start not in places or end not in places:
                ros.event('error', 'Sifariş: götürmə və təhvil yerini saxlanmış yerlərdən seçin')
                return
            ros.order_command('submit', map=active, **{'from': start}, to=end,
                              recipient=str(cmd.get('recipient', '')).strip()[:60],
                              note=str(cmd.get('note', '')).strip()[:100])
        elif name in ('order_pause', 'order_resume'):
            ros.order_command(name[len('order_'):])
        elif name == 'order_code':
            ros.order_command('code', id=int(cmd['id']), code=str(cmd.get('code', '')).strip()[:8])
        else:   # order_cancel, order_loaded, order_taken
            ros.order_command(name[len('order_'):], id=int(cmd['id']))

    def screen_order(self):
        """
        Get what the robot's own screen shows of the order under way, or None.

        That screen is in front of whoever stands there: never the code.
        """
        report = self.ros.latest_orders()
        if not report or not report['open'] or report['open'][0]['stage'] == 'queued':
            return None
        order = report['open'][0]
        return {'id': order['id'], 'stage': order['stage'], 'from': order['from'],
                'to': order['to'], 'recipient': order['recipient'],
                'paused': report['paused'], 'locked_for': report['locked_for']}

    # ---------------- taught ways ----------------

    def start_tracks(self):
        """Run rover_tracks' tracks_node: it keeps the taught ways, this class drives them."""
        self.tracks_started = time.monotonic()
        half = self.robot_geometry['size']['width'] / 2.0
        self.procs.start('tracks', ['ros2', 'run', 'rover_tracks', 'tracks_node', '--ros-args',
                                    '-p', f'store:={ROOT / "tracks.json"}',
                                    '-p', f'points_store:={ROOT / "points.json"}',
                                    '-p', f'half_width:={half:.3f}'])

    def follow_tracks(self):
        self._follow_trips(self.track_trips, self.ros.latest_tracks(), self._start_track_trip,
                           self.ros.track_command)

    def _start_track_trip(self, want):
        """Set off for the next piece of a taught way: as _start_order_trip."""
        why = self._cannot_start_trip()
        if why:
            return why
        if want['map'] != self.store.settings['active_map']:
            return 'refused', f'yol "{want["map"]}" xəritəsi üçündür'
        sent = self.ros.goto(want['x'], want['y'], want['yaw'], want['text'], kind='track')
        return (None, '') if sent else ('refused', 'naviqasiya hazır deyil')

    def track_running(self):
        """Tell whether the robot is on a taught way, between two pieces of it included."""
        run = (self.ros.latest_tracks() or {}).get('run')
        return bool(run) and run['stage'] != 'stopped'

    def _stop_track(self, why):
        """End a taught way being driven: between two pieces no goal is there to cancel."""
        if self.track_running():
            self.ros.track_command('stop', why=why)

    def _watch_recording(self):
        """End a recording whose places can't be right any more; what it has is kept."""
        if self.collecting() and self.mode == 'navigation' and \
                self.ros.localization_state() == 'lost':
            self.ros.point_command('finish')
            self.ros.event('warn', 'Nöqtə yığılması dayandı: robotun xəritədəki yeri məlum deyil')
        recording = (self.ros.latest_tracks() or {}).get('recording')
        if not recording or not recording['on']:
            return
        if self.mode != 'navigation' or self.ros.localization_state() == 'lost':
            self.ros.track_command('finish')
            self.ros.event('warn', 'Yolun yazılması dayandı: robotun xəritədəki yeri məlum '
                           'deyil. Yazılan hissəni saxlaya və ya silə bilərsiniz')

    def track_request(self, name, cmd):
        """Check an operator's track_* command and pass it on to tracks_node."""
        ros = self.ros
        report = ros.latest_tracks()
        if report is None:
            ros.event('error', 'Yol proqramı işləmir, bir az sonra yenidən cəhd edin')
            return
        what = name[len('track_'):]
        active = self.store.settings['active_map']
        if what in ('record', 'go', 'resume'):
            if self.mode != 'navigation' or self.mode_state != 'ready':
                ros.event('error', 'Yol yalnız hazır xəritədə, naviqasiya rejimində yazılır '
                          'və gedilir')
                return
        if what == 'record':
            if not self.external_nav and (not self.loc_confirmed or
                                          ros.localization_state() in ('weak', 'lost')):
                ros.event('error', 'Robotun xəritədəki yeri dəqiq deyil: əvvəl "Mövqe" aləti ilə '
                          'təyin edin')
                return
            if ros.nav_active() or self.explorer_on:
                ros.event('error', 'Robot tapşırıqdadır: yol yazmaq üçün əvvəl onu ləğv edin')
                return
            ros.track_command('record', map=active)
        elif what in ('go', 'resume'):
            why = self._cannot_start_trip()
            orders = ros.latest_orders()
            if why is None and orders and orders['open'] and not orders['paused']:
                why = 'refused', 'sifariş icra olunur, əvvəl onu bitirin və ya dayandırın'
            if why is None and self._battery_low():
                why = 'refused', 'batareya azdır'
            if why:
                ros.event('error', f'Robot yola çıxmır: {why[1]}')
            elif what == 'go':
                ros.track_command('go', map=active, name=str(cmd.get('name', '')),
                                  reverse=bool(cmd.get('reverse')))
            else:
                ros.track_command('resume')
        elif what == 'save':
            ros.track_command('save', name=str(cmd.get('name', '')).strip()[:30],
                              left=float(cmd['left']), right=float(cmd['right']))
        elif what == 'sides':
            ros.track_command('sides', map=active, name=str(cmd.get('name', '')),
                              left=float(cmd['left']), right=float(cmd['right']))
        elif what == 'delete':
            ros.track_command('delete', map=active, name=str(cmd.get('name', '')))
        else:   # finish, discard, forget
            ros.track_command(what)

    def tracks_state(self, active):
        """Get what the pages show of the taught ways: this map's; None: not running."""
        report = self.ros.latest_tracks()
        if report is None:
            return None
        return {'recording': report['recording'], 'run': report['run'], 'sides': report['sides'],
                'tracks': [t for t in report['tracks'] if t['map'] == active]}

    # ---------------- points put down by driving ----------------

    def points_map(self):
        """
        Name the map the robot's place is on now, for the points; '' if there is none.

        A map being drawn has no name yet: '@' and when it was begun.
        """
        return {'navigation': self.store.settings['active_map'],
                'mapping': self.map_session}.get(self.mode) or ''

    def points_state(self):
        """Get the points of the map the robot is on; None: not known (yet)."""
        report = self.ros.latest_points()
        return report if report is not None and report['map'] == self.points_map() else None

    def collecting(self):
        return bool((self.ros.latest_points() or {}).get('on'))

    def _end_collecting(self):
        """Sent off by itself, the robot stops where it stops: no points there."""
        if self.collecting():
            self.ros.point_command('finish')

    def follow_points(self):
        """Keep tracks_node told which map the robot is on; begin once a new one is there."""
        report, on = self.ros.latest_points(), self.points_map()
        if report is None:
            return
        if report['map'] != on:
            if time.monotonic() - self._points_told > 1.0:
                self._points_told = time.monotonic()
                self.ros.point_command('map', map=on)
        elif self.collect_when_ready and self.mode_state == 'ready' and \
                self.ros.robot_pose() is not None:
            self.collect_when_ready = False
            self.point_request('point_start', {})

    async def _points_adopted(self, name, timeout=3.0):
        """Wait until tracks_node has given the points to the saved map."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if name in (self.ros.latest_points() or {}).get('maps', ()):
                return
            await asyncio.sleep(0.1)
        self.ros.event('error', 'Nöqtələr xəritə ilə saxlanmadı')

    def point_request(self, name, cmd):
        """Check an operator's point_* command and pass it on to tracks_node."""
        ros, points = self.ros, self.points_state()
        if points is None:
            ros.event('error', 'Nöqtələr hazır deyil, bir az sonra yenidən cəhd edin')
            return
        what = name[len('point_'):]
        if what == 'start':
            if self.mode_state != 'ready':
                ros.event('error', 'Nöqtə yığmaq üçün xəritə hələ hazır deyil')
                return
            if self.mode == 'navigation' and not self.external_nav and (
                    not self.loc_confirmed or ros.localization_state() in ('weak', 'lost')):
                ros.event('error', 'Robotun xəritədəki yeri dəqiq deyil: əvvəl "Mövqe" aləti ilə '
                          'təyin edin')
                return
            if ros.nav_active() or self.explorer_on:
                ros.event('error', 'Robot tapşırıqdadır: nöqtə yığmaq üçün əvvəl onu ləğv edin')
                return
            ros.point_command('start')
        elif what == 'delete':
            ros.point_command('delete', id=int(cmd['id']))
        elif what == 'rename':
            ros.point_command('rename', id=int(cmd['id']),
                              name=str(cmd.get('name', '')).strip()[:30])
        else:   # finish, here, undo, clear
            ros.point_command(what)

    def go_to_points(self, name, cmd):
        """Drive to one of the points, or to all of them in order (reverse: last one first)."""
        ros, points = self.ros, (self.points_state() or {}).get('list', [])
        if self.mode_state != 'ready':
            ros.event('error', 'Naviqasiya hazır deyil')
            return
        if name == 'point_go':
            p = next((p for p in points if p['id'] == int(cmd.get('id', 0))), None)
            if p is None:
                ros.event('error', 'Belə nöqtə yoxdur')
                return
            # The robot stood there itself: nothing to check against the map.
            ros.goto(p['x'], p['y'], p['yaw'], p['name'])
        elif points:
            back = bool(cmd.get('reverse'))
            # Going back it faces the way it goes, not the way it once came.
            way = [(p['x'], p['y'], None if back else p['yaw'])
                   for p in (reversed(points) if back else points)]
            ros.route(way, int(clamp(cmd.get('loops', 0), 0, 99)),
                      f'Nöqtələr: {len(way)}' + (' (geri)' if back else ''))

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

    def remounted(self, how):
        """
        Preview the profile with the platform turned round (how: readiness.mount_problem).

        The panel shows it, and saves it as any other change: sent twice (two
        phones), it is still turned once.
        """
        if how not in readiness.MOUNT_TEXTS:
            raise ValueError(f'remount: {how!r}')
        return self.robot_info(robot_profile.remounted(
            self.robot, motors=how != 'axle', axle=how != 'motors'))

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
                sending = self.sending.get(ws)
                if sending is not None and not sending.done():
                    # This phone still has the last one to take: it gets the
                    # next state, but every event.
                    self.unsent.setdefault(ws, []).extend(messages[1:])
                    continue
                self.sending[ws] = asyncio.create_task(
                    self._send_all(ws, messages[:1] + self.unsent.pop(ws, []) + messages[1:]))

    async def _send_all(self, ws, messages):
        """
        Send to one phone on its own: a phone that takes nothing holds up nobody else.

        One loop used to send to all in turn. A phone carried out of the
        Wi-Fi's reach takes nothing any more, and once its buffer was full the
        panel stood still on every other phone too, for good.
        """
        try:
            await asyncio.wait_for(self._send_each(ws, messages), SEND_TIMEOUT_S)
        except (ConnectionResetError, RuntimeError):
            self.drop_client(ws)
        except asyncio.TimeoutError:
            transport = self.clients.get(ws)
            self.drop_client(ws)
            if transport is not None:
                transport.abort()   # its page reconnects once it is back

    async def _send_each(self, ws, messages):
        for m in messages:
            await ws.send_str(m)

    def drop_client(self, ws):
        for per_client in (self.clients, self.sending, self.unsent):
            per_client.pop(ws, None)

    # ---------------- commands from the browser ----------------

    async def handle(self, cmd):
        name = cmd.get('cmd')
        ros = self.ros
        tables_map = self.store.settings['active_map']
        if name not in UNJOURNALED and ros.journal is not None:
            ros.journal.write('command', **{k: v for k, v in cmd.items()
                                            if k not in ('key', 'code')})
        moving_joy = name == 'joy' and (abs(float(cmd.get('x', 0))) > 0.05
                                        or abs(float(cmd.get('y', 0))) > 0.05)
        if moving_joy or name in GO_COMMANDS or \
                name in ('stop', 'cancel', 'home_go', 'set_pose', 'relocalize', 'mode',
                         'restart', 'explore'):
            self.approach.cancel()
            self._stop_track('STOP basıldı' if name == 'stop' else
                             'manual idarə' if moving_joy else 'operator başqa əmr verdi')
        if self.mode_state == 'localizing' and \
                (name in GO_COMMANDS or name == 'home_go'):
            ros.event('warn', 'Mövqe yoxlanılır: bir neçə saniyə gözləyin')
            return
        # home_go is checked in go_home (the automatic trip home goes there too).
        if name in GO_COMMANDS or name == 'relocalize' or \
                (name == 'explore' and cmd.get('on')):
            reasons = self.motion_blockers(None if name != 'explore' else False)
            if reasons:
                ros.event('error', readiness.refusal_text(reasons))
                return
            self._end_collecting()

        if name in ORDER_COMMANDS:
            self.order_request(name, cmd)
        elif name in TRACK_COMMANDS:
            if name in ('track_go', 'track_resume'):
                self._end_collecting()
            self.track_request(name, cmd)
        elif name in POINT_COMMANDS:
            self.point_request(name, cmd)
        elif name in ('point_go', 'point_route'):
            self.go_to_points(name, cmd)
        elif name == 'joy':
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
            asked, (x, y) = (x, y), self._place_to_stand(x, y)
            moved = math.hypot(x - asked[0], y - asked[1])
            if moved > 0.03:
                ros.event('info', f'({asked[0]:.2f}, {asked[1]:.2f}) maneəyə çox yaxındır: hədəf '
                          f'{moved * 100:.0f} sm aralıya, geniş yerə çəkildi')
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
            points = [(*self._place_to_stand(x, y), yaw) for x, y, yaw in points]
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
                await self.set_mode(cmd['mode'], explore=bool(cmd.get('explore')),
                                    collect=bool(cmd.get('collect')))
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

    this_machine = {'localhost', '127.0.0.1', '::1', socket.gethostname().lower()}

    def is_local(request):
        """
        Tell whether the robot's own screen asks: it needs no key.

        By its own name only: a web page can point its own name at 127.0.0.1,
        and would then come from here, too (DNS rebinding).
        """
        name = request.host.lower()
        if not name.endswith(']'):
            name = name.rsplit(':', 1)[0]
        return request.remote in ('127.0.0.1', '::1') and name.strip('[]') in this_machine

    def from_elsewhere(request):
        """Tell whether a page of another site sent this (its browser says so)."""
        origin = request.headers.get('Origin')
        return bool(origin) and origin.split('://', 1)[-1] != request.host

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
        if request.method not in ('GET', 'HEAD') and from_elsewhere(request):
            raise web.HTTPForbidden(text='foreign origin')
        if request.path in ('/qr', '/qr.svg', '/qr.json', '/qr/wifi', '/qr/order') and \
                is_local(request):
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
        if isinstance(body, dict) and 'remount' in body:
            try:
                return web.json_response(ctrl.remounted(body['remount']))
            except (ValueError, TypeError) as exc:
                raise web.HTTPBadRequest(text=str(exc))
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
            'order': ctrl.screen_order(),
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

    async def kiosk_order(request):
        # The recipient types the code on the robot itself, and says when the
        # goods are on or off it. Only what the order waits for right now.
        if not is_local(request) or request.headers.get('X-Rover-Kiosk') != '1':
            raise web.HTTPForbidden()
        try:
            body = await request.json()
            what, order_id = body['what'], int(body['id'])
        except (ValueError, KeyError, TypeError):
            raise web.HTTPBadRequest()
        if what not in ('loaded', 'taken', 'code'):
            raise web.HTTPBadRequest()
        if ctrl.ros.journal is not None:
            ctrl.ros.journal.write('command', cmd=f'order_{what}', id=order_id,
                                   source='robot screen')
        ctrl.order_request(f'order_{what}', {'id': order_id, 'code': body.get('code', '')})
        return web.json_response({'sent': True})

    async def qr_page(_request):
        # The robot's own full-screen display. It polls /qr.json rather than
        # reloading, so it rides out server restarts and follows the IP when
        # Wi-Fi comes up late or changes.
        return web.Response(content_type='text/html', text=QR_PAGE)

    async def ws_handler(request):
        # A page from another site, open on a staff phone, must not drive the
        # robot through that phone's cookie.
        if from_elsewhere(request):
            ctrl.ros.get_logger().warning(
                f'websocket from foreign origin {request.headers["Origin"]!r} refused')
            raise web.HTTPForbidden(text='foreign origin')
        ws = web.WebSocketResponse(heartbeat=10)
        await ws.prepare(request)
        ctrl.clients[ws] = request.transport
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
            ctrl.drop_client(ws)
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
    app.router.add_post('/qr/order', kiosk_order)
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
                        ctrl.perception_loop, ctrl.recovery_loop, ctrl.orders_loop):
            asyncio.create_task(supervised(loop_fn.__name__, loop_fn, ros.get_logger()))

        await asyncio.to_thread(ctrl.start_orders)
        await asyncio.to_thread(ctrl.start_tracks)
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
