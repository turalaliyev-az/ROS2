"""
End-to-end scenarios on the simulated robot, driven like the phone drives it.

Commands go to the real web server over its websocket; Nav2, AMCL, the
collision monitor and the web server are the real software. Simulated: the
hardware (nav2_loopback_sim) and the camera's people detector (this script
publishes exactly the topics rover_perception's detector publishes, built
with its own geometry functions, for people within the camera's view).

Ground truth: the simulator's map->odom is the start pose, so the robot's true
pose is start * (odom -> base_footprint), the simulator's own odom (/sim/tf)
when odometry drifts (SIM_ODOM_DRIFT, see sim_glue.py). Everything is
recorded for replay.

HARNESS_SCENARIO=changed: instead of S1-S9, the hall after things were moved
(make_changed_world): the robot keeps its old map and drives a route over
the tables, far away and home; localization error measured all the way.
HARNESS_SCENARIO=turned: the platform turned round under the sensors while the
profile says otherwise: noticed, corrected from the panel, all commands right.
HARNESS_SCENARIO=facing: only its last part, the whole robot picked up and put
down facing the other way.
HARNESS_MOUNT=rear | front: any of the others with the real robot's build (its
wheels at the end away from the camera, or the platform turned round) and the
real motor_bridge on a simulated ESP32.
HARNESS_SCENARIO=drive: only S1-S9, without orders, taught ways and points.
HARNESS_SCENARIO=orders: only the delivery orders; =tracks: only the taught ways;
=points: only the points put down by driving, on the map and without one
(=points_nomap: only without).
usage: harness.py OUT_DIR
"""
import asyncio
import glob
import json
import math
import os
import shutil
import subprocess
import sys
import threading
import time
import urllib.request

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.msg import CollisionMonitorState, Costmap
from nav_msgs.msg import Path
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rover_bringup import profile as robot_profile
from rover_perception.detector import make_cloud
from rover_perception.geometry import clearing_ring, person_disks, person_rings
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener
import websockets

HERE = os.path.dirname(os.path.abspath(__file__))
# Only in the simulation's own ROS domain (env.sh): anywhere else this node
# would talk to the real robot's software on this computer, as it once did
# for 20 s (2026-12-22, people clouds and a perception status).
if os.environ.get('ROS_DOMAIN_ID') != '42' or \
        os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST':
    sys.exit('harness.py: source env.sh first (ROS domain 42, LOCALHOST); not starting')
OUT = sys.argv[1]
START = (17.366, 16.888, 2.2214)          # the saved home pose: the robot starts there
SCENARIO = os.environ.get('HARNESS_SCENARIO', 'all')   # all | changed | mapless | orders | turned
BOX = (14.7, 19.54, 0.8)                  # in the world, not on the robot's map
CAMERA_HALF_FOV, CAMERA_RANGE = math.radians(43.5), 6.0
PERSON_SEEN_AGE, PERSON_MEMORY = 1.0, 3.0  # the detector's person_max_age / memory_age
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)

# Another robot than the demo's own: the real one's build, its wheels at one end
# of the platform, driven through the real motor_bridge (sim.launch.py's
# SIM_MOUNT). 'rear': the wheels at the end away from the camera; 'front': the
# platform turned round, the wheels at the camera's end.
BUILD = {'platform': {'length': 0.5, 'width': 0.45, 'height': 0.045},
         'drive': {'type': 'diff2', 'wheel_diameter': 0.165, 'wheel_width': 0.068, 'track': 0.522,
                   'center_x': 0.17, 'ticks_per_rev_left': 5184, 'ticks_per_rev_right': 5184,
                   'turn_slip_factor': 1.0, 'max_speed': 0.6},
         'lidar': {'x': 0.0, 'y': 0.0, 'height': 0.6, 'yaw': 180.0},
         'camera': {'x': -0.246, 'y': -0.0175, 'height': 0.205, 'yaw': 180.0, 'enabled': False}}
OWN_PROFILE = os.path.join(HERE, 'home', 'robot.yaml')
KEPT_PROFILE = OWN_PROFILE + '.before_harness'


def restore_profile():
    """Put the demo's own robot back (also after a run that broke off)."""
    if os.path.exists(KEPT_PROFILE):
        os.replace(KEPT_PROFILE, OWN_PROFILE)


def build_robot(told, real):
    """Have the robot's profile say `told` while it is put together as `real`."""
    rear, errors = robot_profile.validate(BUILD)
    assert not errors, errors
    builds = {'rear': rear, 'front': robot_profile.remounted(rear, motors=True, axle=True)}
    if not os.path.exists(KEPT_PROFILE):
        shutil.copy2(OWN_PROFILE, KEPT_PROFILE)
    robot_profile.save(builds[told])
    os.makedirs(OUT, exist_ok=True)
    os.environ['SIM_MOUNT'] = os.path.join(os.path.abspath(OUT), 'mount.yaml')
    robot_profile.write_yaml(os.environ['SIM_MOUNT'], builds[real])
    return builds[real]


restore_profile()
if SCENARIO == 'turned':
    REAL_BUILD = build_robot('rear', 'front')
elif os.environ.get('HARNESS_MOUNT'):
    build_robot(os.environ['HARNESS_MOUNT'], os.environ['HARNESS_MOUNT'])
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


def pose_of(t):
    """(x, y, yaw) of a geometry_msgs Transform."""
    q = t.rotation
    return (t.translation.x, t.translation.y,
            math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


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


def polyline_distance(p, poly):
    """Distance (m) from point p to the polyline poly [(x, y), ...]."""
    best = math.hypot(p[0] - poly[0][0], p[1] - poly[0][1])
    for (ax, ay), (bx, by) in zip(poly, poly[1:]):
        dx, dy = bx - ax, by - ay
        n = dx * dx + dy * dy
        t = 0.0 if n == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / n))
        best = min(best, math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy))
    return best


def traverse_metrics(w):
    """The trip's traverse: how often drawn, how far the robot ran from it."""
    def q(values):
        if not values:
            return '-'
        v = sorted(values)
        return f'median {v[len(v) // 2] * 100:.0f} sm, ən çox {v[-1] * 100:.0f} sm'
    return {'Travers çəkildi': f'{w["plans"]} dəfə',
            'Xətdən kənar (öz hesabına)': q(w['off_plan']),
            'Xətdən kənar (həqiqi)': q(w['off_plan_true'])}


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


# The simulator's own odometry is then apart from the robot's.
EXACT = bool(os.environ.get('SIM_ODOM_DRIFT') or os.environ.get('SIM_MOUNT'))
# The changed hall's route: tables, a far point and back home (map coordinates).
FAR = (-0.93, 46.23)


def read_pgm(path):
    with open(path, 'rb') as f:
        data = f.read()
    parts = data.split(maxsplit=4)
    w, h = int(parts[1]), int(parts[2])
    return np.frombuffer(parts[4][-w * h:], np.uint8).reshape(h, w).copy()


class Grid:
    """A map image and its coordinates."""

    def __init__(self, yaml_path):
        import yaml
        meta = yaml.safe_load(open(yaml_path))
        self.img = read_pgm(os.path.join(os.path.dirname(yaml_path), meta['image']))
        self.res = meta['resolution']
        self.ox, self.oy = meta['origin'][:2]
        self.meta = meta

    def cell(self, x, y):
        return (self.img.shape[0] - 1 - int((y - self.oy) / self.res),
                int((x - self.ox) / self.res))

    def point(self, r, c):
        return (self.ox + (c + 0.5) * self.res,
                self.oy + (self.img.shape[0] - 1 - r + 0.5) * self.res)


def grid_path(passable, a, b):
    """Shortest 8-connected path of cells from a to b over passable cells (BFS)."""
    from collections import deque
    h, w = passable.shape
    prev = np.full(passable.shape, -1, dtype=np.int64)
    prev[a] = a[0] * w + a[1]
    q = deque([a])
    while q:
        r, c = q.popleft()
        if (r, c) == b:
            break
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            n = (r + dr, c + dc)
            if 0 <= n[0] < h and 0 <= n[1] < w and passable[n] and prev[n] < 0:
                prev[n] = r * w + c
                q.append(n)
    if prev[b] < 0:
        return None
    path, cur = [b], b
    while cur != a:
        k = int(prev[cur])
        cur = (k // w, k % w)
        path.append(cur)
    return path[::-1]


def make_changed_world(src_yaml, out_dir, stops, seed=7, n_beside=20, n_on=5,
                       remove_frac=0.4, clearance=0.4):
    """The hall after things were moved: the robot keeps its old map.

    Of the small things on the map (furniture-sized groups of occupied cells)
    remove_frac are taken away; n_beside new boxes (0.3-1.0 m) stand beside
    the route between the stops, where the lidar sees them, and n_on on it,
    so the traverse has to go round. Every stop stays reachable with
    `clearance` (m) to anything. Returns (world yaml, boxes [(x, y, w, l, a)]).
    """
    from scipy import ndimage as nd
    rng = np.random.default_rng(seed)
    g = Grid(src_yaml)
    img = g.img
    occ = img < 100
    # Moved away: small groups of occupied cells (walls are long, kept).
    lab, n = nd.label(nd.binary_dilation(occ, iterations=2))
    groups = [i + 1 for i, s in enumerate(nd.find_objects(lab))
              if 0.3 <= max(s[0].stop - s[0].start, s[1].stop - s[1].start) * g.res <= 2.0]
    gone = rng.choice(groups, int(len(groups) * remove_frac), replace=False)
    img[np.isin(lab, gone) & occ] = 254
    stop_cells = [g.cell(x, y) for x, y in stops]

    def reachable(im):
        o = im < 100
        ok = (im > 250) & (nd.distance_transform_edt(~o) * g.res > clearance)
        lbl, _ = nd.label(ok, structure=np.ones((3, 3)))
        first = lbl[stop_cells[0]]
        return first > 0 and all(lbl[c] == first for c in stop_cells)

    assert reachable(img), 'the stops are not reachable on the map itself'
    edt = nd.distance_transform_edt(~(img < 100)) * g.res
    passable = (img > 250) & (edt > clearance)
    route = []
    for a, b in zip(stop_cells, stop_cells[1:]):
        route += grid_path(passable, a, b) or []
    route_xy = np.array([g.point(r, c) for r, c in route[::10]])

    def stamp(im, box):
        x, y, bw, bl, ang = box
        rad = math.hypot(bw, bl) / 2
        r0, c0 = g.cell(x - rad, y + rad)
        r1, c1 = g.cell(x + rad, y - rad)
        cells = []
        for r in range(max(r0, 0), min(r1 + 1, im.shape[0])):
            for c in range(max(c0, 0), min(c1 + 1, im.shape[1])):
                px, py = g.point(r, c)
                u = math.cos(ang) * (px - x) + math.sin(ang) * (py - y)
                v = -math.sin(ang) * (px - x) + math.cos(ang) * (py - y)
                if abs(u) <= bw / 2 and abs(v) <= bl / 2:
                    cells.append((r, c))
        return cells

    boxes = []
    for want, on_route in ((n_on, True), (n_beside, False)):
        placed, tries = 0, 0
        while placed < want and tries < 4000:
            tries += 1
            k = rng.integers(len(route_xy))
            (x, y) = route_xy[k]
            nx_, ny_ = route_xy[min(k + 1, len(route_xy) - 1)] - route_xy[max(k - 1, 0)]
            norm = math.hypot(nx_, ny_) or 1.0
            off = rng.uniform(-0.2, 0.2) if on_route else rng.choice([-1, 1]) * rng.uniform(0.8, 2.5)
            x, y = x - ny_ / norm * off, y + nx_ / norm * off
            box = (float(x), float(y), float(rng.uniform(0.3, 1.0 if not on_route else 0.7)),
                   float(rng.uniform(0.3, 1.0 if not on_route else 0.7)), float(rng.uniform(0, math.pi)))
            if min(math.hypot(x - sx, y - sy) for sx, sy in stops) < 1.5:
                continue
            if any(math.hypot(x - b[0], y - b[1]) < 1.2 for b in boxes):
                continue
            cells = stamp(img, box)
            r, c = g.cell(x, y)
            if not cells or not (0 <= r < img.shape[0] and 0 <= c < img.shape[1]) \
                    or any(img[q] != 254 for q in cells) \
                    or edt[r, c] < math.hypot(box[2], box[3]) / 2 + (0.0 if on_route else 0.6):
                continue
            trial = img.copy()
            for q in cells:
                trial[q] = 0
            if not reachable(trial):
                continue
            img, placed = trial, placed + 1
            boxes.append(box)
    os.makedirs(out_dir, exist_ok=True)
    pgm = os.path.join(out_dir, 'changed_world.pgm')
    with open(pgm, 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (img.shape[1], img.shape[0]) + img.tobytes())
    meta = dict(g.meta, image='changed_world.pgm')
    out = os.path.join(out_dir, 'changed_world.yaml')
    import yaml
    with open(out, 'w') as f:
        yaml.safe_dump(meta, f)
    return out, boxes, len(gone), len(groups)


def world_clearance(edt, grid, pose):
    """Gap (m) between the robot's body and the nearest thing in the world."""
    body = body_polygon(pose)
    gap = 1e9
    for (ax, ay), (bx, by) in zip(body, body[1:] + body[:1]):
        steps = max(int(math.hypot(bx - ax, by - ay) / 0.05), 1)
        for i in range(steps):
            x, y = ax + (bx - ax) * i / steps, ay + (by - ay) * i / steps
            r, c = grid.cell(x, y)
            if 0 <= r < edt.shape[0] and 0 <= c < edt.shape[1]:
                gap = min(gap, edt[r, c] - grid.res / 2)
    return max(gap, 0.0)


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
        self.plan_count = 0       # /plan messages: every traverse drawn
        self.truth = None
        self.truth_hist = []      # (t, x, y, yaw)
        self.loc_hist = []        # (t, error m, error rad, speed m/s)
        self.odom_est = None      # odom -> base_footprint as the robot's odometry says
        self.exact_odom = None    # the simulator's own (EXACT): /sim/tf
        if EXACT:
            self.create_subscription(TFMessage, '/sim/tf', self._on_exact, 100)
        # rover_localization's loc_keeper, where it runs: its verdicts, counted.
        self.loc_states = {}
        self.loc_status = None
        self.create_subscription(String, 'localization/status', self._on_loc_status, 10)
        self.rings = self.create_publisher(PointCloud2, 'perception/people_cloud', 10)
        self.disks = self.create_publisher(PointCloud2, 'perception/people_obstacles', 10)
        self.clear = self.create_publisher(PointCloud2, 'perception/people_clearing', 10)
        self.objects = self.create_publisher(String, 'perception/objects', 10)
        self.status = self.create_publisher(String, 'perception/status', LATCHED)
        # What motor_bridge publishes when the motor board stops a stalled wheel.
        self.fault_pub = self.create_publisher(String, 'drive/fault', LATCHED)
        self.status.publish(String(data='ok'))
        self.put_pub = self.create_publisher(PoseWithCovarianceStamped, 'sim_initialpose', 10)
        self.ring = clearing_ring(6.0, 0.05, 0.5)
        self.create_subscription(Twist, 'cmd_vel', self._on_cmd, 10)
        self.create_subscription(CollisionMonitorState, 'collision_monitor_state',
                                 self._on_monitor, 10)
        self.create_subscription(Path, 'plan', self._on_plan, 10)
        # The traverse in straight legs (rover_traverse): what the robot follows.
        self.create_subscription(Path, 'plan_smoothed', lambda m: self._on_plan(m, True), 10)
        self.create_subscription(PoseStamped, 'perception/destination', self._on_dest, LATCHED)
        self.create_timer(0.1, self._perceive)
        self.create_timer(0.05, self._track)

    def walls_planned_with(self, wait=6.0):
        """Get the share of the saved map's walls that the planner's own map has now."""
        import yaml
        path = os.path.join(HERE, 'home', 'maps', 'Texnopark.yaml')
        grid = Grid(path)
        dark = (1.0 - yaml.safe_load(open(path))['occupied_thresh']) * 255.0
        walls = np.flipud(grid.img < dark)
        got = []
        sub = self.create_subscription(Costmap, 'global_costmap/costmap_raw', got.append, LATCHED)
        end = time.monotonic() + wait
        while not got and time.monotonic() < end:
            time.sleep(0.1)
        self.destroy_subscription(sub)
        if not got:
            return None
        size = got[-1].metadata
        cost = np.array(got[-1].data, dtype=np.uint8).reshape(size.size_y, size.size_x)
        return float((cost[walls] == 254).mean()) if cost.shape == walls.shape else 0.0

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

    def _on_plan(self, m, straight=False):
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
            if not straight:
                self.plan_count += 1   # a traverse drawn; its straight legs follow

    def _on_dest(self, m):
        self.destination = ((m.pose.position.x, m.pose.position.y)
                            if m.header.frame_id else None)

    def _on_loc_status(self, m):
        try:
            st = json.loads(m.data)
        except ValueError:
            return
        self.loc_status = st
        self.loc_states[st.get('state')] = self.loc_states.get(st.get('state'), 0) + 1

    def put_down(self, pose):
        """Pick the robot up and put it down at `pose` (its odometry sees nothing)."""
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        m.pose.pose.position.x, m.pose.pose.position.y = pose[:2]
        m.pose.pose.orientation.z = math.sin(pose[2] / 2)
        m.pose.pose.orientation.w = math.cos(pose[2] / 2)
        self.put_pub.publish(m)

    def _on_exact(self, m):
        for t in m.transforms:
            if t.child_frame_id == 'base_footprint':
                self.exact_odom = pose_of(t.transform)

    def _lookup(self, parent, child):
        try:
            return pose_of(self.tf.lookup_transform(parent, child, rclpy.time.Time()).transform)
        except TransformException:
            return None

    def _track(self):
        # What the robot's odometry says (drifting with SIM_ODOM_DRIFT) and
        # the simulator's exact one, which with the start pose is the truth.
        self.odom_est = self._lookup('odom', 'base_footprint')
        odom = self.exact_odom if EXACT else self.odom_est
        if odom is None:
            return
        pose = compose(START, odom)
        pose = (pose[0], pose[1], wrap(pose[2]))
        est = self._lookup('map', 'base_footprint')
        with self.lock:
            self.truth = pose
            self.truth_hist.append((time.monotonic(), *pose))
            del self.truth_hist[:-400]
            if est is not None:
                # The localization error, also while moving (20 Hz, both now).
                err = math.hypot(est[0] - pose[0], est[1] - pose[1])
                self.loc_hist.append((time.monotonic(), err, abs(wrap(est[2] - pose[2])),
                                      self.speed_now(pose)))
                del self.loc_hist[:-200000]

    def speed_now(self, pose):
        h = self.truth_hist
        if len(h) < 6:
            return 0.0
        t0, x0, y0 = h[-6][:3]
        return math.hypot(pose[0] - x0, pose[1] - y0) / max(time.monotonic() - t0, 1e-3)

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
            cam = compose(robot, (GEO['camera']['x'], 0.0, 0.0))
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
        # True map -> the robot's odom frame (the same as START^-1 without drift)
        # for the people; the destination is in the robot's own map.
        to_odom = (compose(self.odom_est, inverse(robot)) if robot and self.odom_est
                   else inverse(START))
        map_to_odom = self._lookup('odom', 'map') or inverse(START)
        # the collision monitor's rings: in odom, as the detector sends them
        rings = person_rings([compose(to_odom, (x, y, 0))[:2] for x, y in recent], 0.3, 12, 0.5,
                             compose(map_to_odom, (*self.destination, 0))[:2]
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
        # Away first: a browser left open by a run that broke off would only
        # follow the '#map' and keep showing the page it has loaded.
        await self._call('Page.navigate', url='about:blank')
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
        self.world = None   # (distance transform, Grid) of the simulated world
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
                    # The traverse is sent once and kept while it is clear.
                    plan = s.plan if s.plan and (st and st['nav']['active']
                                                 or time.monotonic() - s.plan_time < 3) else None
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
                # The state can come before the trip's last event (it did
                # once: "Çatdı" printed after the check had failed).
                await asyncio.sleep(2.0)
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
             'max_monitor': set(), 'run': True, 'plans0': self.sim.plan_count,
             'off_plan': [], 'off_plan_true': [], 'min_world': 1e9, 't0': time.monotonic(),
             'states0': dict(self.sim.loc_states)}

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
                if self.world is not None:
                    w['min_world'] = min(w['min_world'], world_clearance(*self.world, truth))
                if s.monitor[0]:
                    w['max_monitor'].add(s.monitor[1])
                # How far it runs from the traverse: by its own estimate (what
                # the controller follows) and truly (that plus localization).
                with s.lock:
                    plan = list(s.plan) if s.plan else None
                if active and plan and abs(s.cmd[0]) > 0.05 and st.get('pose'):
                    w['off_plan'].append(polyline_distance((st['pose']['x'], st['pose']['y']),
                                                           plan))
                    w['off_plan_true'].append(polyline_distance(truth[:2], plan))
                last = now
        w['task'] = asyncio.create_task(loop())
        return w

    async def stop_watch(self, w):
        w['run'] = False
        await w['task']
        w['plans'] = self.sim.plan_count - w['plans0']
        with self.sim.lock:
            w['loc'] = [h[1:] for h in self.sim.loc_hist if h[0] >= w['t0']]
        w['states'] = {k: v - w['states0'].get(k, 0) for k, v in self.sim.loc_states.items()
                       if v - w['states0'].get(k, 0)}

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


def loc_stats(samples):
    """Localization error over a trip: (median, p95, max) cm and max degrees."""
    if not samples:
        return None
    d = sorted(e for e, _, _ in samples)
    return (d[len(d) // 2] * 100, d[int(len(d) * 0.95)] * 100, d[-1] * 100,
            math.degrees(max(a for _, a, _ in samples)))


async def mapless(run, panel, sim, tables, home):
    """
    Mapping mode in the changed hall: no map to go by, a route by points.

    SLAM starts its map where the robot stands; the points are the world's
    Masa 1 and home, put into SLAM's frame through the robot's pose in both.
    """
    sc = run.scenario('mapless', 'Xəritəsiz (xəritələmə rejimi), dəyişmiş zal: marşrut Masa 1 → ev')
    run.loc_until = time.monotonic()   # SLAM's map from here: not the map's localization
    await panel.send('mode', mode='mapping')
    ready = await wait_for(lambda: panel.state and panel.state['mode'] == 'mapping'
                           and panel.state['mode_state'] == 'ready', 120)
    await asyncio.sleep(3.0)
    slam = sim._lookup('map', 'base_footprint')
    run.check(sc, 'Xəritələmə rejimi hazır oldu', bool(ready and slam), '')
    if not (ready and slam):
        run.end(sc)
        return
    to_world = compose(sim.truth, inverse(slam))
    goals = [(tables['Masa 1']['x'], tables['Masa 1']['y'], tables['Masa 1']['yaw']),
             (home['x'], home['y'], home['yaw'])]
    points = [compose(inverse(to_world), g) for g in goals]
    w = run.watch()
    await panel.send('route', points=[[round(p[0], 3), round(p[1], 3), round(p[2], 3)]
                                      for p in points])
    ok, text, secs = await run.nav_done(400)
    await run.stop_watch(w)
    await asyncio.sleep(1.5)
    d, a = run.arrival(goals[-1])
    run.check(sc, 'Marşrut başa çatdı', ok, text)
    run.check(sc, 'Həqiqətən evdə dayandı (≤ 30 sm, ≤ 15°)', ok and d < 0.3 and a < 15,
              f'{d * 100:.0f} sm, {a:.0f}°')
    run.check(sc, 'Heç nəyə toxunmadı (≥ 3 sm)', w['min_world'] >= 0.03,
              f'ən yaxın {w["min_world"] * 100:.0f} sm')
    sc['metrics'] = {'Vaxt': f'{secs:.0f} s', 'Hədəf xətası': f'{d * 100:.0f} sm / {a:.0f}°',
                     'Ən yaxın maneə': f'{w["min_world"] * 100:.0f} sm',
                     'Yolda dayanma': f'{w["stopped"]:.1f} s', **traverse_metrics(w)}
    print(f'mapless: ok={ok} {d * 100:.0f} cm, plans {w["plans"]}, '
          f'clear {w["min_world"] * 100:.0f} cm, {secs:.0f} s: {text}', flush=True)
    sc['shots'].append(await panel.shot('mapless'))
    run.end(sc)


async def points(run, panel, sim, home):
    """Points put down wherever the driven robot is left standing (rover_tracks)."""

    def report():
        return (panel.state or {}).get('points') or {'on': False, 'list': [], 'map': None}

    put = []        # each point as it was first put down

    async def put_down(places, start):
        """Drive to each place and leave the robot there; its true pose at each."""
        stood = []
        for place in places:
            n = len(report()['list'])
            await joystick(panel, sim, [start, place])
            start = place
            t0 = time.monotonic()
            await wait_for(lambda: len(report()['list']) > n, 8)
            stood.append((sim.truth, time.monotonic() - t0))
            put.append(dict(report()['list'][-1]) if len(report()['list']) > n else None)
        return stood

    async def go_there(sc, spot, true_pose, within):
        await panel.send('point_go', id=spot['id'])
        ok, text, secs = await run.nav_done(200)
        await asyncio.sleep(1.5)
        d, a = run.arrival(true_pose)
        run.check(sc, f'{spot["name"]}: robot həmin yerə qayıtdı (≤ {within * 100:.0f} sm, ≤ 20°)',
                  ok and d <= within and a <= 20, f'{d * 100:.0f} sm, {a:.0f}°: {text}')

    async def on_the_map():
        sc = run.scenario('points', 'Xəritədə: robot harada 3 saniyə saxlanılsa, orada nöqtə özü qoyulur')
        if report()['list']:
            await panel.send('point_clear')
            await asyncio.sleep(0.5)
        await panel.send('point_start')
        run.check(sc, 'Yığma başladı', await wait_for(lambda: report()['on'], 5), '')
        await asyncio.sleep(4.0)
        run.check(sc, 'Robot hələ sürülməyib: nöqtə yoxdur', not report()['list'], '')
        here = sim.truth[:2]
        stood = await put_down([(18.4, 18.9)], here)
        await joystick(panel, sim, [(18.4, 18.9), (16.8, 21.6)])
        await asyncio.sleep(1.5)                      # only a short halt
        run.check(sc, 'Qısa dayanma nöqtə qoymadı', len(report()['list']) == 1, '1.5 s')
        stood += await put_down([(14.0, 22.6), (13.9, 25.2)], (16.8, 21.6))
        sc['shots'].append(await panel.shot('points_collect'))
        sc['shots'].append(await panel.shot('points_list', tab='manual'))
        spots = report()['list']
        off = [math.hypot(p['x'] - t[0], p['y'] - t[1]) for p, (t, _) in zip(spots, stood)]
        run.check(sc, 'Hər dayanmada bir nöqtə, düz robotun yerində (≤ 15 sm)',
                  len(spots) == 3 and max(off) <= 0.15,
                  f'{len(spots)} nöqtə, fərq {", ".join(f"{o * 100:.0f}" for o in off)} sm')
        run.check(sc, 'Dayanandan 3–5 saniyə sonra', all(2.5 <= t <= 5.0 for _, t in stood),
                  ', '.join(f'{t:.1f}' for _, t in stood) + ' s')
        await panel.send('point_finish')
        await wait_for(lambda: not report()['on'], 5)
        await joystick(panel, sim, [(13.9, 25.2), (12.6, 25.7)])
        await asyncio.sleep(4.5)
        run.check(sc, '"Bitdi"dən sonra nöqtə qoyulmadı', len(report()['list']) == 3, '')
        if len(spots) == 3:
            await go_there(sc, spots[0], stood[0][0], 0.25)
            await panel.send('point_route')
            ok, text, _ = await run.nav_done(300)
            await asyncio.sleep(1.5)
            d, _ = run.arrival(stood[-1][0])
            run.check(sc, 'Hamısını ardıcıl gəzdi, sonuncuda dayandı (≤ 25 sm)', ok and d <= 0.25,
                      f'{d * 100:.0f} sm: {text}')
        await panel.send('point_clear')
        await panel.send('home_go')
        await run.nav_done(200)
        run.end(sc)

    speeds = panel.state['speed']
    await panel.send('speed', manual=0.4)
    if SCENARIO != 'points_nomap':
        await on_the_map()
    put.clear()

    # ---------- where there is no map ----------
    sc = run.scenario('points_nomap', 'Xəritəsiz yerdə: nöqtələr yığılır, robot onlara qayıdır, '
                                      'xəritə ilə birlikdə saxlanılır')
    run.loc_until = time.monotonic()   # SLAM's map from here: not the map's localization
    old_map = panel.state['active_map']
    await panel.send('mode', mode='mapping', collect=True)
    on = await wait_for(lambda: panel.state['mode'] == 'mapping' and report()['on'], 120)
    run.check(sc, 'Xəritəsiz rejim açıldı, yığma özü başladı', on, '')
    if not on:
        run.end(sc)
        return
    # Round and back to the start: SLAM closes the loop, and corrects its map.
    places = [(18.4, 18.9), (16.8, 21.6), (14.0, 22.6), (15.3, 19.4)]
    stood = await put_down(places, sim.truth[:2])
    await joystick(panel, sim, [places[-1], (home['x'], home['y']), (18.4, 18.9), (16.8, 21.6)])
    await asyncio.sleep(1.0)
    await panel.send('point_finish')
    await asyncio.sleep(6.0)                      # SLAM's graph is told every 3 s
    spots = report()['list']
    slam = sim._lookup('map', 'base_footprint')
    run.check(sc, 'Hər dayanmada bir nöqtə', len(spots) == len(places), f'{len(spots)} nöqtə')
    # Seen from the robot, where it stands now, each point against its true place.
    to_world = compose(sim.truth, inverse(slam))

    def errors(points):
        return [math.hypot(*np.subtract(compose(to_world, (p['x'], p['y'], p['yaw']))[:2], t[:2]))
                for p, (t, _) in zip(points, stood) if p]

    def cm(values):
        return ', '.join(f'{v * 100:.0f}' for v in values) + ' sm'

    off = errors(spots)
    run.check(sc, 'Dövrədən sonra nöqtələr hələ düz yerindədir (≤ 25 sm)', max(off, default=9) <= 0.25,
              f'fərq {cm(off)}; xəritə ilə düzəlməsəydi {cm(errors(put))}')
    sc['shots'].append(await panel.shot('points_nomap'))
    if len(spots) == len(places):
        await go_there(sc, spots[0], stood[0][0], 0.30)
        await go_there(sc, spots[2], stood[2][0], 0.30)
    # Kept with the map: the next day the robot knows them.
    new_map = 'harness_points'
    await panel.send('save_map', name=new_map, activate=True)
    back = await wait_for(lambda: panel.state['active_map'] == new_map
                          and panel.state['mode'] == 'navigation'
                          and panel.state['mode_state'] == 'ready' and report()['list'], 150)
    run.check(sc, 'Xəritə saxlanandan sonra nöqtələr onunla qaldı',
              back and [p['name'] for p in report()['list']] == [p['name'] for p in spots],
              f'{len(report()["list"])} nöqtə')
    if back:
        await asyncio.sleep(3.0)
        await go_there(sc, report()['list'][3], stood[3][0], 0.30)
    await panel.send('point_clear')
    await panel.send('speed', manual=speeds['manual'])
    await panel.send('activate_map', name=old_map)
    await wait_for(lambda: panel.state['active_map'] == old_map
                   and panel.state['mode_state'] == 'ready', 120)
    if panel.state['active_map'] == old_map:      # the scenario's own map, and only that
        for path in glob.glob(os.path.join(HERE, 'home', '*', new_map + '.*')):
            os.remove(path)
    run.end(sc)


async def changed_hall(run, panel, sim, tables, home, trip):
    """The hall after things were moved, on the old map: a route, leg by leg."""
    legs = [(name, lambda n=name: panel.send('goto_table', name=n),
             (tables[name]['x'], tables[name]['y'], tables[name]['yaw']))
            for name in ('Masa 1', 'Masa 2', 'Masa 3')]
    legs.append(('Uzaq nöqtə', lambda: panel.send('goto', x=FAR[0], y=FAR[1]), (*FAR, None)))
    legs.append(('Ev', lambda: panel.send('home_go'), (home['x'], home['y'], home['yaw'])))
    for i, (name, start_cmd, target) in enumerate(legs):
        sc = run.scenario(f'changed_{i + 1}', f'Dəyişmiş zal, köhnə xəritə: {name}')
        n_ev = len(panel.events)
        # 600 s: home from the far point is ~30 m through the boxes at 0.3 m/s.
        ok, text, secs, d, a, w = await trip(sc, start_cmd, (*target[:2], target[2] or 0.0),
                                             timeout=600)
        if target[2] is None:
            a = 0.0
        lost = [e[2] for e in panel.events[n_ev:] if 'yeri' in e[2] or 'Mövqe' in e[2]]
        ls = loc_stats(w['loc'])
        run.check(sc, 'Hədəfə çatdı', ok, text)
        run.check(sc, 'Həqiqətən hədəfdə dayandı (≤ 20 sm, ≤ 15°)', ok and d < 0.2 and a < 15,
                  f'{d * 100:.0f} sm, {a:.0f}°: {run.split()}')
        run.check(sc, 'Yolda mövqe xətası kiçik qaldı (p95 ≤ 25 sm, ən çox ≤ 50 sm)',
                  bool(ls) and ls[1] <= 25 and ls[2] <= 50,
                  f'median {ls[0]:.0f}, p95 {ls[1]:.0f}, ən çox {ls[2]:.0f} sm, '
                  f'bucaq ən çox {ls[3]:.0f}°' if ls else 'ölçülmədi')
        run.check(sc, 'Travers ən çox 4 dəfə çəkildi', 1 <= w['plans'] <= 4,
                  f'{w["plans"]} dəfə')
        run.check(sc, 'Heç nəyə toxunmadı (≥ 3 sm)', w['min_world'] >= 0.03,
                  f'ən yaxın {w["min_world"] * 100:.0f} sm')
        sc['metrics'] = {'Vaxt': f'{secs:.0f} s', 'Hədəf xətası': f'{d * 100:.0f} sm / {a:.0f}°',
                         'Mövqe xətası (yolda)': (f'median {ls[0]:.0f} / p95 {ls[1]:.0f} / '
                                                  f'max {ls[2]:.0f} sm, {ls[3]:.0f}°') if ls else '-',
                         'Ən yaxın maneə': f'{w["min_world"] * 100:.0f} sm',
                         'Yolda dayanma': f'{w["stopped"]:.1f} s', **traverse_metrics(w)}
        if lost:
            sc['metrics']['Mövqe xəbərdarlıqları'] = '; '.join(lost[:3])
        if w['states']:
            sc['metrics']['loc_keeper'] = ', '.join(f'{k} {v}' for k, v in w['states'].items())
        print(f'{name}: ok={ok} {d * 100:.0f} cm, plans {w["plans"]}, loc {ls}, '
              f'clear {w["min_world"] * 100:.0f} cm, {secs:.0f} s: {text}; '
              f'loc_keeper {w["states"]}', flush=True)
        sc['shots'].append(await panel.shot(f'changed_{i + 1}'))
        run.end(sc)
        if not ok and panel.state and panel.state['nav']['active']:
            await panel.send('cancel')
            await asyncio.sleep(2.0)


async def orders(run, panel, sim, tables, home):
    """Delivery orders (rover_orders): one whole delivery, then one stopped and canceled."""
    def report():
        return (panel.state or {}).get('orders') or {'open': [], 'past': [], 'paused': False}

    def stage():
        r = report()
        return r['open'][0]['stage'] if r['open'] else None

    def spot(name):
        t = tables[name]
        return t['x'], t['y'], t['yaw']

    async def stays(seconds):
        p = sim.truth
        await asyncio.sleep(seconds)
        return math.hypot(sim.truth[0] - p[0], sim.truth[1] - p[1]) < 0.02

    def screen(what=None, **more):
        """Ask the robot's own screen: what it shows, or send what is typed on it."""
        body = json.dumps({'what': what, **more}).encode() if what else None
        req = urllib.request.Request(
            'http://127.0.0.1:8090' + ('/qr/order' if what else '/qr.json'),
            data=body, headers={'X-Rover-Kiosk': '1'})
        return urllib.request.urlopen(req, timeout=5).read().decode()

    # Orders an earlier demo left behind.
    for o in report()['open'][::-1]:
        await panel.send('order_cancel', id=o['id'])
        await panel.send('order_taken', id=o['id'])
    await panel.send('order_resume')
    await asyncio.sleep(1.0)

    sc = run.scenario('orders', 'Sifariş: Masa 2-dən götürür, Masa 1-də kodla təhvil verir, evə qayıdır')
    w = run.watch()
    t0 = time.monotonic()
    await panel.send('order_new', **{'from': 'Masa 2'}, to='Masa 1', recipient='Əli', note='qutu')
    came = await wait_for(lambda: stage() == 'loading', 150)
    await asyncio.sleep(1.5)
    d1, _ = run.arrival(spot('Masa 2'))
    run.check(sc, 'Götürmə yerinə özü getdi (≤ 20 sm)', came and d1 < 0.2, f'{d1 * 100:.0f} sm')
    run.check(sc, 'Yük təsdiqlənməyincə yerindən tərpənmədi', await stays(7.0), '7 s')
    sc['shots'].append(await panel.shot('orders_loading', tab='orders'))
    order = report()['open'][0] if came else {'id': 0, 'code': '0000'}
    await panel.send('order_loaded', id=order['id'])
    brought = await wait_for(lambda: stage() == 'handover', 150)
    await asyncio.sleep(1.5)
    d2, _ = run.arrival(spot('Masa 1'))
    run.check(sc, 'Yükü təhvil yerinə apardı (≤ 20 sm)', brought and d2 < 0.2, f'{d2 * 100:.0f} sm')
    shown = await asyncio.to_thread(screen)
    run.check(sc, 'Robotun ekranı sifarişi göstərir, kodu göstərmir',
              '"stage": "handover"' in shown and order['code'] not in json.dumps(
                  json.loads(shown)['order']), '')
    wrong = '1111' if order['code'] != '1111' else '2222'
    await asyncio.to_thread(screen, 'code', id=order['id'], code=wrong)
    await asyncio.sleep(1.0)
    run.check(sc, 'Səhv kod qəbul olunmadı', stage() == 'handover', '')
    sc['shots'].append(await panel.shot('orders_handover', tab='orders'))
    await asyncio.to_thread(screen, 'code', id=order['id'], code=order['code'])
    right = await wait_for(lambda: stage() == 'taking', 5)
    run.check(sc, 'Düzgün kod qəbul olundu, yük götürülənə qədər robot gözlədi',
              right and await stays(7.0), '7 s')
    await asyncio.to_thread(screen, 'taken', id=order['id'])
    done = await wait_for(lambda: not report()['open'], 5) and \
        report()['past'][0]['stage'] == 'done'
    back = await wait_for(lambda: math.hypot(sim.truth[0] - home['x'],
                                             sim.truth[1] - home['y']) < 0.2
                          and not panel.state['nav']['active'], 150)
    await run.stop_watch(w)
    secs = time.monotonic() - t0
    await asyncio.sleep(1.5)
    d3, _ = run.arrival((home['x'], home['y'], home['yaw']))
    run.check(sc, 'Sifariş bağlandı və robot evə qayıtdı (≤ 20 sm)', done and back,
              f'{d3 * 100:.0f} sm')
    sc['metrics'] = {'Bütün sifariş': f'{secs:.0f} s', 'Götürmə yeri xətası': f'{d1 * 100:.0f} sm',
                     'Təhvil yeri xətası': f'{d2 * 100:.0f} sm', 'Ev xətası': f'{d3 * 100:.0f} sm'}
    run.end(sc)

    sc = run.scenario('orderstop', 'Sifariş yolda: STOP basılır, sonra sifariş yüklə birlikdə ləğv olunur')
    await panel.send('order_new', **{'from': 'Masa 1'}, to='Masa 2')
    await wait_for(lambda: sim.speed() > 0.3, 30)
    await panel.send('stop')
    # At rest over half a second: braking takes that long, and a tick the
    # simulator is late with looks like standing.
    await asyncio.sleep(0.5)
    halted = await wait_for(lambda: sim.speed(0.5) < 0.01, 5, 0.05)
    paused = await wait_for(lambda: report()['paused'], 5)
    run.check(sc, 'STOP robotu dayandırdı və sifarişləri saxladı', halted and paused,
              report().get('paused_why', ''))
    await panel.send('resume')
    run.check(sc, 'STOP açılandan sonra robot özbaşına yola düşmədi', await stays(12.0), '12 s')
    await panel.send('order_resume')
    came = await wait_for(lambda: stage() == 'loading', 150)
    run.check(sc, 'Operator davam etdirəndə sifariş qaldığı yerdən getdi', came, '')
    order = report()['open'][0] if report()['open'] else {'id': 0}
    await panel.send('order_loaded', id=order['id'])
    await wait_for(lambda: sim.speed() > 0.3, 30)
    await panel.send('order_cancel', id=order['id'])
    returned = await wait_for(lambda: stage() == 'unloading', 150)
    await asyncio.sleep(1.5)
    d4, _ = run.arrival(spot('Masa 1'))
    run.check(sc, 'Ləğv olunan sifarişin yükü geri gətirildi (≤ 20 sm)', returned and d4 < 0.2,
              f'{d4 * 100:.0f} sm')
    await panel.send('order_taken', id=order['id'])
    ended = await wait_for(lambda: not report()['open'], 5) and \
        report()['past'][0]['stage'] == 'canceled'
    run.check(sc, 'Yük götürüləndən sonra sifariş "ləğv edildi" kimi bağlandı', ended, '')
    await wait_for(lambda: math.hypot(sim.truth[0] - home['x'], sim.truth[1] - home['y']) < 0.2
                   and not panel.state['nav']['active'], 150)
    sc['shots'].append(await panel.shot('orders_end', tab='orders'))
    run.end(sc)


def ahead(p0, p1):
    """How far p1 is from p0 along p0's heading (the camera's side: +)."""
    return (p1[0] - p0[0]) * math.cos(p0[2]) + (p1[1] - p0[1]) * math.sin(p0[2])


async def turned(run, panel, sim, tables, home, trip):
    """The platform turned round under the sensors: noticed, corrected with one press, right."""
    global START, GEO, BODY
    # ---------- driven straight, nobody told the program ----------
    sc = run.scenario('turned_seen', 'Platforma əksinə çevrilib, proqrama deyilməyib: robot özü görür')
    p0 = sim.truth
    t = time.monotonic()
    while time.monotonic() - t < 6 and not panel.state['mount']:
        await panel.send('joy', x=0.0, y=0.5)
        await asyncio.sleep(0.1)
    await asyncio.sleep(1.0)
    gone = ahead(p0, sim.truth)
    run.check(sc, '"İrəli" əmrində əksinə getdiyini görüb dayandı (≤ 35 sm)',
              panel.state['mount'] == 'platform' and -0.35 < gone < 0.0, f'{gone * 100:.0f} sm')
    n = len(panel.events)
    p1 = sim.truth
    await panel.send('goto_table', name='Masa 1')
    for _ in range(10):
        await panel.send('joy', x=0.0, y=0.5)
        await asyncio.sleep(0.1)
    said = [e[2] for e in panel.events[n:] if 'platforma çevrilib' in e[2]]
    run.check(sc, 'Düzələnə qədər hərəkət etmir, səbəbini deyir',
              bool(said) and math.dist(sim.truth[:2], p1[:2]) < 0.02, said[0] if said else '')
    sc['shots'].append(await panel.shot('turned_bar'))
    bar = await panel.js("getComputedStyle(document.getElementById('mountBar')).display + ' ' + "
                         "document.getElementById('mountText').textContent + ' ' + state.mount")
    bar = bar.get('result', {}).get('value') or 'none'
    run.check(sc, 'Paneldə "Düzəlt" zolağı göründü', not bar.startswith('none'), bar)
    # Let go without correcting it: the next turn on the spot tells as well.
    await panel.send('stop')
    await asyncio.sleep(0.5)
    await panel.send('resume')
    await wait_for(lambda: not panel.state['operator_stop'] and not panel.state['mount'], 3)
    p0 = sim.truth
    t = time.monotonic()
    while time.monotonic() - t < 8 and not panel.state['mount']:
        await panel.send('joy', x=-0.8, y=0.0)
        await asyncio.sleep(0.1)
    await asyncio.sleep(1.0)
    angle = math.degrees(abs(wrap(sim.truth[2] - p0[2])))
    guard = panel.state['guard']
    # With the real lidar's 450 rays 46-54 degrees (test_motion_guard); the
    # simulated one has 180 and needs longer.
    run.check(sc, 'Yerində dönəndə də görür, heç yerə getməmiş (≤ 120°)',
              panel.state['mount'] == 'platform' and guard['axle'] == 'reversed' and angle < 120,
              f'{angle:.0f}°, ox: {guard["axle"]}, istiqamət: {guard["direction"]}')
    run.end(sc)

    # ---------- corrected with one press ----------
    sc = run.scenario('turned_fixed', '"Düzəlt" basılır, robot yenidən başlayır')
    await panel.js("document.getElementById('mountFix').click(); 1")
    await asyncio.sleep(1.5)
    sc['shots'].append(await panel.shot('turned_ask'))
    await panel.js("document.getElementById('modalOk').click(); 1")
    await wait_for(lambda: robot_profile.load() == REAL_BUILD, 5)
    run.check(sc, 'Proqramdakı quruluş robotun əsl quruluşu oldu', robot_profile.load() == REAL_BUILD)
    await asyncio.sleep(1.0)
    sc['shots'].append(await panel.shot('turned_saved'))
    # On the robot its service restarts by itself; here the demo is started
    # again with the robot where it stands (its frame is now at the real axle).
    lidar = GEO['lidar']['x']
    GEO = robot_profile.derive(REAL_BUILD)
    BODY = [(x - math.copysign(PAD, x), y - math.copysign(PAD, y)) for x, y in GEO['footprint']]
    at = compose(sim.truth, (lidar - GEO['lidar']['x'], 0.0, 0.0))
    await panel.ws.close()
    env = dict(os.environ, SIM_DETECTOR='0')
    await asyncio.to_thread(subprocess.run, [os.path.join(HERE, 'down.sh')], capture_output=True)
    START = at
    sim.exact_odom = None
    panel.state = None
    t = time.monotonic()
    await asyncio.to_thread(subprocess.run, [os.path.join(HERE, 'up.sh'), *map(str, at)],
                            capture_output=True, env=env)
    await panel.connect()
    ready = await wait_for(lambda: panel.state and panel.state['mode_state'] == 'ready'
                           and panel.state.get('pose'), 120)
    await asyncio.sleep(2.0)
    st = panel.state
    err = math.hypot(st['pose']['x'] - sim.truth[0], st['pose']['y'] - sim.truth[1])
    run.check(sc, 'Yenidən başlayıb yerini özü tapdı (≤ 15 sm)',
              ready and st['loc_confirmed'] and err < 0.15, f'{err * 100:.0f} sm')
    run.end(sc)

    # ---------- and every command goes the right way ----------
    sc = run.scenario('turned_right', 'Düzəlişdən sonra: düymələr, masalar, evə qayıtma')
    for name, y, x, way in (('İrəli', 0.6, 0.0, 1), ('Geri', -0.6, 0.0, -1)):
        p0 = sim.truth
        for _ in range(20):
            await panel.send('joy', x=x, y=y)
            await asyncio.sleep(0.1)
        await wait_for(lambda: sim.speed(0.2) < 0.01, 5, 0.02)
        gone = ahead(p0, sim.truth)
        run.check(sc, f'{name}: kameranın {"baxdığı" if way > 0 else "əks"} tərəfinə',
                  gone * way > 0.2, f'{gone * 100:+.0f} sm')
    for name, x, way in (('Sola', -0.6, 1), ('Sağa', 0.6, -1)):
        p0 = sim.truth
        for _ in range(12):
            await panel.send('joy', x=x, y=0.0)
            await asyncio.sleep(0.1)
        await wait_for(lambda: sim.speed(0.2) < 0.01, 5, 0.02)
        await asyncio.sleep(0.5)
        by = math.degrees(wrap(sim.truth[2] - p0[2]))
        run.check(sc, f'{name} döndü', by * way > 10, f'{by:+.0f}°')
    for name in ('Masa 1', 'Masa 3'):
        m = tables[name]
        ok, text, secs, d, a, w = await trip(sc, lambda n=name: panel.send('goto_table', name=n),
                                             (m['x'], m['y'], m['yaw']))
        run.check(sc, f'{name}: çatdı (≤ 20 sm, ≤ 15°)', ok and d < 0.2 and a < 15,
                  f'{d * 100:.0f} sm, {a:.0f}°, {secs:.0f} s: {run.split()}')
    ok, text, secs, d, a, w = await trip(sc, lambda: panel.send('home_go'),
                                         (home['x'], home['y'], home['yaw']))
    run.check(sc, 'Evə qayıtdı (≤ 20 sm)', ok and d < 0.2, f'{d * 100:.0f} sm, {a:.0f}°')
    guard = panel.state['guard']
    run.check(sc, 'Yolda robot quruluşun düz olduğunu özü də təsdiqlədi',
              guard['direction'] == 'ok' and guard['axle'] == 'ok' and not panel.state['mount'],
              f'istiqamət: {guard["direction"]}, ox: {guard["axle"]}')
    sc['shots'].append(await panel.shot('turned_after'))
    run.end(sc)
    await facing(run, panel, sim, tables, trip)


async def facing(run, panel, sim, tables, trip):
    """The whole robot picked up and put down facing the other way: it finds itself."""
    global START
    sc = run.scenario('turned_facing', 'Robot götürülüb üzü əks tərəfə yerə qoyulur')
    p0 = sim.truth
    new = (p0[0], p0[1], wrap(p0[2] + math.pi))
    before = (panel.state.get('map_changes') or {}).get('learned') or []
    n = len(panel.events)
    START = compose(new, inverse(sim.exact_odom if EXACT else sim.odom_est))
    sim.put_down(new)
    t = time.monotonic()
    await asyncio.sleep(1.0)

    def found():
        pose = panel.state.get('pose')
        return (pose and abs(wrap(pose['yaw'] - sim.truth[2])) < math.radians(8)
                and math.hypot(pose['x'] - sim.truth[0], pose['y'] - sim.truth[1]) < 0.2)
    knows = await wait_for(found, 40)
    run.check(sc, 'Yerini və baxdığı tərəfi özü yenidən tapdı', bool(knows),
              f'{time.monotonic() - t:.0f} s: ' + '; '.join(e[2] for e in panel.events[n:]))
    # Standing longer with a wrong position, the walls it sees would have gone
    # onto the map as new obstacles (map_updater: 15 s).
    await asyncio.sleep(10)
    changes = panel.state.get('map_changes') or {}
    stray = [o for o in changes.get('learned') or []
             if math.hypot(o['x'] - BOX[0], o['y'] - BOX[1]) > BOX[2]
             and all(math.hypot(o['x'] - q['x'], o['y'] - q['y']) > 0.3 for q in before)]
    run.check(sc, 'Bu vaxt xəritəyə yanlış maneə yazılmadı', not stray,
              ', '.join(f"({o['x']:.1f}, {o['y']:.1f})" for o in stray) or 'yoxdur')
    m = tables['Masa 1']
    ok, text, secs, d, a, w = await trip(sc, lambda: panel.send('goto_table', name='Masa 1'),
                                         (m['x'], m['y'], m['yaw']))
    run.check(sc, 'Masa 1: çatdı (≤ 20 sm, ≤ 15°)', ok and d < 0.2 and a < 15,
              f'{d * 100:.0f} sm, {a:.0f}°, {secs:.0f} s: {run.split()}')
    run.end(sc)


async def joystick(panel, sim, places):
    """Drive through the places as an operator would; (where it went, m)."""
    driven, length = [sim.truth[:2]], 0.0
    for x, y in places[1:]:
        t0 = time.monotonic()
        while time.monotonic() - t0 < 60:
            p = sim.truth
            away = math.hypot(x - p[0], y - p[1])
            if away < (0.15 if (x, y) == places[-1] else 0.5):
                break
            turn = wrap(math.atan2(y - p[1], x - p[0]) - p[2])
            await panel.send('joy', x=max(-1.0, min(1.0, -1.5 * turn)),
                             y=max(0.0, math.cos(turn)) if abs(turn) < 1.0 else 0.0)
            await asyncio.sleep(0.1)
            d = math.hypot(sim.truth[0] - driven[-1][0], sim.truth[1] - driven[-1][1])
            if d > 0.05:
                length += d
                driven.append(sim.truth[:2])
    await panel.send('joy', x=0, y=0)
    return driven, length


async def tracks(run, panel, sim, tables, home):
    """Taught ways (rover_tracks): drive one by joystick, then the robot drives it again."""
    # An S through the hall: nobody planning the shortest way would go like this.
    corners = [(home['x'], home['y']), (18.4, 18.9), (16.8, 21.6), (14.0, 22.6), (13.9, 25.2),
               (10.6, 26.3), (8.9, 29.2)]
    side = 1.0
    name = 'sınaq yolu'
    # Nav2 stops within 15 cm of a goal by the robot's own place on the map,
    # which is 5-10 cm off the truth measured here.
    end_ok = 0.25

    def report():
        return (panel.state or {}).get('tracks') or {'recording': None, 'run': None, 'tracks': []}

    def stage():
        return report()['run']['stage'] if report()['run'] else None

    def over(line, border):
        """How far the robot's true outline is beyond the borders (m; negative: inside)."""
        return max(polyline_distance(p, line) for p in body_polygon(sim.truth)) - border

    async def follow(line, border, until, timeout):
        """Watch a drive along the line until `until()`: how it kept to it."""
        seen = {'over': -1e9, 'off': [], 'near': [1e9] * len(line), 'done': False}
        await wait_for(lambda: stage() in ('approach', 'opening', 'follow'), 5)
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            await asyncio.sleep(0.05)
            p = sim.truth
            if stage() == 'follow':
                seen['over'] = max(seen['over'], over(line, border))
                seen['off'].append(polyline_distance(p[:2], line))
            seen['near'] = [min(n, math.hypot(p[0] - q[0], p[1] - q[1]))
                            for n, q in zip(seen['near'], line)]
            if until():
                seen['done'] = True
                break
        return seen

    for t in report()['tracks']:
        if t['name'] == name:
            await panel.send('track_delete', name=name)
    if report()['recording']:
        await panel.send('track_discard')

    # ---------- taught ----------
    sc = run.scenario('teach', 'Yol öyrədilir: operator robotu düymələrlə sürür, nöqtələr özü yazılır')
    speeds = panel.state['speed']
    await panel.send('speed', manual=0.4)
    await panel.send('track_record')
    started = await wait_for(lambda: report()['recording'], 5)
    driven, length = await joystick(panel, sim, corners)
    sc['shots'].append(await panel.shot('tracks_teach'))
    await asyncio.sleep(1.5)
    await panel.send('track_finish')
    await wait_for(lambda: report()['recording'] and not report()['recording']['on'], 5)
    rec = report()['recording'] or {'points': 0, 'length': 0.0, 'line': [[0, 0], [1, 1]]}
    end = sim.truth
    run.check(sc, 'Yazma başladı, nöqtələr sürdükcə özü əlavə olundu (≤ 20 sm-dən bir)',
              started and rec['points'] >= length / 0.25, f'{rec["points"]} nöqtə, {length:.1f} m')
    # The line is where the robot believed it was; the truth is what the test knows.
    wrong = max(polyline_distance(p, rec['line']) for p in driven)
    run.check(sc, 'Yazılan xətt həqiqətən sürülən yoldur (≤ 15 sm)', wrong <= 0.15,
              f'ən çox {wrong * 100:.0f} sm fərq')
    sc['shots'].append(await panel.shot('tracks_save', tab='manual'))
    await panel.send('track_save', name=name, left=side, right=side)
    saved = await wait_for(lambda: any(t['name'] == name for t in report()['tracks']), 5)
    run.check(sc, 'Yol adı ilə yadda saxlanıldı', saved, '')
    await panel.send('speed', manual=speeds['manual'])
    sc['metrics'] = {'Yol': f'{rec["length"]:.1f} m, {rec["points"]} nöqtə',
                     'Düz xətt olsaydı': f'{math.dist(corners[0], corners[-1]):.1f} m'}
    run.end(sc)

    # ---------- repeated, backwards ----------
    line = rec['line']
    sc = run.scenario('repeat', 'Robot öyrədilmiş yolu özü geri gedir: sağında və solunda virtual sərhəd')
    t0 = time.monotonic()
    await panel.send('track_go', name=name, reverse=True)
    way = asyncio.create_task(follow(line, side, lambda: stage() is None, 150))
    await wait_for(lambda: sim.speed() > 0.2, 30)
    first = time.monotonic() - t0
    await asyncio.sleep(12)
    sc['shots'].append(await panel.shot('tracks_repeat'))
    seen = await way
    secs = time.monotonic() - t0
    await asyncio.sleep(1.5)
    d, _ = run.arrival((line[0][0], line[0][1], 0.0))
    run.check(sc, 'Yolun əvvəlinə qayıtdı (≤ 25 sm)', seen['done'] and d < end_ok,
              f'{d * 100:.0f} sm: {run.split()}')
    run.check(sc, 'Robotun heç bir hissəsi virtual sərhədi aşmadı (≤ 10 sm lokallaşma xətası)',
              seen['over'] <= 0.10, f'sərhədə ən yaxın {-seen["over"] * 100:.0f} sm')
    off = sorted(seen['off']) or [9.9]
    run.check(sc, 'Xəttin üstü ilə getdi, döngələri kəsmədi (median ≤ 20 sm, ən çox ≤ 45 sm)',
              off[len(off) // 2] <= 0.20 and off[-1] <= 0.45,
              f'median {off[len(off) // 2] * 100:.0f} sm, ən çox {off[-1] * 100:.0f} sm')
    sc['metrics'] = {'Vaxt': f'{secs:.0f} s (yola çıxana qədər {first:.0f} s)',
                     'Xəttdən kənar': f'median {off[len(off) // 2] * 100:.0f} sm, ən çox {off[-1] * 100:.0f} sm',
                     'Sərhədə ən yaxın': f'{-seen["over"] * 100:.0f} sm'}
    run.end(sc)

    # ---------- forwards, stopped on the way ----------
    sc = run.scenario('trackstop', 'Yol irəli gedilir, ortada STOP: robot yalnız operator deyəndə davam edir')
    await panel.send('track_go', name=name, reverse=False)
    way = asyncio.create_task(follow(line, side, lambda: stage() == 'stopped', 120))
    await wait_for(lambda: report()['run'] and report()['run']['done'] > 8.0, 90)
    await panel.send('stop')
    await asyncio.sleep(0.5)
    halted = await wait_for(lambda: sim.speed(0.5) < 0.01, 5, 0.05)
    a = await way
    run.check(sc, 'STOP robotu dayandırdı, yol yarımçıq qaldı', halted and a['done'],
              f'{(report()["run"] or {}).get("done", 0):.1f} m-də')
    await panel.send('resume')
    p = sim.truth
    await asyncio.sleep(8.0)
    run.check(sc, 'STOP açılandan sonra özbaşına yola düşmədi',
              math.dist(p[:2], sim.truth[:2]) < 0.02, '8 s')
    await panel.send('track_resume')
    b = await follow(line, side, lambda: stage() is None, 120)
    await asyncio.sleep(1.5)
    d, turned = run.arrival(end)
    run.check(sc, 'Davam etdiriləndə qaldığı yerdən sona çatdı (≤ 25 sm, ≤ 15°)',
              b['done'] and d < end_ok and turned < 15, f'{d * 100:.0f} sm, {turned:.0f}°')
    missed = max(min(u, v) for u, v in zip(a['near'], b['near']))
    run.check(sc, 'Yolun heç bir hissəsi buraxılmadı (hər döngənin ≤ 45 sm yanından keçdi)',
              missed <= 0.45, f'ən uzağı {missed * 100:.0f} sm')
    run.check(sc, 'Virtual sərhəd aşılmadı', max(a['over'], b['over']) <= 0.10,
              f'sərhədə ən yaxın {-max(a["over"], b["over"]) * 100:.0f} sm')
    run.end(sc)

    # ---------- somebody in the way ----------
    sc = run.scenario('trackblocked', 'Yolun ortasında adam dayanır: robot sərhədi aşmır, adam gedəndə keçir')
    narrow = 0.8
    await panel.send('track_sides', name=name, left=narrow, right=narrow)
    await asyncio.sleep(0.5)
    a, b = (14.0, 22.6), (13.9, 25.2)
    sim.people['yolda'] = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
    await panel.send('track_go', name=name, reverse=True)
    way = asyncio.create_task(follow(line, narrow, lambda: stage() is None, 240))
    await wait_for(lambda: math.dist(sim.truth[:2], sim.people['yolda']) < 2.0, 60)
    await asyncio.sleep(20)
    sc['shots'].append(await panel.shot('tracks_blocked'))
    behind = sim.truth[1] > sim.people['yolda'][1]     # it comes from the far end
    run.check(sc, 'Ara bağlı olanda robot adamın qarşısında qaldı', behind and stage() is not None,
              f'mərhələ {stage()}')
    del sim.people['yolda']
    seen = await way
    await asyncio.sleep(1.5)
    d, _ = run.arrival((line[0][0], line[0][1], 0.0))
    run.check(sc, 'Adam gedəndən sonra yolu özü bitirdi (≤ 25 sm)', seen['done'] and d < end_ok,
              f'{d * 100:.0f} sm')
    run.check(sc, 'Bütün bu müddətdə virtual sərhəd aşılmadı', seen['over'] <= 0.10,
              f'sərhədə ən yaxın {-seen["over"] * 100:.0f} sm')
    run.end(sc)

    # ---------- somebody beside whom there is room ----------
    sc = run.scenario('trackaround', 'Adam xəttin üstündədir, amma yer var: robot sərhədin içi ilə yanından keçir')
    wide = 1.5
    await panel.send('track_sides', name=name, left=wide, right=wide)
    await asyncio.sleep(0.5)
    sim.people['yanda'] = ((16.8 + 14.0) / 2, (21.6 + 22.6) / 2)
    w = run.watch()
    await panel.send('track_go', name=name, reverse=False)
    seen = await follow(line, wide, lambda: (report()['run'] or {}).get('done', 0) > 9.5, 90)
    await run.stop_watch(w)
    run.check(sc, 'Adamın yanından keçib yoluna davam etdi', seen['done'], '')
    run.check(sc, 'Adama yaxınlaşmadı (≥ 25 sm)', w['min_people'] >= 0.25,
              f'ən yaxın {w["min_people"] * 100:.0f} sm')
    run.check(sc, 'Bunun üçün sərhədi aşmadı', seen['over'] <= 0.10,
              f'sərhədə ən yaxın {-seen["over"] * 100:.0f} sm')
    sc['shots'].append(await panel.shot('tracks_around'))
    del sim.people['yanda']
    # Redrawn from beside the line, its way once ran on beside it to the end.
    await follow(line, wide, lambda: (report()['run'] or {}).get('done', 0) > 11.5, 30)
    back = await follow(line, wide, lambda: (report()['run'] or {}).get('done', 0) > 14.0, 30)
    run.check(sc, 'Ötəndən sonra xəttin üstünə qayıtdı (≤ 45 sm)',
              back['done'] and max(back['off']) <= 0.45,
              f'{max(back["off"], default=9.99) * 100:.0f} sm')
    run.end(sc)

    # ---------- an ordinary goal in the middle of a way ----------
    sc = run.scenario('trackleft', 'Yolun ortasında başqa hədəf verilir: virtual sərhədlər götürülür')
    t = tables['Masa 1']
    n_ev = len(panel.events)
    await panel.send('goto_table', name='Masa 1')     # outside the borders
    await asyncio.sleep(3.0)
    ok = await wait_for(lambda: not panel.state['nav']['active'], 120)
    await asyncio.sleep(3.0)
    d, _ = run.arrival((t['x'], t['y'], t['yaw']))
    run.check(sc, 'Sərhədin kənarındakı masaya çatdı (≤ 20 sm)', ok and d < 0.2, f'{d * 100:.0f} sm')
    run.check(sc, 'Hədəfin yolu köhnə sərhədlərə görə rədd olunmadı',
              not any('tapa bilmədi' in e[2] for e in panel.events[n_ev:]), '')
    run.check(sc, 'Yol dayandırıldı və özü davam etmədi', stage() == 'stopped',
              '; '.join(e[2] for e in panel.events[n_ev:])[:120])
    await panel.send('track_forget')
    await panel.send('track_delete', name=name)
    gone = await wait_for(lambda: not report()['run']
                          and all(t['name'] != name for t in report()['tracks']), 5)
    run.check(sc, 'Yol silindi', gone, '')
    await panel.send('home_go')
    await wait_for(lambda: math.hypot(sim.truth[0] - home['x'], sim.truth[1] - home['y']) < 0.2
                   and not panel.state['nav']['active'], 120)
    run.end(sc)

    # ---------- a round: it ends where it starts ----------
    sc = run.scenario('trackround', 'Dövrə: yolun sonu başındadır, robot dövrəni kəsmədən tam gedir')
    await asyncio.sleep(1.5)
    begin = sim.truth[:2]
    await panel.send('speed', manual=0.4)
    await panel.send('track_record')
    await wait_for(lambda: report()['recording'], 5)
    await joystick(panel, sim, [begin, (16.9, 19.6), (15.6, 21.4), (13.2, 20.9), (12.9, 18.6), (14.4, 17.5),
                    begin])
    await asyncio.sleep(1.5)
    await panel.send('track_finish')
    await wait_for(lambda: report()['recording'] and not report()['recording']['on'], 5)
    line = report()['recording']['line']
    await panel.send('track_save', name=name, left=side, right=side)
    await panel.send('speed', manual=speeds['manual'])
    await wait_for(lambda: any(t['name'] == name for t in report()['tracks']), 5)
    await panel.send('track_go', name=name, reverse=False)
    way = asyncio.create_task(follow(line, side, lambda: stage() is None, 150))
    await asyncio.sleep(12)
    parts = (report()['run'] or {}).get('parts', 0)
    sc['shots'].append(await panel.shot('tracks_round'))
    seen = await way
    await asyncio.sleep(1.5)
    d, _ = run.arrival((*line[-1], 0.0))
    run.check(sc, 'Dövrənin hər yerindən keçdi (≤ 45 sm)', seen['done'] and max(seen['near']) <= 0.45,
              f'{parts} hissə, ən uzağı {max(seen["near"]) * 100:.0f} sm')
    run.check(sc, 'Başladığı yerə qayıtdı (≤ 25 sm)', d < end_ok, f'{d * 100:.0f} sm')
    run.check(sc, 'Virtual sərhəd aşılmadı', seen['over'] <= 0.10,
              f'sərhədə ən yaxın {-seen["over"] * 100:.0f} sm')
    await panel.send('track_delete', name=name)
    run.end(sc)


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

    run.world_info = None
    if SCENARIO in ('changed', 'mapless'):
        from scipy import ndimage
        stops = [START[:2]] + [(tables[n]['x'], tables[n]['y']) for n in ('Masa 1', 'Masa 2', 'Masa 3')] \
            + [FAR, START[:2]]
        world, boxes, gone, groups = make_changed_world(
            os.path.join(HERE, 'world', 'Texnopark_world.yaml'), os.path.join(OUT, 'world'), stops)
        os.environ['SIM_WORLD'] = world
        g = Grid(world)
        run.world = (ndimage.distance_transform_edt(g.img >= 100) * g.res, g)
        run.world_info = {'yaml': world, 'boxes': boxes, 'removed': int(gone), 'of': int(groups)}
        print(f'changed hall: {len(boxes)} new boxes, {gone} of {groups} small things removed',
              flush=True)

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
    t_located = time.monotonic()   # error "all the way" counts from here, not the boot

    async def trip(sc, start_cmd, target, timeout=150, label=''):
        w = run.watch()
        t = time.monotonic()
        await start_cmd()
        ok, text, secs = await run.nav_done(timeout)
        await run.stop_watch(w)
        await asyncio.sleep(1.5)
        d, a = run.arrival(target)
        return ok, text, time.monotonic() - t, d, a, w

    # ---------- wrap up ----------
    async def wrap_up():
        run.current = None
        # Standing still only: while moving, the panel's 5 Hz pose lags the 20 Hz
        # ground truth by up to 0.2 s, which alone looks like 9 cm at 0.45 m/s.
        loc_err = []
        fr = run.frames
        for i in range(5, len(fr)):
            win = fr[i - 5:i + 1]
            if win[-1].get('sc') in ('mapless', 'points_nomap'):
                continue
            if all('e' in q and q.get('ms') == 'ready' and abs(q['v']) < 0.005 and abs(q['w']) < 0.01
                   for q in win) and math.hypot(win[-1]['x'] - win[0]['x'],
                                                win[-1]['y'] - win[0]['y']) < 0.003:
                loc_err.append(math.hypot(fr[i]['e'][0] - fr[i]['x'], fr[i]['e'][1] - fr[i]['y']))
        with sim.lock:
            until = getattr(run, 'loc_until', float('inf'))
            errs = sorted(h[1] for h in sim.loc_hist if t_located <= h[0] < until)
        loc_all = ({'median': errs[len(errs) // 2] * 100, 'p95': errs[int(len(errs) * 0.95)] * 100,
                    'max': errs[-1] * 100} if errs else None)
        summary = {
            'scenarios': run.scenarios, 'duration': run.t(),
            'loc_error_cm': {'median': float(np.median(loc_err) * 100),
                             'p95': float(np.percentile(loc_err, 95) * 100),
                             'max': float(np.max(loc_err) * 100)} if loc_err else
            {'median': float('nan'), 'p95': float('nan'), 'max': float('nan')},
            'box': BOX, 'start': START, 'tables': tables, 'home': home, 'body': BODY,
            'loc_error_all_cm': loc_all, 'world': run.world_info,
            'events': [(round(t - run.t0, 2), lv, tx) for t, lv, tx in panel.events],
        }
        with open(os.path.join(OUT, 'frames.json'), 'w') as f:
            json.dump(run.frames, f, separators=(',', ':'))
        with open(os.path.join(OUT, 'summary.json'), 'w') as f:
            json.dump(summary, f, ensure_ascii=False, indent=1)
        passed = sum(sc['passed'] for sc in run.scenarios)
        print(f'\n{passed}/{len(run.scenarios)} scenarios passed in {run.t():.0f} s; '
              f'localization error median {summary["loc_error_cm"]["median"]:.1f} cm, '
              f'p95 {summary["loc_error_cm"]["p95"]:.1f} cm (standing); all the way: {loc_all}',
              flush=True)
        panel.close()
        await panel.ws.close()
        restore_profile()
        # Exit status for tools/check_all.sh: 0 only when every scenario passed.
        os._exit(0 if passed == len(run.scenarios) else 1)

    if SCENARIO in ('changed', 'mapless'):
        # At the real robot's top speed (0.3 m/s, hoverboard drive), not the
        # simulation's 0.52: its look-ahead, and how wide it takes corners
        # between boxes, grows with speed. Set back after.
        speed = float(os.environ.get('HARNESS_NAV_SPEED', '0.3'))
        before = panel.state['speed']['nav']
        await panel.send('speed', nav=speed)
        try:
            if SCENARIO == 'changed':
                await changed_hall(run, panel, sim, tables, home, trip)
            await mapless(run, panel, sim, tables, home)
        finally:
            await panel.send('speed', nav=before)
            await asyncio.sleep(0.5)
        await wrap_up()

    if SCENARIO == 'facing':
        await facing(run, panel, sim, tables, trip)
        await wrap_up()
    if SCENARIO == 'turned':
        await turned(run, panel, sim, tables, home, trip)
        await wrap_up()
    if SCENARIO == 'orders':
        await orders(run, panel, sim, tables, home)
        await wrap_up()
    if SCENARIO == 'tracks':
        await tracks(run, panel, sim, tables, home)
        await wrap_up()
    if SCENARIO in ('points', 'points_nomap'):
        await points(run, panel, sim, home)
        await wrap_up()

    # ---------- S1: unmapped obstacle ----------
    sc = run.scenario('box', 'Masa 1-ə get: yolda xəritədə olmayan qutu var')
    m1 = tables['Masa 1']
    ok, text, secs, d, a, w = await trip(sc, lambda: panel.send('goto_table', name='Masa 1'),
                                         (m1['x'], m1['y'], m1['yaw']))
    run.check(sc, 'Masaya çatdı', ok, text)
    run.check(sc, 'Qutuya toxunmadı (lidar gördü, yolu dəyişdi)', w['min_box'] > 0.05,
              f'ən yaxın məsafə {w["min_box"] * 100:.0f} sm')
    # The box is beside the first traverse's straight leg, outside the
    # robot's circle: kept as it was (IsPathValid), the robot passed it at
    # 11 cm (2026-12-21); NavFn's path redrawn every second kept 26-30 cm.
    run.check(sc, 'Qutu xəttə yaxın düşəndə yeni travers çəkildi və robot ondan aralı keçdi (≥ 20 sm)',
              w['plans'] >= 2 and w['min_box'] >= 0.20,
              f'{w["plans"]} dəfə çəkildi, qutuya ən yaxın {w["min_box"] * 100:.0f} sm')
    run.check(sc, 'Dayanma nöqtəsi dəqiqdir (≤ 20 sm, ≤ 15°)', d < 0.2 and a < 15,
              f'{d * 100:.0f} sm, {a:.0f}°: {run.split()}')
    # The traverse: drawn before it set off, again when the box came near it
    # (seen only from close by), not every second as before (21 plans here).
    run.check(sc, 'Travers saxlanıldı: yalnız maneə xəttə yaxın düşəndə yenidən çəkildi',
              1 <= w['plans'] <= 6, f'{w["plans"]} dəfə çəkildi, səfər {secs:.0f} s')
    off = sorted(w['off_plan'])
    run.check(sc, 'Robot xəttin üstü ilə getdi (öz hesabına median ≤ 5 sm, ən çox ≤ 25 sm)',
              bool(off) and off[len(off) // 2] <= 0.05 and off[-1] <= 0.25,
              traverse_metrics(w)['Xətdən kənar (öz hesabına)'])
    sc['metrics'] = {'Vaxt': f'{secs:.0f} s', 'Qutuya ən yaxın': f'{w["min_box"] * 100:.0f} sm',
                     'Hədəf xətası': f'{d * 100:.0f} sm / {a:.0f}°',
                     'Yolda dayanma': f'{w["stopped"]:.1f} s', **traverse_metrics(w)}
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
    # The learned layer lies over the saved map's: until 2026-12-28 it wiped it.
    walls = await asyncio.to_thread(sim.walls_planned_with)
    run.check(sc, 'Planlayıcı xəritənin bütün divarlarını bilir (≥ 95 %)',
              walls is not None and walls >= 0.95,
              'xəritəsi gəlmədi' if walls is None else f'{walls * 100:.0f} %')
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
    # Each table of the route is a goal of its own: one traverse per leg at least.
    run.check(sc, 'Hər ayaq üçün travers bir dəfə çəkildi (maneə olmayanda yenisi yoxdur)',
              2 <= w['plans'] <= 4, f'{w["plans"]} dəfə, 2 ayaq')
    sc['metrics'] = {'Vaxt': f'{secs:.0f} s', 'Son hədəf xətası': f'{d * 100:.0f} sm / {a:.0f}°',
                     'Yolda dayanma': f'{w["stopped"]:.1f} s', **traverse_metrics(w)}
    run.end(sc)

    # ---------- S3: person standing in the way ----------
    sc = run.scenario('person', 'Evə qayıt: yolun ortasında insan dayanıb')

    async def place_person_on_plan(ahead=3.2):
        sim.plan = None
        await wait_for(lambda: sim.plan and sim.truth and run.sim.speed() > 0.1, 30)
        with sim.lock:
            if not sim.plan:
                return None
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
    # Someone standing on the traverse: a new one is drawn round them.
    run.check(sc, 'İnsan xəttin üstünə çıxanda yeni travers çəkildi', w['plans'] >= 2,
              f'{w["plans"]} dəfə çəkildi')
    sc['metrics'] = {'Vaxt': f'{secs:.0f} s', 'İnsana ən yaxın (robotun kənarından)':
                     f'{w["min_people"] * 100:.0f} sm', 'Yolda dayanma': f'{w["stopped"]:.1f} s',
                     **traverse_metrics(w)}
    run.end(sc)

    # ---------- S4: person steps out ----------
    sc = run.scenario('sudden', 'Masa 2-yə gedərkən insan birdən qabağa çıxır')
    m2 = tables['Masa 2']
    brake = {}

    async def step_out():
        # On the way, not at the table: people there are the customers it goes to.
        if not await wait_for(lambda: sim.truth and sim.speed() > 0.2
                              and math.dist(sim.truth[:2], START[:2]) > 2.5
                              and math.dist(sim.truth[:2], (m2['x'], m2['y'])) > 3.0, 60):
            print('    never under way: nobody stepped out', flush=True)
            return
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
    # Held until "Davam et": a goal or the joystick now moves nothing.
    n_ev = len(panel.events)
    await panel.send('goto_table', name='Masa 3')
    for _ in range(10):
        await panel.send('joy', x=0.0, y=0.8)
        await asyncio.sleep(0.1)
    await asyncio.sleep(0.5)
    held = (panel.state['operator_stop'] and sim.speed(1.0) < 0.01
            and any('STOP' in e[2] for e in panel.events[n_ev:]))
    run.check(sc, 'STOP saxlanır: "Davam et" basılana qədər hədəf də, joystik də robotu tərpətmir',
              held)
    await panel.send('resume')
    await wait_for(lambda: not panel.state['operator_stop'], 3)
    sc['metrics'] = {'Sürət': f'{v0:.2f} m/s', 'Dayanma vaxtı': f'{t_rest:.2f} s',
                     'Dayanma məsafəsi': f'{dist * 100:.0f} sm'}
    sc['shots'].append(await panel.shot('s5_stop'))
    ok, text, secs, d, a, w = await trip(sc, lambda: panel.send('goto_table', name='Masa 3'),
                                         (m3['x'], m3['y'], m3['yaw']))
    run.check(sc, '"Davam et", sonra "Get" ilə davam etdi və çatdı (≤ 20 sm)', ok and d < 0.2,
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

    # ---------- S7b: a goal between two boxes the robot does not fit between ----------
    # (The real robot, HARNESS_MOUNT, is narrower and does fit.)
    if GEO['size']['width'] > 0.66:
        sc = run.scenario('gap', 'Hədəf iki qutu arasındakı dar yerə qoyulur')
        n_ev = len(panel.events)
        p0 = sim.truth
        await panel.send('goto', x=9.657, y=24.742)          # about 0.7 m wide there
        await asyncio.sleep(3.0)
        msgs = [e for e in panel.events[n_ev:] if e[1] in ('error', 'warn')]
        run.check(sc, 'Dərhal rədd edildi, aralığın eni və lazım olan en yazıldı',
                  bool(msgs) and 'dar yerdir' in msgs[0][2], msgs[0][2] if msgs else '')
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

    if SCENARIO == 'drive':
        await wrap_up()

    # ---------- S10: delivery orders ----------
    # Last: they end at home, where the scenarios above that drive home would
    # have nowhere to go.
    await orders(run, panel, sim, tables, home)

    # ---------- S11: taught ways ----------
    await tracks(run, panel, sim, tables, home)

    # ---------- S12: points put down by driving ----------
    # Last of all: it ends on a map of its own.
    await points(run, panel, sim, home)

    await wrap_up()


asyncio.run(main())
