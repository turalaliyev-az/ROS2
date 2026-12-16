"""
Nav2's collision monitor with the parameters generated for this robot.

Starts the real collision_monitor node in a private ROS domain, feeds it a
clear lidar scan and a people cloud like rover_perception's detector sends,
and checks what it lets through from cmd_vel_smoothed to cmd_vel.
"""
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import threading
import time

import pytest
import yaml

# Never talk to a running robot: a private ROS domain, on this machine only.
os.environ['ROS_DOMAIN_ID'] = '88'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'

rclpy = pytest.importorskip('rclpy')
from geometry_msgs.msg import Point32, PolygonStamped, TransformStamped, Twist  # noqa: E402, I100
from lifecycle_msgs.msg import Transition  # noqa: E402
from lifecycle_msgs.srv import ChangeState  # noqa: E402
from nav2_msgs.msg import CollisionMonitorState  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rover_bringup import profile  # noqa: E402
from rover_perception.detector import make_cloud  # noqa: E402
from rover_perception.geometry import person_rings  # noqa: E402
from sensor_msgs.msg import LaserScan, PointCloud2  # noqa: E402
from tf2_ros import StaticTransformBroadcaster  # noqa: E402

PACKAGE = Path(__file__).resolve().parents[1]
COMMAND = (0.2, 0.3)  # what "Nav2" asks for: m/s forward, rad/s left

pytestmark = pytest.mark.skipif(shutil.which('ros2') is None, reason='ROS 2 not sourced')


class Harness:
    """Stands in for the lidar, the detector, the costmap footprint and Nav2's controller."""

    def __init__(self, node, footprint):
        self.node = node
        self.lock = threading.Lock()
        self.people = []            # [(x, y)] in odom
        self.people_on = True       # False: the detector has gone silent
        self.boxes = []             # [(x, y, height[, half width])] the depth camera sees,
        #                             base_footprint
        self.camera_pub = node.create_publisher(PointCloud2, profile.CAMERA_TOPIC, 10)
        self.command = COMMAND
        self.out = []               # (time, v, w) seen on cmd_vel
        self.states = []
        self.scan_pub = node.create_publisher(LaserScan, 'scan', 10)
        self.cloud_pub = node.create_publisher(PointCloud2, 'perception/people_cloud', 10)
        self.cmd_pub = node.create_publisher(Twist, 'cmd_vel_smoothed', 10)
        self.fp_pub = node.create_publisher(PolygonStamped, 'local_costmap/published_footprint',
                                            10)
        node.create_subscription(Twist, 'cmd_vel', self._on_cmd, 10)
        node.create_subscription(CollisionMonitorState, 'collision_monitor_state',
                                 self.states.append, 10)
        self.footprint = footprint
        self.tf = StaticTransformBroadcaster(node)
        t = TransformStamped()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint'
        t.transform.rotation.w = 1.0
        self.tf.sendTransform(t)
        node.create_timer(0.05, self._tick)

    def _on_cmd(self, msg):
        with self.lock:
            self.out.append((time.monotonic(), msg.linear.x, msg.angular.z))

    def _tick(self):
        stamp = self.node.get_clock().now().to_msg()
        scan = LaserScan()
        scan.header.frame_id = 'base_footprint'
        scan.header.stamp = stamp
        scan.angle_min, scan.angle_max = -math.pi, math.pi
        scan.angle_increment = math.radians(1.0)
        scan.range_min, scan.range_max = 0.05, 12.0
        scan.ranges = [math.inf] * 360  # nothing around
        self.scan_pub.publish(scan)
        fp = PolygonStamped()
        fp.header.frame_id = 'base_footprint'
        fp.header.stamp = stamp
        fp.polygon.points = [Point32(x=float(x), y=float(y)) for x, y in self.footprint]
        self.fp_pub.publish(fp)
        with self.lock:
            people, on, (v, w) = list(self.people), self.people_on, self.command
        if on:
            self.cloud_pub.publish(make_cloud(person_rings(people, 0.3), 'odom', stamp))
        self.camera_pub.publish(make_cloud(self._camera_points(), 'base_footprint', stamp))
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = v, w
        self.cmd_pub.publish(cmd)

    def _camera_points(self):
        # The floor ahead (with 2 cm of noise and tilt) and every box as a
        # column of points up to its height, 10 x 10 cm unless given.
        pts = [(x * 0.1, y * 0.1, 0.02 * ((x + y) % 3 - 1)) for x in range(4, 20)
               for y in range(-5, 6)]
        with self.lock:
            boxes = list(self.boxes)
        for bx, by, h, *size in boxes:
            half = size[0] if size else 0.05
            for dx in (-half, 0.0, half):
                for dy in (-half, 0.0, half):
                    for k in range(1, 5):
                        pts.append((bx + dx, by + dy, h * k / 4))
        return pts

    def measure(self, people=(), command=COMMAND, people_on=True, settle=0.8, window=0.6,
                boxes=()):
        """Get the mean (v, w) let through once the situation has settled."""
        with self.lock:
            self.people, self.command, self.people_on = list(people), command, people_on
            self.boxes = list(boxes)
        time.sleep(settle)
        start = time.monotonic()
        time.sleep(window)
        with self.lock:
            seen = [(v, w) for t, v, w in self.out if t >= start]
        assert seen, 'collision monitor published nothing on cmd_vel'
        return (sum(v for v, _ in seen) / len(seen), sum(w for _, w in seen) / len(seen))


@pytest.fixture(scope='module')
def monitor(tmp_path_factory):
    params = profile.nav2_params(profile.DEFAULT, PACKAGE / 'config' / 'nav2_params.yaml',
                                 tmp_path_factory.mktemp('nav2') / 'nav2_params.yaml')
    proc = subprocess.Popen(
        ['ros2', 'run', 'nav2_collision_monitor', 'collision_monitor',
         '--ros-args', '--params-file', params],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True)
    # As nav2.launch.py runs it: FrontStop only while driving forward, shaped
    # to the arc driven (the monitor has no such zone without it).
    gate_params = profile.front_stop_gate_params(profile.DEFAULT)
    gate = subprocess.Popen(['ros2', 'run', 'rover_depth', 'front_stop_gate', '--ros-args',
                             '-p', f'footprint:="{gate_params["footprint"]}"',
                             '-p', f'length:={gate_params["length"]}'],
                            stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT,
                            start_new_session=True)
    rclpy.init()
    node = rclpy.create_node('collision_monitor_test')
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    try:
        harness = Harness(node, profile.derive(profile.DEFAULT)['footprint'])
        client = node.create_client(ChangeState, 'collision_monitor/change_state')
        assert client.wait_for_service(timeout_sec=20.0), 'collision_monitor did not start'
        for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            future = client.call_async(ChangeState.Request(transition=Transition(id=transition)))
            deadline = time.monotonic() + 10.0
            while not future.done() and time.monotonic() < deadline:
                time.sleep(0.05)
            assert future.done() and future.result().success, \
                f'collision_monitor refused transition {transition} (bad parameters?)'
        yield harness
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
        for p in (gate, proc):
            os.killpg(p.pid, signal.SIGINT)
            try:
                p.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)


def test_nobody_around_full_command(monitor):
    v, w = monitor.measure()
    assert v == pytest.approx(COMMAND[0], abs=0.01)
    assert w == pytest.approx(COMMAND[1], abs=0.01)


def test_person_beside_caps_the_speed_at_walking_pace(monitor):
    # 1 m to the left: inside the 1.2 m circle. A cap, not a ratio: a slow
    # command passes untouched, a faster one is held to PEOPLE_NEAR_SPEED.
    v, w = monitor.measure(people=[(0.0, 1.0)])
    assert v == pytest.approx(COMMAND[0], abs=0.01)
    assert w == pytest.approx(COMMAND[1], abs=0.01)
    v, _ = monitor.measure(people=[(0.0, 1.0)], command=MEDIUM)
    assert v == pytest.approx(profile.PEOPLE_NEAR_SPEED, abs=0.01)
    assert any(s.polygon_name == 'PeopleSlowdown' for s in monitor.states)


def test_heading_into_someone_brakes(monitor):
    # Their nearest edge 5 cm beyond the robot's front, straight ahead.
    front = profile.derive(profile.DEFAULT)['footprint'][0][0]
    v, _ = monitor.measure(people=[(front + 0.35, 0.0)])
    assert abs(v) < 0.03
    assert any(s.polygon_name == 'PeopleApproach' for s in monitor.states)


def test_turning_in_place_beside_someone_is_not_held_back(monitor):
    # 0.4 m beyond the front: the robot's corners can't reach them in a turn,
    # so turning away (as the planner does to go round) goes ahead.
    front = profile.derive(profile.DEFAULT)['footprint'][0][0]
    v, w = monitor.measure(people=[(front + 0.7, 0.0)], command=(0.0, 0.3))
    assert abs(v) < 0.005
    assert w == pytest.approx(0.3, abs=0.02)


def test_passing_someone_beside_the_path_is_not_held_back(monitor):
    # Half a metre ahead and 0.8 m to the left: driving straight on misses
    # them, so only the walking-pace cap could apply (0.3 m/s is under it).
    front = profile.derive(profile.DEFAULT)['footprint'][0][0]
    v, _ = monitor.measure(people=[(front + 0.5, 0.8)], command=(0.3, 0.0))
    assert v == pytest.approx(0.3, abs=0.01)


def test_floor_seen_by_the_camera_is_no_obstacle(monitor):
    v, _ = monitor.measure(command=MEDIUM)
    assert v == pytest.approx(MEDIUM[0], abs=0.02)


def test_low_box_only_the_camera_sees_stops_the_robot(monitor):
    # 10 cm high, under the lidar's plane, 10 cm beyond the front: the
    # 2026-11-25 wheel stalls. The lidar sees nothing; the camera does. Within
    # FRONT_STOP of the nose: a full stop (2026-12-09: "approach" alone let the
    # robot creep into a box once the camera had lost it).
    front = profile.derive(profile.DEFAULT)['footprint'][0][0]
    v, _ = monitor.measure(boxes=[(front + 0.15, 0.0, 0.10)])
    assert abs(v) < 0.005
    assert any(s.polygon_name == 'FrontStop' for s in monitor.states)
    # Beyond the stop zone it may go on at that speed...
    v, _ = monitor.measure(boxes=[(front + profile.FRONT_STOP + 0.15, 0.0, 0.10)])
    assert v == pytest.approx(COMMAND[0], abs=0.02)
    # ...faster, "approach": no faster than keeps 1.5 s to the box.
    gap = profile.FRONT_STOP + 0.15   # box centre 0.20 further, its points from here
    v, _ = monitor.measure(boxes=[(front + gap + 0.05, 0.0, 0.10)], command=MEDIUM)
    time_before = yaml.safe_load((PACKAGE / 'config' / 'nav2_params.yaml').read_text())[
        'collision_monitor']['ros__parameters']['FootprintApproach']['time_before_collision']
    assert v == pytest.approx(gap / time_before, abs=0.04) and v < MEDIUM[0] / 1.5
    # Beside the path it is no reason to stop.
    v, _ = monitor.measure(boxes=[(front + 0.15, 1.0, 0.10)], command=(0.2, 0.0))
    assert v == pytest.approx(0.2, abs=0.01)


def test_what_stopped_it_lets_it_back_and_turn_away(monitor):
    # A stop zone stops every motion: with the box within 30 cm the robot must
    # still back away or turn on the spot (Nav2's back-up, the stall back-off).
    front = profile.derive(profile.DEFAULT)['footprint'][0][0]
    box = [(front + 0.15, 0.0, 0.10)]
    v, _ = monitor.measure(boxes=box, command=(0.2, 0.0))
    assert abs(v) < 0.005                                   # forward: stopped
    v, _ = monitor.measure(boxes=box, command=(-0.15, 0.0))
    assert v == pytest.approx(-0.15, abs=0.02)              # backing away: let through
    _, w = monitor.measure(boxes=box, command=(0.0, 0.4))
    assert w == pytest.approx(0.4, abs=0.05)                # turning away on the spot
    v, _ = monitor.measure(boxes=box, command=(0.2, 0.0))
    assert abs(v) < 0.005                                   # and forward again: stopped


def test_a_curve_is_not_stopped_by_what_its_outer_corner_cannot_reach(monitor):
    # A small box (4 x 4 cm, say a door post's foot) in the stop zone's far
    # right corner. Curving left about a point 0.2 m away the robot's body
    # never comes within reach of it (the gate cuts it out of the zone), so
    # only going straight or curving towards it stops the robot.
    d = profile.derive(profile.DEFAULT)
    nose = max(x for x, _ in d['footprint'])
    side = max(abs(y) for _, y in d['footprint'])
    post = [(nose + profile.FRONT_STOP - 0.04, -(side - 0.04), 0.10, 0.02)]
    v, w = monitor.measure(boxes=post, command=(0.1, 0.5))
    assert v == pytest.approx(0.1, abs=0.01) and w == pytest.approx(0.5, abs=0.02)
    # (A stop between let-throughs: the monitor goes quiet 2 s into a stop.)
    v, _ = monitor.measure(boxes=post, command=(0.1, 0.0))
    assert abs(v) < 0.005                                   # straight on: stopped
    v, _ = monitor.measure(boxes=post, command=(0.1, 0.5))
    assert v == pytest.approx(0.1, abs=0.01)                # away again: let through
    v, _ = monitor.measure(boxes=post, command=(0.1, -0.5))
    assert abs(v) < 0.005                                   # curving into it: stopped


def test_person_far_away_ignored(monitor):
    v, w = monitor.measure(people=[(3.0, 0.0)])
    assert v == pytest.approx(COMMAND[0], abs=0.01)


def test_silent_detector_stops_the_robot(monitor):
    # people source_timeout is 2 s: after that the monitor must not let commands through.
    v, w = monitor.measure(people_on=False, settle=2.6)
    assert abs(v) < 0.005 and abs(w) < 0.005
    # ...and recovers once the detector is back.
    v, _ = monitor.measure()
    assert v == pytest.approx(COMMAND[0], abs=0.01)


# ---------------- at 5 km/h ----------------

FAST = (1.3, 0.0)
MEDIUM = (0.6, 0.0)


def test_fast_with_nobody_around_full_command(monitor):
    v, _ = monitor.measure(command=FAST)
    assert v == pytest.approx(FAST[0], abs=0.02)


def test_someone_one_metre_ahead_brakes_a_fast_robot_only(monitor):
    # Their nearest edge 1 m beyond the front. At 0.2 m/s that is 5 s away:
    # nothing to do. Faster, the robot slows to keep 2 s between them, the
    # same speed (1 m / 2 s) whatever it was asked for.
    front = profile.derive(profile.DEFAULT)['footprint'][0][0]
    person = [(front + 1.0 + 0.3, 0.0)]
    slow, _ = monitor.measure(people=person, command=(0.2, 0.0))
    assert slow == pytest.approx(0.2, abs=0.01)
    keep = 1.0 / profile.PEOPLE_TIME_BEFORE_COLLISION
    medium, _ = monitor.measure(people=person, command=MEDIUM)
    assert medium == pytest.approx(keep, abs=0.06)
    fast, _ = monitor.measure(people=person, command=FAST)
    assert fast == pytest.approx(keep, abs=0.06)
