"""
Map updater: keeps the saved map up to date with new obstacles (see map_changes.py).

Publishes
  /map_updates              nav_msgs/OccupancyGrid (latched), the saved map's
                            geometry: 100 = learned obstacle or bump, -1 = no
                            information. A static layer in both costmaps.
  /perception/map_changes   std_msgs/String JSON, 1 Hz: learned obstacles,
                            bumps and the moving objects followed now.
Listens to
  /map, /scan, /amcl_pose, /odom (turn rate), /perception/objects (people)
  /perception/bump          geometry_msgs/PointStamped (map): a wheel stalled here
  /perception/map_changes_cmd  std_msgs/String: 'clear', 'clear_learned', 'clear_bumps'
Scans count only while localization is good (AMCL spread under max_std) and
the robot turns slowly (a turning lidar's scan is smeared).
"""
import array
import json
import math
import os
import threading
import time

from geometry_msgs.msg import PointStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rover_perception.map_changes import ChangeMap
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def store_path(map_yaml):
    """Where a map's changes are kept: next to it, <name>.changes.json."""
    if not map_yaml:
        return None
    base, _ = os.path.splitext(map_yaml)
    return base + '.changes.json'


class MapUpdater(Node):

    def __init__(self):
        super().__init__('map_updater')
        self.declare_parameter('map_yaml', '')
        # m: AMCL spread above which scans don't count
        self.declare_parameter('max_std', 0.20)
        self.declare_parameter('max_turn_rate', 0.35)  # rad/s
        self.store = store_path(self.get_parameter('map_yaml').value)
        self.max_std = float(self.get_parameter('max_std').value)
        self.max_turn = float(self.get_parameter('max_turn_rate').value)
        self.lock = threading.Lock()
        self.changes = None
        self.published_version = -1
        self.saved_version = -1
        self.loc_ok = False
        self.turn_rate = 0.0
        self.speed = 0.0
        self.odom_time = 0.0       # monotonic, last /odom
        self.people = []           # (monotonic time, x, y) in map
        self.grid_header = None
        # Scans taken, and left out by reason (shown on the panel for diagnosis).
        self.counts = {'used': 0, 'localization': 0, 'turning': 0, 'tf': 0}
        self.std = None            # (m, rad) AMCL spread

        self.grid_pub = self.create_publisher(OccupancyGrid, 'map_updates', LATCHED)
        self.summary_pub = self.create_publisher(String, 'perception/map_changes', 10)
        self.create_subscription(OccupancyGrid, 'map', self._on_map, LATCHED)
        self.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self._on_amcl, LATCHED)
        self.create_subscription(Odometry, 'odom', self._on_odom, 10)
        self.create_subscription(String, 'perception/objects', self._on_objects, 10)
        self.create_subscription(PointStamped, 'perception/bump', self._on_bump, 10)
        self.create_subscription(String, 'perception/map_changes_cmd', self._on_cmd, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(1.0, self._tick)
        self.last_save = 0.0

    # ---------------- inputs ----------------

    def _on_map(self, msg):
        info = msg.info
        occ = np.asarray(msg.data, dtype=np.int8).reshape(info.height, info.width)
        changes = ChangeMap(occ, info.resolution,
                            (info.origin.position.x, info.origin.position.y))
        loaded = False
        if self.store and os.path.exists(self.store):
            try:
                with open(self.store) as f:
                    loaded = changes.load_dict(json.load(f))
            except (OSError, ValueError) as exc:
                self.get_logger().warn(f'{self.store} unreadable: {exc}')
        with self.lock:
            self.changes = changes
            self.grid_header = (msg.header.frame_id or 'map', info)
            self.published_version = -1
            self.saved_version = changes.version
        n = int(changes.learned.sum())
        self.get_logger().info(
            f'map {info.width}x{info.height}: ' +
            (f'{n} learned cells and {len(changes.bumps)} bumps from {self.store}' if loaded
             else 'no saved changes'))

    def _on_amcl(self, msg):
        cov = msg.pose.covariance
        self.std = (round(math.sqrt(max(cov[0], cov[7], 0.0)), 3),
                    round(math.sqrt(max(cov[35], 0.0)), 3))
        # (covariance is a numpy array: a plain bool, or json can't send it)
        self.loc_ok = bool(math.sqrt(max(cov[0], cov[7], 0.0)) < self.max_std
                           and cov[35] < 0.1 ** 2)

    def _on_odom(self, msg):
        self.turn_rate = abs(msg.twist.twist.angular.z)
        self.speed = abs(msg.twist.twist.linear.x)
        self.odom_time = time.monotonic()

    def _still(self):
        """Tell whether the robot stands (or no odometry arrives: nothing drives it)."""
        return time.monotonic() - self.odom_time > 0.5 or \
            (self.speed < 0.03 and self.turn_rate < 0.05)

    def _on_objects(self, msg):
        try:
            objects = json.loads(msg.data).get('objects', [])
        except (ValueError, AttributeError):
            return
        now = time.monotonic()
        seen = [(now, o['map'][0], o['map'][1]) for o in objects
                if o.get('class') == 'person' and isinstance(o.get('map'), list)]
        with self.lock:
            self.people = [p for p in self.people if now - p[0] < 2.0] + seen

    def _on_bump(self, msg):
        with self.lock:
            if self.changes is None:
                return
            self.changes.add_bump(msg.point.x, msg.point.y)
        self.get_logger().warn(f'wheel stalled at ({msg.point.x:.2f}, {msg.point.y:.2f}): '
                               'marked as an obstacle')
        self._publish()

    def _on_cmd(self, msg):
        what = {'clear': 'all', 'clear_learned': 'learned', 'clear_bumps': 'bumps'}.get(msg.data)
        if what is None:
            return
        with self.lock:
            if self.changes is None:
                return
            self.changes.clear(what)
        self.get_logger().info(f'map changes cleared: {what}')
        self._publish()

    def _on_scan(self, msg):
        with self.lock:
            changes = self.changes
        if changes is None:
            return
        if not self.loc_ok:
            self.counts['localization'] += 1
            return
        if self.turn_rate > self.max_turn:
            self.counts['turning'] += 1
            return
        stamp = rclpy.time.Time.from_msg(msg.header.stamp)
        try:
            tf = self.tf_buffer.lookup_transform(
                'map', msg.header.frame_id, stamp, timeout=rclpy.duration.Duration(seconds=0.05))
        except TransformException:
            # Not at the scan's own time (odometry published only while moving,
            # or a little behind): the latest will do if it is that close, or
            # if the robot stands still.
            try:
                tf = self.tf_buffer.lookup_transform('map', msg.header.frame_id,
                                                     rclpy.time.Time())
            except TransformException:
                self.counts['tf'] += 1
                return
            gap = abs((stamp - rclpy.time.Time.from_msg(tf.header.stamp)).nanoseconds) * 1e-9
            if gap > 0.15 and not self._still():
                self.counts['tf'] += 1
                return
        self.counts['used'] += 1
        t = tf.transform
        yaw = yaw_of(t.rotation)
        n = len(msg.ranges)
        angles = msg.angle_min + np.arange(n) * msg.angle_increment + yaw
        ranges = np.asarray(msg.ranges, dtype=float)
        now = time.monotonic()
        with self.lock:
            people = [(x, y) for ts, x, y in self.people if now - ts < 1.0]
            changes.update(now, (t.translation.x, t.translation.y), angles, ranges, people)

    # ---------------- outputs ----------------

    def _tick(self):
        with self.lock:
            if self.changes is None:
                return
            self.changes.expire_bumps()
            summary = self.changes.summary()
        summary['localized'] = self.loc_ok
        summary['scans'] = dict(self.counts)
        summary['amcl_std'] = self.std
        self.summary_pub.publish(String(data=json.dumps(summary)))
        self._publish()
        self._save()

    def _publish(self):
        with self.lock:
            if self.changes is None or self.changes.version == self.published_version:
                return
            grid = self.changes.grid()
            self.published_version = self.changes.version
            frame, info = self.grid_header
        msg = OccupancyGrid()
        msg.header.frame_id = frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info = info
        msg.data = array.array('b', grid.ravel().tobytes())
        self.grid_pub.publish(msg)

    def _save(self, force=False):
        now = time.monotonic()
        with self.lock:
            if self.changes is None or not self.store or \
                    self.changes.version == self.saved_version:
                return
            if not force and now - self.last_save < 10.0:
                return
            data = self.changes.to_dict()
            self.saved_version = self.changes.version
        self.last_save = now
        tmp = f'{self.store}.{os.getpid()}.tmp'
        try:
            with open(tmp, 'w') as f:
                json.dump(data, f)
            os.replace(tmp, self.store)
        except OSError as exc:
            self.get_logger().warn(f'cannot save map changes to {self.store}: {exc}')


def main():
    rclpy.init()
    node = MapUpdater()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node._save(force=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
