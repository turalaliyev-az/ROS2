"""
Obstacle monitor: how far the nearest obstacle is from the robot's body, lidar and camera.

Publishes /perception/nearest_obstacle (std_msgs/String JSON, 5 Hz):
  dist, x, y, where   nearest obstacle to the body outline (m, base_footprint)
                      and where it is ('qarşıda', 'sağ-önda', ...)
  source              'lidar' or 'camera' (the camera sees what is under or
                      over the lidar's plane: low boxes, table tops)
  lidar, camera       each sensor's own nearest distance (null: nothing near / no data)
  sensors             {'lidar': bool, 'camera': bool}: its data arrived
  calib               camera vs lidar on the same surfaces: median offset
                      along / across the lidar's beams (m) and matches, over
                      the last checks; null until there is enough overlap
Listens to /scan and the depth camera's point cloud. Camera points count
between min_height and max_height (the floor and its tilt stay out, as in the
costmaps) and up to camera_range. Parameters body (the outline as a flat
[x0, y0, x1, y1, ...] list, base_footprint) and lidar_height come from the
robot profile (bringup.launch.py).
"""
import collections
import json
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rover_perception.obstacle_geometry import (bearing_text, camera_lidar_offset, nearest)
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

CAMERA_TOPIC = '/camera/camera/depth/color/points'


def quat_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class ObstacleMonitor(Node):

    def __init__(self):
        super().__init__('obstacle_monitor')
        self.declare_parameter('min_height', 0.06)
        self.declare_parameter('max_height', 1.5)
        self.declare_parameter('camera_range', 3.0)
        self.declare_parameter('lidar_range', 6.0)
        self.min_h = float(self.get_parameter('min_height').value)
        self.max_h = float(self.get_parameter('max_height').value)
        self.cam_range = float(self.get_parameter('camera_range').value)
        self.lidar_range = float(self.get_parameter('lidar_range').value)
        self.declare_parameter('body', [0.3, 0.3, 0.3, -0.3, -0.3, -0.3, -0.3, 0.3])
        self.declare_parameter('lidar_height', 0.25)
        # Points this close outside the body are the robot's own parts.
        self.declare_parameter('self_margin', 0.03)
        self.self_margin = float(self.get_parameter('self_margin').value)
        flat = list(self.get_parameter('body').value)
        self.body = list(zip(flat[0::2], flat[1::2]))
        self.lidar_height = float(self.get_parameter('lidar_height').value)
        self.lock = threading.Lock()
        self.scan = None
        self.cloud = None
        self.calib = collections.deque(maxlen=20)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, CAMERA_TOPIC, self._on_cloud,
                                 qos_profile_sensor_data)
        self.pub = self.create_publisher(String, 'perception/nearest_obstacle', 10)
        self.create_timer(0.2, self._tick)

    def _on_scan(self, msg):
        with self.lock:
            self.scan = (time.monotonic(), msg)

    def _on_cloud(self, msg):
        with self.lock:
            self.cloud = (time.monotonic(), msg)

    def _to_base(self, frame):
        try:
            t = self.tf_buffer.lookup_transform('base_footprint', frame, rclpy.time.Time())
        except TransformException:
            return None
        tr = t.transform.translation
        return quat_matrix(t.transform.rotation), np.array([tr.x, tr.y, tr.z])

    def _lidar_points(self, msg):
        tf = self._to_base(msg.header.frame_id)
        if tf is None:
            return None, None
        r = np.asarray(msg.ranges, dtype=float)
        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        ok = np.isfinite(r) & (r > max(msg.range_min, 0.05)) & (r < self.lidar_range)
        local = np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok]), np.zeros(ok.sum())], 1)
        rot, origin = tf
        pts = local @ rot.T + origin
        return pts[:, :2], origin[:2]

    def _camera_points(self, msg):
        tf = self._to_base(msg.header.frame_id)
        if tf is None:
            return None
        xyz = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        if len(xyz) == 0:
            return np.zeros((0, 3))
        xyz = xyz[np.linalg.norm(xyz, axis=1) < self.cam_range]
        rot, origin = tf
        return xyz.astype(float) @ rot.T + origin

    def _tick(self):
        now = time.monotonic()
        with self.lock:
            scan, cloud = self.scan, self.cloud
        lidar_xy = origin = cam = None
        if scan is not None and now - scan[0] < 1.0:
            lidar_xy, origin = self._lidar_points(scan[1])
        if cloud is not None and now - cloud[0] < 1.0:
            cam = self._camera_points(cloud[1])
        out = {'t': round(time.time(), 2), 'lidar': None, 'camera': None,
               # whether each sensor's data arrived (None above: nothing near)
               'sensors': {'lidar': lidar_xy is not None, 'camera': cam is not None}}
        found = []
        if lidar_xy is not None:
            n = nearest(lidar_xy, self.body, self.self_margin)
            if n is not None:
                out['lidar'] = round(n[0], 3)
                found.append((n, 'lidar'))
        if cam is not None:
            obstacles = cam[(cam[:, 2] >= self.min_h) & (cam[:, 2] <= self.max_h), :2]
            n = nearest(obstacles, self.body, self.self_margin)
            if n is not None:
                out['camera'] = round(n[0], 3)
                found.append((n, 'camera'))
            if lidar_xy is not None:
                offset = camera_lidar_offset(lidar_xy, origin, cam, self.lidar_height)
                if offset is not None:
                    self.calib.append(offset)
        if found:
            (d, x, y), source = min(found, key=lambda f: f[0][0])
            out.update({'dist': round(d, 3), 'x': round(x, 3), 'y': round(y, 3),
                        'where': bearing_text(x, y), 'source': source})
        if len(self.calib) >= 5:
            out['calib'] = {
                'along': round(float(np.median([c['along'] for c in self.calib])), 3),
                'across': round(float(np.median([c['across'] for c in self.calib])), 3),
                'n': int(sum(c['n'] for c in self.calib))}
        else:
            out['calib'] = None
        self.pub.publish(String(data=json.dumps(out)))


def main():
    rclpy.init()
    node = ObstacleMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
