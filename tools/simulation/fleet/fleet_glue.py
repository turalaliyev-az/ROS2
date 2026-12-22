"""
One robot's link to the shared simulated world.

- Publishes this robot's true pose (start pose * odometry) to a file the other
  robots read, and reads theirs.
- Republishes the simulator's lidar scan with the other robots' bodies in it:
  each ray stops at the nearest robot it hits, as a real lidar's would.
- /wheel_odom at 20 Hz (motor_bridge's heartbeat).
usage: fleet_glue.py ROBOT_ID START_X START_Y START_YAW FLEET_DIR
"""
import glob
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from rover_bringup import profile as robot_profile
from sensor_msgs.msg import LaserScan

ROBOT, SX, SY, SYAW, FLEET = sys.argv[1], *map(float, sys.argv[2:5]), sys.argv[5]
POSES = os.path.join(FLEET, 'poses')
os.makedirs(POSES, exist_ok=True)
PROFILE = robot_profile.load()
GEO = robot_profile.derive(PROFILE)
PAD = PROFILE['safety']['padding']
BODY = np.array([(x - math.copysign(PAD, x), y - math.copysign(PAD, y)) for x, y in GEO['footprint']])
LIDAR = (robot_profile.robot_frame(PROFILE)['lidar']['x'],   # x = the robot's front
         robot_profile.robot_frame(PROFILE)['lidar']['y'])


def compose(a, b):
    x, y, t = a
    return (x + math.cos(t) * b[0] - math.sin(t) * b[1], y + math.sin(t) * b[0] + math.cos(t) * b[1],
            t + b[2])


def main():
    rclpy.init()
    node = rclpy.create_node('fleet_glue')
    odom_pub = node.create_publisher(Odometry, 'wheel_odom', 10)
    scan_pub = node.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
    st = {'odom': Odometry(), 'truth': (SX, SY, SYAW), 'others': [], 'read': 0.0}
    st['odom'].header.frame_id = 'odom'

    def on_odom(msg):
        st['odom'] = msg
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        st['truth'] = compose((SX, SY, SYAW), (p.x, p.y, yaw))

    def tick():
        msg = st['odom']
        msg.header.stamp = node.get_clock().now().to_msg()
        odom_pub.publish(msg)
        x, y, a = st['truth']
        tmp = os.path.join(POSES, f'.{ROBOT}.tmp')
        with open(tmp, 'w') as f:
            json.dump({'x': x, 'y': y, 'yaw': math.atan2(math.sin(a), math.cos(a)), 't': time.time()}, f)
        os.replace(tmp, os.path.join(POSES, f'{ROBOT}.json'))

    def others():
        if time.monotonic() - st['read'] < 0.05:
            return st['others']
        st['read'] = time.monotonic()
        found = []
        for path in glob.glob(os.path.join(POSES, '*.json')):
            if os.path.basename(path)[:-5] == ROBOT:
                continue
            try:
                p = json.load(open(path))
            except (OSError, ValueError):
                continue
            # A robot whose pose stopped updating (it broke down) is still
            # standing there: the others keep seeing it.
            c, s = math.cos(p['yaw']), math.sin(p['yaw'])
            found.append(BODY @ np.array([[c, s], [-s, c]]) + (p['x'], p['y']))
        st['others'] = found
        return found

    def on_scan(msg):
        n = len(msg.ranges)
        msg.angle_max = msg.angle_min + (n - 1) * msg.angle_increment
        bodies = others()
        if bodies:
            lx, ly, la = compose(st['truth'], (LIDAR[0], LIDAR[1], 0.0))
            ang = la + msg.angle_min + msg.angle_increment * np.arange(n)
            d = np.stack([np.cos(ang), np.sin(ang)], axis=1)            # ray directions (map)
            ranges = np.asarray(msg.ranges, dtype=float)
            ranges[~np.isfinite(ranges)] = np.inf
            for poly in bodies:
                p = poly - (lx, ly)
                for i in range(len(p)):
                    a, b = p[i], p[i - 1]
                    e = b - a
                    den = d[:, 0] * e[1] - d[:, 1] * e[0]
                    ok = np.abs(den) > 1e-9
                    t = np.where(ok, (a[0] * e[1] - a[1] * e[0]) / np.where(ok, den, 1), np.inf)
                    u = np.where(ok, (a[0] * d[:, 1] - a[1] * d[:, 0]) / np.where(ok, den, 1), -1)
                    hit = ok & (t > 0.05) & (u >= 0) & (u <= 1) & (t < msg.range_max)
                    ranges = np.where(hit, np.minimum(ranges, t), ranges)
            msg.ranges = ranges.astype(np.float32).tolist()
        scan_pub.publish(msg)

    node.create_subscription(Odometry, 'odom', on_odom, 10)
    node.create_subscription(LaserScan, 'sim_scan_raw', on_scan, qos_profile_sensor_data)
    node.create_timer(0.05, tick)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
