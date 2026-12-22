"""
Glue between nav2_loopback_sim and the robot's interfaces.

- /wheel_odom at 20 Hz (motor_bridge's heartbeat; the sim publishes /odom only
  while cmd_vel arrives).
- /scan from the sim's /sim_scan_raw with angle_max matching the number of
  rays (the sim's is off by one ray, which slam_toolbox rejects).
- With SIM_ODOM_DRIFT (e.g. "lin=0.015,turn=0.02,bias=0.1,noise=0.05,seed=1"):
  odometry that drifts as the robot's does, published as odom->base_footprint
  on /tf and as /wheel_odom, from the simulator's exact one on /sim/tf
  (sim.launch.py). lin, turn: fractions the distance and the turns come out
  too long (wheel size, track, gyro scale); bias: deg/s the gyro turns by
  itself, also standing; noise: deg/sqrt(s) random walk on top.
"""
import math
import os
import random

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster


def parse_drift(text):
    cfg = {'lin': 0.0, 'turn': 0.0, 'bias': 0.0, 'noise': 0.0, 'seed': 1.0}
    for part in text.split(','):
        if '=' in part:
            key, value = part.split('=', 1)
            cfg[key.strip()] = float(value)
    return cfg


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Drift:
    """The robot's odometry from the exact one: each step stretched, turned, biased."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.rng = random.Random(int(cfg['seed']))
        self.prev = None      # (t, x, y, yaw) exact
        self.est = None       # (x, y, yaw) what the robot's odometry says
        self.speed = (0.0, 0.0)

    def step(self, t, x, y, yaw):
        if self.prev is None:
            self.prev, self.est = (t, x, y, yaw), (x, y, yaw)
            return self.est
        pt, px, py, pyaw = self.prev
        dt = max(t - pt, 0.0)
        c, s = math.cos(pyaw), math.sin(pyaw)
        fwd = (c * (x - px) + s * (y - py)) * (1 + self.cfg['lin'])
        side = (-s * (x - px) + c * (y - py)) * (1 + self.cfg['lin'])
        dth = math.remainder(yaw - pyaw, 2 * math.pi) * (1 + self.cfg['turn'])
        dth += math.radians(self.cfg['bias']) * dt
        dth += math.radians(self.cfg['noise']) * math.sqrt(dt) * self.rng.gauss(0.0, 1.0)
        ex, ey, eyaw = self.est
        ec, es = math.cos(eyaw), math.sin(eyaw)
        self.est = (ex + ec * fwd - es * side, ey + es * fwd + ec * side, eyaw + dth)
        if dt > 0:
            self.speed = (fwd / dt, dth / dt)
        self.prev = (t, x, y, yaw)
        return self.est


def main():
    rclpy.init()
    node = rclpy.create_node('sim_glue')
    odom_pub = node.create_publisher(Odometry, 'wheel_odom', 10)
    scan_pub = node.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
    latest = {'odom': Odometry()}
    latest['odom'].header.frame_id = 'odom'
    drift_text = os.environ.get('SIM_ODOM_DRIFT', '')
    drift = Drift(parse_drift(drift_text)) if drift_text else None

    def on_odom(msg):
        if drift is None:
            latest['odom'] = msg

    def tick():
        msg = latest['odom']
        msg.header.stamp = node.get_clock().now().to_msg()
        odom_pub.publish(msg)

    def on_scan(msg):
        msg.angle_max = msg.angle_min + (len(msg.ranges) - 1) * msg.angle_increment
        scan_pub.publish(msg)

    node.create_subscription(Odometry, 'odom', on_odom, 10)
    node.create_subscription(LaserScan, 'sim_scan_raw', on_scan, qos_profile_sensor_data)
    node.create_timer(0.05, tick)

    if drift is not None:
        node.get_logger().info(f'odometry drifts: {drift.cfg}')
        broadcaster = TransformBroadcaster(node)

        def on_exact(msg):
            for tf in msg.transforms:
                if tf.child_frame_id != 'base_footprint':
                    continue
                t = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
                x, y, yaw = drift.step(t, tf.transform.translation.x, tf.transform.translation.y,
                                       yaw_of(tf.transform.rotation))
                out = TransformStamped()
                out.header = tf.header
                out.child_frame_id = tf.child_frame_id
                out.transform.translation.x, out.transform.translation.y = x, y
                out.transform.rotation.z, out.transform.rotation.w = (math.sin(yaw / 2),
                                                                      math.cos(yaw / 2))
                broadcaster.sendTransform(out)
                odom = Odometry()
                odom.header.frame_id, odom.child_frame_id = 'odom', 'base_footprint'
                odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
                odom.pose.pose.orientation = out.transform.rotation
                odom.twist.twist.linear.x, odom.twist.twist.angular.z = drift.speed
                latest['odom'] = odom

        node.create_subscription(TFMessage, '/sim/tf', on_exact, 100)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
