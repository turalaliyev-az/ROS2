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
- With SIM_MOUNT=<robot.yaml>: the robot as it is really put together, which
  the robot's own profile (ROVER_HOME/robot.yaml) may have wrong, e.g. with
  its platform turned round. The robot is then driven through the real
  motor_bridge: here is the ESP32 at the other end of its serial line (a pty,
  ROVER_HOME/sim_esp32), which turns its wheel speeds into the motion that
  mounting gives, and that motion into encoder counts and gyro. The real EKF
  makes the odometry (sim.launch.py).
"""
import math
import os
import random
import struct
import time
import tty

from geometry_msgs.msg import TransformStamped, Twist
from motor_bridge import protocol
from rover_bringup import profile as robot_profile
import rclpy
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


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


class Esp32:
    """The motor board and the drive under it, mounted as SIM_MOUNT says."""

    CMD = bytes([0xCC, 0x34])   # motor_bridge's RX_SYNC

    def __init__(self, node, mount, port):
        told = robot_profile.derive(robot_profile.load())
        true = robot_profile.derive(mount)
        drive = mount['drive']
        circle = math.pi * drive['wheel_diameter']
        self.mpt = (circle / drive['ticks_per_rev_left'], circle / drive['ticks_per_rev_right'])
        self.track = true['wheel_separation_cmd']
        self.sign = -1.0 if true['reverse_drive'] else 1.0
        # The simulator moves the robot's frame as its profile has it, and the
        # lidar with it. The lidar being where it is, the real rotation centre
        # is here in that frame:
        lidar = [(d['lidar']['x'], d['lidar']['y'], d['lidar']['yaw']) for d in (told, true)]
        self.centre = compose(lidar[0], inverse(lidar[1]))
        node.get_logger().info(
            f'driven as mounted: forward command = {"back" if self.sign < 0 else "front"} of the '
            f'drive, real rotation centre at {[round(v, 3) for v in self.centre]} of the told one')
        self.fd, slave = os.openpty()
        tty.setraw(self.fd)
        tty.setraw(slave)
        os.set_blocking(self.fd, False)
        if os.path.islink(port):
            os.unlink(port)
        os.symlink(os.ttyname(slave), port)
        self.slave = slave            # kept open: the line stays up between bridge restarts
        self.buf = bytearray()
        self.target, self.told_at = (0, 0), 0.0
        self.path = [(time.monotonic(), 0.0, 0.0)]   # (t, m driven, rad turned), the drive's
        self.last = None              # the real centre's pose, exact
        self.start = time.monotonic()
        self.n = 0
        self.move = node.create_publisher(Twist, '/sim/cmd_vel', 10)
        node.create_subscription(TFMessage, '/sim/tf', self.on_exact, 100)
        node.create_timer(0.02, self.telemetry)
        node.create_timer(0.05, self.drive)

    def on_exact(self, msg):
        for tf in msg.transforms:
            if tf.child_frame_id != 'base_footprint':
                continue
            t = tf.transform
            at = compose((t.translation.x, t.translation.y, yaw_of(t.rotation)), self.centre)
            if self.last is not None:
                step = compose(inverse(self.last), at)
                turned = math.remainder(step[2], 2 * math.pi)
                # Along the arc's middle heading: what the wheels rolled.
                rolled = step[0] * math.cos(turned / 2) + step[1] * math.sin(turned / 2)
                _, s, th = self.path[-1]
                self.path.append((time.monotonic(), s + self.sign * rolled, th + turned))
                del self.path[:-20]
            self.last = at

    def rolled(self, t):
        """Metres driven and radians turned at time t, between the simulator's steps."""
        for (t0, s0, a0), (t1, s1, a1) in zip(self.path[-2::-1], self.path[:0:-1]):
            if t >= t0:
                k = min(1.0, (t - t0) / max(t1 - t0, 1e-3))
                return s0 + k * (s1 - s0), a0 + k * (a1 - a0)
        return self.path[0][1:]

    def read(self):
        try:
            self.buf += os.read(self.fd, 4096)
        except (BlockingIOError, OSError):
            pass
        size = len(self.CMD) + 5
        while len(self.buf) >= size:
            i = self.buf.find(self.CMD)
            if i < 0:
                del self.buf[:-1]
                break
            del self.buf[:i]
            if len(self.buf) < size:
                break
            data = bytes(self.buf[2:6])
            if protocol.xor_checksum(data) == self.buf[6]:
                self.target, self.told_at = struct.unpack('<hh', data), time.monotonic()
                del self.buf[:size]
            else:
                del self.buf[:1]

    def drive(self):
        self.read()
        left, right = self.target if time.monotonic() - self.told_at < 0.5 else (0, 0)
        left, right = left * self.mpt[0], right * self.mpt[1]
        v, w = self.sign * (left + right) / 2.0, (right - left) / self.track
        x, y, yaw = self.centre
        out = Twist()   # of the told frame's origin, carried round the real centre
        out.linear.x = v * math.cos(yaw) + w * y
        out.linear.y = v * math.sin(yaw) - w * x
        out.angular.z = w
        self.move.publish(out)

    def telemetry(self):
        now = time.monotonic() - 0.06     # a step behind, so that it can be told smoothly
        s, a = self.rolled(now)
        rate = (a - self.rolled(now - 0.1)[1]) / 0.1
        half = a * self.track / 2.0
        ticks = (int(round((s - half) / self.mpt[0])), int(round((s + half) / self.mpt[1])))
        body = struct.pack('<9h2i', 0, 0, 1000, 0, 0, int(rate * 572.957795), 0, 0,
                           int(math.remainder(a, 2 * math.pi) * 5729.57795), *ticks)
        frames = bytes([protocol.SYNC, protocol.TELEMETRY]) + body + bytes(
            [protocol.xor_checksum(body)])
        if self.n % 5 == 0:
            up = int((time.monotonic() - self.start) * 1000)
            frames += protocol.build_status(major=7, minor=0, uptime_ms=up)
        if self.n % 25 == 0:
            frames += protocol.build_board()
        self.n += 1
        try:
            os.write(self.fd, frames)
        except BlockingIOError:
            pass   # nobody reads (the bridge is not up yet)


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
    mount = os.environ.get('SIM_MOUNT')
    if mount:
        import yaml
        with open(mount) as f:
            real, errors = robot_profile.validate(yaml.safe_load(f))
        if errors:
            raise SystemExit(f'SIM_MOUNT {mount}: {errors}')
        node.esp32 = Esp32(node, real, os.path.join(os.environ['ROVER_HOME'], 'sim_esp32'))
        drift = None
    else:
        node.create_timer(0.05, tick)   # with SIM_MOUNT motor_bridge itself publishes it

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
