import collections
import json
import math
import struct
import threading
import time
import traceback

from geometry_msgs.msg import Quaternion, TransformStamped, Twist
from motor_bridge import protocol
from motor_bridge.protocol import FRAME_LEN, xor_checksum
from motor_bridge.stall_monitor import StallMonitor
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
import serial
from std_msgs.msg import Bool, String
from tf2_ros import TransformBroadcaster

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)

# Must match RX_SYNC0/RX_SYNC1 in the ESP32 firmware. 0x34 marks the
# ticks/s command payload; firmware still expecting raw PWM (0x33) ignores it.
RX_SYNC = bytes([0xCC, 0x34])

ACCEL_SCALE = 1000.0        # raw / 1000.0 -> g
GYRO_SCALE = 572.957795     # raw / this -> rad/s  (deg/s*10 encoding)
ANGLE_SCALE = 5729.57795    # raw / this -> rad    (deg*100 encoding)
G_TO_MPS2 = 9.80665
INT16_MAX = 32767


# A drive standing still: slower than this on both wheels (m/s).
STANDING = 0.02


def reverse_refusal(out_v, out_w, measured_l, measured_r, measured_age):
    """
    Say why the drive's forward/backward may not be swapped now; None when it may.

    Only standing still: swapped while driving, the same command would turn the
    robot round at once. out_v, out_w: what is being sent (after the slew);
    measured_*: wheel speeds (m/s), measured_age seconds old.
    """
    if abs(out_v) > 1e-3 or abs(out_w) > 1e-3:
        return 'the robot is being driven: stop it first'
    if measured_age < 0.5 and max(abs(measured_l), abs(measured_r)) > STANDING:
        return 'the wheels are still turning: wait until the robot stands'
    return None


def slew(current, target, accel, decel, dt):
    """Step current toward target: accel limits speeding up, decel everything else."""
    speeding_up = current * target >= 0.0 and abs(target) > abs(current)
    step = (accel if speeding_up else decel) * dt
    return current + max(-step, min(step, target - current))


class MotorBridgeNode(Node):
    """
    ROS2 <-> ESP32 bridge.

    Commands go out as per-wheel target speeds in encoder ticks/s, forward-positive
    on both wheels; the firmware owns motor mirroring and the speed loop.
    """

    def __init__(self):
        super().__init__('motor_bridge_node')

        self.declare_parameter('serial_port', '/dev/ttyACM0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('wheel_diameter_m', 0.09022)
        self.declare_parameter('wheel_separation_m', 0.44)
        self.declare_parameter('ticks_per_rev_left', 74)
        self.declare_parameter('ticks_per_rev_right', 73)
        self.declare_parameter('max_wheel_speed_mps', 0.3)
        self.declare_parameter('max_linear_accel_mps2', 0.3)
        self.declare_parameter('max_linear_decel_mps2', 1.0)
        self.declare_parameter('max_angular_accel_rps2', 1.0)
        self.declare_parameter('max_angular_decel_rps2', 2.0)
        self.declare_parameter('cmd_vel_timeout_s', 0.3)
        self.declare_parameter('cmd_send_rate_hz', 20.0)
        self.declare_parameter('odom_publish_rate_hz', 50.0)
        self.declare_parameter('velocity_window_s', 0.1)
        # The drive unit is mounted turned round: its forward is the robot's
        # backward. Rotation is unaffected (a half turn about the vertical axis
        # keeps left turns left turns); only the sign of linear motion flips,
        # in the commands and in the odometry.
        self.declare_parameter('reverse_drive', False)
        # Drive fault: a wheel commanded at >= stall_min_speed_mps that stays
        # under stall_ratio of it for stall_hold_s (stuck, blocked, dead motor,
        # broken wire) stops the motors and is reported on drive/fault.
        self.declare_parameter('stall_min_speed_mps', 0.05)
        self.declare_parameter('stall_ratio', 0.2)
        self.declare_parameter('stall_hold_s', 1.5)
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('odom_frame_id', 'odom')
        self.declare_parameter('base_frame_id', 'base_footprint')

        self.port_name = self.get_parameter('serial_port').value
        self.baud = self.get_parameter('baud_rate').value
        wheel_diameter = self.get_parameter('wheel_diameter_m').value
        self.wheel_separation = self.get_parameter('wheel_separation_m').value
        ticks_left = self.get_parameter('ticks_per_rev_left').value
        ticks_right = self.get_parameter('ticks_per_rev_right').value
        self.max_wheel_speed = self.get_parameter('max_wheel_speed_mps').value
        self.lin_accel = self.get_parameter('max_linear_accel_mps2').value
        self.lin_decel = self.get_parameter('max_linear_decel_mps2').value
        self.ang_accel = self.get_parameter('max_angular_accel_rps2').value
        self.ang_decel = self.get_parameter('max_angular_decel_rps2').value
        self.cmd_vel_timeout = self.get_parameter('cmd_vel_timeout_s').value
        cmd_rate = self.get_parameter('cmd_send_rate_hz').value
        odom_rate = self.get_parameter('odom_publish_rate_hz').value
        self.velocity_window_ns = int(self.get_parameter('velocity_window_s').value * 1e9)
        self.drive_sign = -1.0 if self.get_parameter('reverse_drive').value else 1.0
        self.stall_hold_s = self.get_parameter('stall_hold_s').value
        self.stall = StallMonitor(min_speed=self.get_parameter('stall_min_speed_mps').value,
                                  ratio=self.get_parameter('stall_ratio').value,
                                  hold_s=self.stall_hold_s)
        self._measured = (0.0, 0.0, 0.0)   # (monotonic time, left, right) wheel m/s, drive frame
        self.publish_tf = self.get_parameter('publish_tf').value
        self.odom_frame_id = self.get_parameter('odom_frame_id').value
        self.base_frame_id = self.get_parameter('base_frame_id').value

        self.meters_per_tick_left = (math.pi * wheel_diameter) / ticks_left
        self.meters_per_tick_right = (math.pi * wheel_diameter) / ticks_right
        self.cmd_period = 1.0 / cmd_rate
        # A step larger than half a meter between two ~20 ms samples can't be
        # real motion: the firmware rebooted and its counters restarted at 0.
        self.max_tick_jump = int(0.5 / self.meters_per_tick_left)

        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.imu_pub = self.create_publisher(Imu, 'imu/data_raw', 10)
        self.fault_pub = self.create_publisher(String, 'drive/fault', LATCHED)
        self.fault_pub.publish(String(data=''))
        # Firmware v6 status: version, last restart, IMU health, the board's own drive faults.
        self.status_pub = self.create_publisher(String, 'drive/status', LATCHED)
        # The drive's forward/backward setting as it is now (it can be changed
        # while running, from the web panel): the motion guard watches it.
        self.reversed_pub = self.create_publisher(Bool, 'drive/reversed', LATCHED)
        self.reversed_pub.publish(Bool(data=self.drive_sign < 0))
        self._fw_status = None
        self._fw_status_time = 0.0
        self._fw_fault_pending = None
        self._came_back = []   # when a fault was dropped because the board answered again
        self._imu_ok = True             # until a status frame says otherwise (or no v6 firmware)
        self._drive_state = None        # firmware 6.1: what it takes to move each wheel
        self._board = None              # firmware 7: the hoverboard board's battery, errors ...
        self._no_status_warned = False
        self._started = time.monotonic()
        # Only create the broadcaster when this node owns odom->base TF: the
        # constructor alone registers a (silent) /tf publisher.
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

        self.cmd_vel_sub = self.create_subscription(
            Twist, 'cmd_vel', self.cmd_vel_callback, 10)

        # Shared between the serial reader thread and the timer callbacks.
        self._state_lock = threading.Lock()
        self._latest = None
        self._new_telemetry = False
        self._rebase = True

        # Timer-callback-only odometry state.
        self._prev_enc = None
        self._history = collections.deque()
        self._x = 0.0
        self._y = 0.0
        self._theta = 0.0

        self._cmd_lock = threading.Lock()
        self._target_v = 0.0
        self._target_w = 0.0
        self._last_cmd_time = time.monotonic()
        self._v = 0.0
        self._w = 0.0

        self._serial_lock = threading.Lock()
        self._serial = None
        self._open_error_logged = False
        self._open_serial()

        self._stop_reader = threading.Event()
        self._reader_thread = threading.Thread(target=self._read_loop, daemon=True)
        self._reader_thread.start()

        # Only after every parameter is declared: rclpy also calls it for declarations.
        self.add_on_set_parameters_callback(self._on_set_parameters)

        self.create_timer(self.cmd_period, self.send_cmd_callback)
        self.create_timer(1.0 / odom_rate, self.publish_odom_callback)
        self.create_timer(1.0, self._status_timer_callback)

    # ---------------- serial connection ----------------

    def _open_serial(self):
        try:
            ser = serial.Serial(self.port_name, self.baud, timeout=0.05)
        except (serial.SerialException, OSError) as exc:
            if not self._open_error_logged:
                self.get_logger().error(
                    f'Could not open {self.port_name}: {exc}; retrying every second')
                self._open_error_logged = True
            return False
        with self._serial_lock:
            self._serial = ser
        with self._state_lock:
            self._rebase = True
        self._open_error_logged = False
        self.get_logger().info(f'motor_bridge connected on {self.port_name} @ {self.baud} baud')
        return True

    def _close_serial(self):
        with self._serial_lock:
            ser, self._serial = self._serial, None
        if ser is not None:
            try:
                ser.close()
            except (serial.SerialException, OSError):
                pass

    def _read_loop(self):
        buf = bytearray()
        while not self._stop_reader.is_set():
            try:
                self._read_step(buf)
            except Exception:  # noqa: B902 - this thread must never die silently
                # Without this an unexpected error ended the reader thread: no
                # telemetry and no reconnecting, until the node was restarted.
                self.get_logger().error(
                    f'Serial reader failed, reconnecting:\n{traceback.format_exc()}')
                buf.clear()
                self._close_serial()
                self._stop_reader.wait(0.5)

    def _read_step(self, buf):
        ser = self._serial
        if ser is None:
            if not self._open_serial():
                self._stop_reader.wait(1.0)
                return
            buf.clear()
            ser = self._serial
        try:
            # Read what has arrived instead of a fixed 256 bytes: waiting
            # for a full 256 delivered frames in ~44 ms batches that all
            # got the same timestamp.
            chunk = ser.read(max(1, ser.in_waiting))
        except (serial.SerialException, OSError) as exc:
            self.get_logger().error(f'Serial link lost ({exc}); reconnecting')
            self._close_serial()
            return
        if not chunk:
            return
        stamp = self.get_clock().now()
        buf.extend(chunk)

        while True:
            idx = buf.find(protocol.SYNC)
            if idx == -1:
                buf.clear()
                break
            if idx > 0:
                del buf[:idx]
            if len(buf) < FRAME_LEN:
                break
            frame = bytes(buf[:FRAME_LEN])
            kind = frame[1]
            if kind in (protocol.TELEMETRY, protocol.STATUS, protocol.DRIVE_STATE,
                        protocol.BOARD) and protocol.frame_ok(frame):
                if kind == protocol.TELEMETRY:
                    self._handle_frame(frame, stamp)
                elif kind == protocol.STATUS:
                    self._handle_status(protocol.parse_status(frame))
                elif kind == protocol.BOARD:
                    self._handle_board(protocol.parse_board(frame))
                else:
                    self._handle_drive_state(protocol.parse_drive_state(frame))
                del buf[:FRAME_LEN]
            else:
                del buf[:1]

    def _handle_frame(self, frame: bytes, stamp):
        ax, ay, az, gx, gy, gz, roll, pitch, yaw = struct.unpack_from('<9h', frame, 2)
        enc_l, enc_r = struct.unpack_from('<ii', frame, 20)

        imu_fields = {
            'ax': ax / ACCEL_SCALE * G_TO_MPS2,
            'ay': ay / ACCEL_SCALE * G_TO_MPS2,
            'az': az / ACCEL_SCALE * G_TO_MPS2,
            'gx': gx / GYRO_SCALE,
            'gy': gy / GYRO_SCALE,
            'gz': gz / GYRO_SCALE,
            'yaw': yaw / ANGLE_SCALE,
        }

        with self._state_lock:
            self._latest = (stamp, enc_l, enc_r, imu_fields)
            self._new_telemetry = True

    # ---------------- firmware status (v6) ----------------

    def _handle_status(self, st):
        log = self.get_logger()
        with self._state_lock:
            prev, self._fw_status = self._fw_status, st
            self._fw_status_time = time.monotonic()
        rebooted = prev is None or protocol.board_restarted(prev['uptime_s'], st['uptime_s'])
        if rebooted:
            log.info(f"ESP32 motor board: firmware v{st['firmware']}, protocol {st['protocol']}, "
                     f"last restart: {st['reset_text']}")
            if st['reset_reason'] in protocol.UNEXPECTED_RESETS and prev is not None:
                log.error(f"ESP32 motor board restarted unexpectedly: {st['reset_text']}")
            elif st['reset_reason'] in protocol.UNEXPECTED_RESETS:
                log.warning('ESP32 motor board: the last restart was not a normal one: '
                            f"{st['reset_text']}")
            if st['protocol'] != protocol.PROTOCOL_VERSION:
                log.error(f"ESP32 speaks protocol {st['protocol']}, this bridge "
                          f'{protocol.PROTOCOL_VERSION}: update the firmware or the bridge')
        if rebooted:
            # Firmware 6.1 pushes a stuck wheel until it moves (up to ~1.5 s
            # under load) and faults by itself when that fails: this check
            # then stays as a slower second layer.
            newer = self._fw_version(st) >= (6, 1)
            self.stall.hold_s = max(self.stall_hold_s, 3.5) if newer else self.stall_hold_s
        # IMU data only while the board says the IMU answers (its telemetry
        # carries zeros before the first sample). It comes up ~1.5 s after the
        # board: not worth an error until then.
        imu_ok = st['imu_ok']
        if imu_ok != self._imu_ok:
            self._imu_ok = imu_ok
            if imu_ok:
                log.info('ESP32 IMU answering; IMU data published')
            elif st['uptime_s'] >= 5.0:
                log.error('ESP32 IMU not answering: IMU data withheld (the EKF runs on wheel '
                          'odometry alone) and the board lost its encoder/gyro cross-checks')
        new_fault = st['fault_code'] and (prev is None or prev['fault_code'] == 0
                                          or st['fault_count'] != prev['fault_count'])
        if new_fault:
            mpt = {'left': self.meters_per_tick_left, 'right': self.meters_per_tick_right}
            wheel = st['fault_wheel']
            scale = mpt.get(wheel, self.meters_per_tick_left)
            fault = {
                'wheel': wheel,
                'kind': st['fault_kind'],
                'source': 'firmware',
                'target': round(st['fault_target_tps'] * scale, 3),
                'measured': round(st['fault_measured_tps'] * scale, 3),
                'pwm': st['fault_pwm'],
            }
            log.error(f"ESP32 stopped the motors: {st['fault_kind']} on drive wheel {wheel} "
                      f"(target {st['fault_target_tps']} ticks/s, measured "
                      f"{st['fault_measured_tps']} ticks/s, PWM {st['fault_pwm']})")
            with self._state_lock:
                self._fw_fault_pending = fault

    @staticmethod
    def _fw_version(st):
        try:
            return tuple(int(x) for x in st['firmware'].split('.'))
        except ValueError:
            return (0, 0)

    def _handle_drive_state(self, state):
        robot = protocol.to_robot_frame(state, self.drive_sign < 0)
        with self._state_lock:
            prev, self._drive_state = self._drive_state, robot
        # Tell when a wheel's start needs clearly more (or less) than before:
        # that is the load on the robot, or friction building up.
        for wheel in ('left', 'right'):
            for way in ('forward', 'backward'):
                now = robot['start_pwm'][wheel][way]
                was = prev['start_pwm'][wheel][way] if prev else 0
                if now and abs(now - was) >= 80:
                    self.get_logger().info(
                        f'{wheel} wheel needed {now} PWM to start {way} '
                        f"(before: {was or 'not yet known'}); "
                        f"rolling load +{robot['load_pwm'][wheel]}")

    def _handle_board(self, board):
        robot = protocol.to_robot_frame(board, self.drive_sign < 0)
        with self._state_lock:
            prev, self._board = self._board, robot
        log = self.get_logger()
        if robot['answers'] and (prev is None or not prev['answers']):
            log.info(f"Hoverboard board answers: link version {robot['version']}, "
                     f"battery {robot['battery_v']:.1f} V, {robot['temp_c']:.0f} C")
        elif prev is not None and prev['answers'] and not robot['answers']:
            log.error('Hoverboard board stopped answering the ESP32 (its power, the RX/TX wires)')
        if prev is not None and robot['restarts'] != prev['restarts']:
            log.error(f"Hoverboard board restarted ({robot['restarts']} times since the "
                      "ESP32's start)")
        for wheel in ('left', 'right'):
            error = robot['error'][wheel]
            if error and (prev is None or error != prev['error'][wheel]):
                log.error(f'Hoverboard board: {wheel} wheel: {error}')

    def _status_timer_callback(self):
        with self._state_lock:
            st, age = self._fw_status, time.monotonic() - self._fw_status_time
            telemetry = self._latest is not None
        if st is None:
            if telemetry and not self._no_status_warned and \
                    time.monotonic() - self._started > 5.0:
                self._no_status_warned = True
                self.get_logger().warning(
                    'No status frames from the ESP32 (firmware older than v6): the board '
                    'does not check its own drive, only this bridge does')
            return
        report = {k: st[k] for k in ('firmware', 'protocol', 'reset_text', 'uptime_s', 'imu_ok',
                                     'drivers_on', 'fault_kind', 'fault_count', 'i2c_errors',
                                     'bad_commands', 'max_ctrl_gap_ms')}
        report['age_s'] = round(age, 2)
        report['reversed'] = self.drive_sign < 0
        with self._state_lock:
            drive, board = self._drive_state, self._board
        if board is not None:
            report['board'] = board
        if drive is not None:
            report['start_pwm'] = drive['start_pwm']
            report['load_pwm'] = drive['load_pwm']
            report['push_limit'] = drive['push_limit']
        self.status_pub.publish(String(data=json.dumps(report)))

    # ---------------- drive direction, changed while running ----------------

    def _on_set_parameters(self, params):
        """Take a new reverse_drive while the robot stands; refuse anything else at run time."""
        for p in params:
            if p.name != 'reverse_drive':
                return SetParametersResult(
                    successful=False, reason=f'{p.name} is read at start only')
            # rclpy's own type enum: the message's ParameterType numbers never
            # equal it (2026-12-18 every request was refused as "not a bool").
            if p.type_ != Parameter.Type.BOOL:
                return SetParametersResult(successful=False, reason='reverse_drive is a bool')
            t_meas, meas_l, meas_r = self._measured
            why = reverse_refusal(self._v, self._w, meas_l, meas_r, time.monotonic() - t_meas)
            if why is not None:
                self.get_logger().warning(f'reverse_drive not changed: {why}')
                return SetParametersResult(successful=False, reason=why)
        for p in params:
            sign = -1.0 if p.value else 1.0
            if sign != self.drive_sign:
                with self._cmd_lock:
                    # A command taken in the old frame must not run in the new one.
                    self.drive_sign = sign
                    self._target_v = self._target_w = 0.0
                self.get_logger().warning(
                    "Drive direction changed: forward is now the drive's "
                    + ('backward' if p.value else 'forward') + ' (reverse_drive '
                    + str(bool(p.value)).lower() + ')')
            self.reversed_pub.publish(Bool(data=bool(p.value)))
        return SetParametersResult(successful=True)

    # ---------------- cmd_vel -> serial ----------------

    def cmd_vel_callback(self, msg: Twist):
        with self._cmd_lock:
            self._target_v = self.drive_sign * msg.linear.x
            self._target_w = msg.angular.z
            self._last_cmd_time = time.monotonic()

    def send_cmd_callback(self):
        with self._cmd_lock:
            v_target = self._target_v
            w_target = self._target_w
            age = time.monotonic() - self._last_cmd_time
        if age > self.cmd_vel_timeout:
            v_target = 0.0
            w_target = 0.0

        # teleop publishes raw steps straight to cmd_vel (no velocity_smoother),
        # so acceleration is limited here too, before it can spin a wheel.
        self._v = slew(self._v, v_target, self.lin_accel, self.lin_decel, self.cmd_period)
        self._w = slew(self._w, w_target, self.ang_accel, self.ang_decel, self.cmd_period)

        v_left = self._v - self._w * self.wheel_separation / 2.0
        v_right = self._v + self._w * self.wheel_separation / 2.0
        peak = max(abs(v_left), abs(v_right))
        if peak > self.max_wheel_speed:
            # Scale both wheels together so the turn radius is preserved.
            scale = self.max_wheel_speed / peak
            v_left *= scale
            v_right *= scale

        t_meas, meas_l, meas_r = self._measured
        if time.monotonic() - t_meas > 0.3:
            meas_l = meas_r = 0.0   # no wheel feedback: as good as not moving
        was_faulted = self.stall.fault is not None
        with self._state_lock:
            fw_fault, self._fw_fault_pending = self._fw_fault_pending, None
        if fw_fault is not None:
            self.stall.trip(fw_fault)
        elif was_faulted and self._board_came_back():
            self.stall.release()
        fault = self.stall.update(v_left, v_right, meas_l, meas_r, self.cmd_period,
                                  held=self._board_holds_fault())
        if fault is not None:
            if not was_faulted:
                self._report_fault(fault)
            self._v = self._w = 0.0
            v_left = v_right = 0.0
        elif was_faulted:
            self.get_logger().info('Drive fault cleared')
            self.fault_pub.publish(String(data=''))

        self._send_targets(v_left / self.meters_per_tick_left,
                           v_right / self.meters_per_tick_right)

    def _report_fault(self, fault):
        # In the robot's frame: with a reversed drive, its left wheel is the
        # drive's right one and its forward the drive's backward.
        report = protocol.fault_to_robot_frame(fault, self.drive_sign < 0)
        report['time'] = time.time()
        wheel = report.get('wheel')
        report.setdefault('kind', 'stall')
        report.setdefault('source', 'bridge')
        side = f'{wheel} wheel' if wheel else 'drive'
        what = {
            'stall': 'does not turn',
            'reverse': 'turns against the command (swapped motor or encoder wires?)',
            'overspeed': 'runs far faster than commanded (motor driver?)',
            'encoder_gyro': 'turns the robot but its encoder does not count',
            'control_timeout': 'control loop on the ESP32 stalled',
            'encoder_accel': 'shows no motion while the accelerometer says the robot moves',
            'board_silent': 'board (hoverboard) does not answer the ESP32: power, RX/TX wires?',
            'wheel_sensor': "hall sensors are dead (the motor's sensor cable?)",
            'board_hot': 'board (hoverboard) is too hot',
            'battery_low': 'battery is low',
            'board_old': 'board (hoverboard) has an old firmware without its own brake',
            'turn_mismatch': 'wheels do not agree with the gyro (slipping, hall sensors?)',
        }.get(report['kind'], report['kind'])
        self.get_logger().error(
            f"Drive fault ({report['source']}): {side} {what}; "
            f"commanded {report['target']:+.2f} m/s, measured {report['measured']:+.2f} m/s; "
            'motors stopped')
        self.fault_pub.publish(String(data=json.dumps(report)))

    def _send_targets(self, ticks_per_s_left: float, ticks_per_s_right: float):
        tl = max(-INT16_MAX, min(INT16_MAX, int(round(ticks_per_s_left))))
        tr = max(-INT16_MAX, min(INT16_MAX, int(round(ticks_per_s_right))))
        payload = struct.pack('<hh', tl, tr)
        frame = RX_SYNC + payload + bytes([xor_checksum(payload)])
        with self._serial_lock:
            if self._serial is None:
                return
            try:
                self._serial.write(frame)
            except (serial.SerialException, OSError):
                pass  # the reader thread notices the dead link and reconnects

    # ---------------- odometry / imu publishing ----------------

    def _rebase_to(self, stamp_ns, enc_l, enc_r):
        self._prev_enc = (enc_l, enc_r)
        self._history.clear()
        self._history.append((stamp_ns, enc_l, enc_r))

    def _board_holds_fault(self):
        """
        Tell whether the ESP32 itself still refuses to drive, or went silent.

        It says so ten times a second (firmware 6 and later; older ones never
        do) and lets go of a fault by itself: wheels and commands still for half
        a second, and the cause gone (a battery back at 21.5 V, a cooler board).
        """
        with self._state_lock:
            st, age = self._fw_status, time.monotonic() - self._fw_status_time
        return st is not None and (age > 1.0 or st['fault_code'] != 0)

    def _board_came_back(self):
        """
        Tell whether the latched fault was only the hoverboard board's short silence, now over.

        The ESP32 clears that fault by itself once the board answers again and
        the wheels stand, so the drive is sound: Nav2, which knows nothing of it,
        goes on with its goal at once instead of after its recoveries (73 s in
        the Gazebo arena, 2026-12-16). Twice a minute at most: a board that keeps
        going silent has a bad contact, and then someone has to stop the robot.
        """
        fault = self.stall.fault
        if fault.get('kind') != 'board_silent' or fault.get('source') != 'firmware':
            return False
        with self._state_lock:
            st, age = self._fw_status, time.monotonic() - self._fw_status_time
        if st is None or age > 0.5 or st['fault_code']:
            return False
        now = time.monotonic()
        self._came_back = [t for t in self._came_back if now - t < 60.0]
        if len(self._came_back) >= 2:
            return False
        self._came_back.append(now)
        self.get_logger().warning('The hoverboard board answers again: driving goes on')
        return True

    def publish_odom_callback(self):
        with self._state_lock:
            if self._latest is None or not self._new_telemetry:
                return
            stamp, enc_l, enc_r, imu_fields = self._latest
            self._new_telemetry = False
            rebase = self._rebase
            self._rebase = False

        stamp_ns = stamp.nanoseconds
        if self._imu_ok:
            self._publish_imu(stamp, imu_fields)

        if rebase or self._prev_enc is None:
            self._rebase_to(stamp_ns, enc_l, enc_r)
            return

        delta_l = enc_l - self._prev_enc[0]
        delta_r = enc_r - self._prev_enc[1]
        if abs(delta_l) > self.max_tick_jump or abs(delta_r) > self.max_tick_jump:
            self.get_logger().warning(
                f'Encoder jump of ({delta_l}, {delta_r}) ticks, assuming the ESP32 '
                'restarted; re-basing odometry instead of integrating it')
            self._rebase_to(stamp_ns, enc_l, enc_r)
            return
        self._prev_enc = (enc_l, enc_r)

        dist_l = delta_l * self.meters_per_tick_left
        dist_r = delta_r * self.meters_per_tick_right
        dist_center = self.drive_sign * (dist_l + dist_r) / 2.0
        dtheta = (dist_r - dist_l) / self.wheel_separation
        self._x += dist_center * math.cos(self._theta + dtheta / 2.0)
        self._y += dist_center * math.sin(self._theta + dtheta / 2.0)
        self._theta += dtheta

        # Velocity over a ~100 ms window: at walking speed a single 20 ms step
        # holds only 0-2 encoder ticks, far too coarse to fuse as a speed.
        self._history.append((stamp_ns, enc_l, enc_r))
        while len(self._history) > 2 and \
                stamp_ns - self._history[1][0] >= self.velocity_window_ns:
            self._history.popleft()
        t0, l0, r0 = self._history[0]
        span = (stamp_ns - t0) * 1e-9
        v = 0.0
        w = 0.0
        if span > 0.0:
            vl = (enc_l - l0) * self.meters_per_tick_left / span
            vr = (enc_r - r0) * self.meters_per_tick_right / span
            self._measured = (time.monotonic(), vl, vr)
            v = self.drive_sign * (vl + vr) / 2.0
            w = (vr - vl) / self.wheel_separation

        quat = Quaternion(x=0.0, y=0.0,
                          z=math.sin(self._theta / 2.0), w=math.cos(self._theta / 2.0))

        odom = Odometry()
        odom.header.stamp = stamp.to_msg()
        odom.header.frame_id = self.odom_frame_id
        odom.child_frame_id = self.base_frame_id
        odom.pose.pose.position.x = self._x
        odom.pose.pose.position.y = self._y
        odom.pose.pose.orientation = quat
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w
        # Wheel yaw is untrusted (slip); the EKF takes yaw rate from the IMU.
        odom.pose.covariance[0] = 0.01
        odom.pose.covariance[7] = 0.01
        odom.pose.covariance[35] = 0.2
        odom.twist.covariance[0] = 0.01
        odom.twist.covariance[7] = 0.001   # diff drive: sideways speed is ~0
        odom.twist.covariance[35] = 0.1
        self.odom_pub.publish(odom)

        if self.tf_broadcaster is not None:
            tf_msg = TransformStamped()
            tf_msg.header.stamp = odom.header.stamp
            tf_msg.header.frame_id = self.odom_frame_id
            tf_msg.child_frame_id = self.base_frame_id
            tf_msg.transform.translation.x = self._x
            tf_msg.transform.translation.y = self._y
            tf_msg.transform.rotation = quat
            self.tf_broadcaster.sendTransform(tf_msg)

    def _publish_imu(self, stamp, imu_fields):
        imu_msg = Imu()
        imu_msg.header.stamp = stamp.to_msg()
        imu_msg.header.frame_id = 'imu_link'
        imu_msg.linear_acceleration.x = imu_fields['ax']
        imu_msg.linear_acceleration.y = imu_fields['ay']
        imu_msg.linear_acceleration.z = imu_fields['az']
        imu_msg.angular_velocity.x = imu_fields['gx']
        imu_msg.angular_velocity.y = imu_fields['gy']
        imu_msg.angular_velocity.z = imu_fields['gz']
        imu_msg.orientation.z = math.sin(imu_fields['yaw'] / 2.0)
        imu_msg.orientation.w = math.cos(imu_fields['yaw'] / 2.0)
        # Gyro-integrated yaw drifts (no magnetometer): mark orientation unusable.
        imu_msg.orientation_covariance[0] = -1.0
        imu_msg.angular_velocity_covariance[0] = 0.01
        imu_msg.angular_velocity_covariance[4] = 0.01
        imu_msg.angular_velocity_covariance[8] = 0.0004
        imu_msg.linear_acceleration_covariance[0] = 0.04
        imu_msg.linear_acceleration_covariance[4] = 0.04
        imu_msg.linear_acceleration_covariance[8] = 0.04
        self.imu_pub.publish(imu_msg)

    def destroy_node(self):
        self._stop_reader.set()
        self._send_targets(0.0, 0.0)
        if self._reader_thread.is_alive():
            self._reader_thread.join(timeout=1.0)
        self._close_serial()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MotorBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        # rclpy's SIGINT handler may already have shut the context down.
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
