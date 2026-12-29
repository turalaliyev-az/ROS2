"""ROS interface of the web server: robot state in, commands out."""
import collections
import json
import math
import threading
import time

from action_msgs.srv import CancelGoal
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PointStamped, PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import BackUp, DriveOnHeading, FollowWaypoints, NavigateToPose, Spin
from nav2_msgs.msg import CollisionMonitorState, SpeedLimit
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rover_bringup import profile as robot_profile
from rover_web import stall_recovery
from rover_web.goal_check import arrival_report, arrival_text, path_length, traverse_corners
from sensor_msgs.msg import CameraInfo, Image, LaserScan, PointCloud2
from std_msgs.msg import Bool, String
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformException, TransformListener

BUMP_RADIUS_M = 0.10   # rover_perception.map_changes.BUMP_RADIUS_M
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
SUCCEEDED, CANCELED = 4, 5
MANUAL_MAX_TURN = robot_profile.MAX_TURN_RATE  # rad/s

# Scans drawn on the phone's map: (topic, keep every n-th ray, max range m).
SCAN_SOURCES = {'lidar': ('scan', 2, 8.0), 'camera': ('camera_scan', 4, 4.0)}
# Camera pictures are only subscribed while someone is looking at them: the
# raw colour stream alone is ~27 MB/s of DDS traffic.
CAMERA_TOPICS = {'color': '/camera/camera/color/image_raw',
                 'depth': '/camera/camera/depth/image_rect_raw'}
CAMERA_IDLE_S = 5.0


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quat_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def make_pose(x, y, yaw, stamp):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = stamp
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def drive_fault_text(fault):
    """Operator's message for a drive fault from motor_bridge (or the ESP32 itself)."""
    side = {'left': 'Sol', 'right': 'Sağ'}.get(fault.get('wheel'))
    wheel = f'{side} təkər' if side else 'Təkərlərdən biri'
    target, measured = abs(fault.get('target', 0)), abs(fault.get('measured', 0))
    kind = fault.get('kind', 'stall')
    if kind == 'reverse':
        return (f'{wheel} əmrin əksinə fırlanır: robot dayandırıldı. Mühərrik və ya enkoder '
                'naqilləri yerini dəyişib (səhv taxılıb) ola bilər.')
    if kind == 'overspeed':
        return (f'{wheel} əmr ediləndən çox sürətli fırlanır (faktiki {measured:.2f} m/s): '
                'mühərriklər söndürüldü. Mühərrik sürücüsünü və enkoderi yoxlayın.')
    if kind == 'encoder_gyro':
        if side:
            # Firmware 6.3 names the wheel: the body turned its way, its encoder silent.
            return (f'{side} təkər robotu döndərir, amma onun enkoderi saymır: robot '
                    f'dayandırıldı. {side} təkərin enkoder kabelini və konnektorunu yoxlayın.')
        return ('Robot dönür, amma təkər enkoderləri bunu göstərmir: robot dayandırıldı. '
                'Enkoder kabellərini yoxlayın.')
    if kind == 'encoder_accel':
        return ('Robot hərəkət edir, amma hər iki təkərin enkoderi bunu göstərmir: robot '
                'dayandırıldı. Enkoder kabellərini və onların qida naqilini yoxlayın.')
    if kind == 'board_silent':
        return ('Mühərrik lövhəsi (hoverbord) ESP32-yə cavab vermir: robot dayandırıldı. Lövhənin '
                'qidasını və RX/TX/GND naqillərini yoxlayın.')
    if kind == 'wheel_sensor':
        return (f'{wheel}: mühərrikin holl datçikləri işləmir, robot dayandırıldı. Həmin təkərin '
                'nazik datçik kabelini yoxlayın.')
    if kind == 'board_hot':
        return ('Mühərrik lövhəsi çox qızıb: robot dayandırıldı. Soyumasını gözləyin, yükü və '
                'təkərlərin sərbəst fırlanmasını yoxlayın.')
    if kind == 'battery_low':
        return 'Mühərriklərin batareyası boşalıb: robot dayandırıldı. Batareyanı doldurun.'
    if kind == 'board_old':
        return ('Mühərrik lövhəsində (hoverbord) köhnə proqram var: əlaqə kəsiləndə özü əyləc '
                'etmir, ona görə robot sürülmür. Lövhəyə yeni proqramı yükləyin.')
    if kind == 'turn_mismatch':
        return ('Robotun dönməsi təkərlərin fırlanmasına uyğun gəlmir: robot dayandırıldı. '
                'Təkər sürüşür, ya da holl datçiki səhv sayır.')
    if kind == 'control_timeout':
        return ('Mühərrik platasının (ESP32) idarə dövrü dayandı: mühərriklər söndürüldü. '
                'Təkrar olarsa platanı yoxlayın.')
    if fault.get('source') == 'firmware' and fault.get('pwm'):
        # Firmware 6.1 pushed the wheel up to its limit before giving up.
        return (f"{wheel} PWM {abs(fault['pwm'])} gücündə belə tərpənmədi: robot dayandırıldı. "
                'Yük çox ağırdır, təkər ilişib, ya da mühərrik enerji almır '
                '(sürücünün bağlantılarını yoxlayın).')
    return (f'{wheel} hərəkət etmir (əmr {target:.2f} m/s, faktiki {measured:.2f} m/s): '
            'robot dayandırıldı. Maneəni, təkəri, mühərrik kabelini və sürücünün '
            'bağlantılarını yoxlayın.')


class RosSide(Node):

    def __init__(self):
        super().__init__('rover_web_server')
        self.declare_parameter('port', 8080)
        # Mode entered at boot: navigation | mapping | idle | none (none: another
        # process runs Nav2, e.g. the loopback simulator).
        self.declare_parameter('start_mode', 'navigation')

        self.lock = threading.Lock()
        self.events = collections.deque(maxlen=50)
        self.map_msg = None
        self.map_version = 0
        self.amcl = None
        self.amcl_count = 0
        self.last_seen = {'esp32': 0.0, 'lidar': 0.0, 'camera': 0.0}
        self.velocity = (0.0, 0.0)
        self.explore_status = ''
        self.nav = {'active': False, 'kind': '', 'text': '', 'current': 0, 'total': 0,
                    'remaining': None}
        # Where the operator sent it (the map's goal marker) and, once
        # navigation ended, how close it got (goal_check.arrival_report).
        # The id changes with every new mission, not with a recovery resend.
        self.goal_id = 0
        self.last_goal = None
        self.nav_speed = 0.2
        # Nav2's turn regulation follows nav_speed (see _tune_controller).
        self.controller_params = AsyncParameterClient(self, 'controller_server')
        self.tuned_speed = None  # nav_speed the controller is tuned for
        self._tuning = False
        self.scans = {}          # 'lidar' | 'camera' -> (receive time, latest LaserScan)
        self.lidar_recent = collections.deque(maxlen=10)  # (receive time, LaserScan)
        self.camera_msgs = {}    # 'color' | 'depth' -> latest Image
        self.camera_wanted = {}  # kind -> monotonic time of the last request
        self.camera_subs = {}
        self.objects = None          # latest /perception/objects (parsed JSON)
        self.objects_time = 0.0
        self.perception_status = ''
        self.people_cloud_time = 0.0  # monotonic: the collision monitor's people source, last seen
        self.monitor_state = (0, '')  # collision monitor (action_type, polygon_name)
        self.on_table_arrived = None  # Controller hook: called with the table's name
        self.why_unreachable = lambda report: ''  # Controller hook: a failed trip's reason
        self.drive_fault = None       # latest motor_bridge drive fault (dict) while it lasts
        self.drive_status = None      # motor_bridge /drive/status: the ESP32 board's state (dict)
        self.terrain = (0.0, {})      # (monotonic time, rover_depth's /depth/terrain report)
        self.journal = None           # eventlog.EventLog, set by the web server

        self.goal_handle = None
        self.goal_seq = 0
        self._spins_left = 0
        self.route_points = []  # [(x, y)] of the route being driven
        # A stalled wheel on a mission: mark the spot, back off, go again.
        self.recovery = stall_recovery.StallRecovery()
        self.recovery_blockers = None  # set by the web server: () -> [reasons]
        self._backoff_pending = None   # backing off: None (running) | 'ok' | 'failed'
        self._bump = None              # (pose, wheel, forward) where a wheel stalled
        self.map_changes = None        # latest /perception/map_changes (dict)
        self.nearest = (0.0, None)     # (monotonic time, /perception/nearest_obstacle dict)
        # rover_depth's motion_guard (the last check before the motors): what
        # it holds back and why; and motor_bridge's forward/backward (hardware) setting.
        self.guard = (0.0, None)       # (monotonic time, /safety/guard dict)
        # rover_localization's loc_keeper (navigation only): (monotonic time,
        # dict) with 'state' good | checking | corrected | weak | lost
        self.loc_status = (0.0, None)
        self.drive_reversed = None     # /drive/reversed: True, False, None (not heard yet)
        # The traverse Nav2 follows to the current goal (planner_server's
        # /plan, drawn again only when an obstacle comes onto it): its
        # corners, length, and how often it was drawn again for this goal.
        self.traverse = None
        # Delivery orders (rover_orders' orders_node): every order and the
        # trip it wants now; the Controller drives it. (monotonic time, dict)
        self.orders = (0.0, None)
        # Taught ways (rover_tracks' tracks_node): the ways, the recording, the
        # one being driven and the trip it wants now, driven the same way.
        self.tracks = (0.0, None)
        self.points = (0.0, None)   # the points put down by driving, same node
        self._held = None    # (seq, send, until): a goal waiting for borders to go

        self.create_subscription(OccupancyGrid, 'map', self._on_map, LATCHED)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self._on_amcl, LATCHED)
        self.create_subscription(Odometry, 'wheel_odom', self._on_odom, 10)
        for key, (topic, _, _) in SCAN_SOURCES.items():
            self.create_subscription(LaserScan, topic, self._scan_callback(key),
                                     qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/camera/depth/camera_info',
                                 self._seen('camera'), qos_profile_sensor_data)
        self.create_subscription(String, 'explore/status', self._on_explore, LATCHED)
        self.create_subscription(String, 'perception/objects', self._on_objects, 10)
        self.create_subscription(String, 'perception/status', self._on_perception_status, LATCHED)
        self.create_subscription(String, 'localization/status', self._on_loc_status, 10)
        # Only that it arrives: without it the collision monitor holds the robot.
        self.create_subscription(PointCloud2, 'perception/people_cloud', self._on_people_cloud,
                                 qos_profile_sensor_data)
        self.create_subscription(CollisionMonitorState, 'collision_monitor_state',
                                 self._on_monitor_state, 10)
        self.create_subscription(String, 'drive/fault', self._on_drive_fault, LATCHED)
        self.create_subscription(String, 'drive/status', self._on_drive_status, LATCHED)
        self.create_subscription(String, '/depth/terrain', self._on_terrain, 10)
        self.create_subscription(String, 'perception/map_changes', self._on_map_changes, 10)
        self.create_subscription(String, 'perception/nearest_obstacle', self._on_nearest, 10)
        self.create_subscription(String, '/safety/guard', self._on_guard, LATCHED)
        self.create_subscription(Bool, '/drive/reversed', self._on_reversed, LATCHED)
        self.create_subscription(Path, '/plan', self._on_plan, 10)
        # The same traverse pulled into straight legs (rover_traverse, in
        # Nav2's smoother_server): what the robot follows, shown instead.
        self.create_subscription(Path, '/plan_smoothed', self._on_plan_straight, 10)

        self.create_subscription(String, 'orders/state', self._on_orders, LATCHED)
        self.create_subscription(String, 'orders/event', self._on_order_event, 20)
        self.orders_pub = self.create_publisher(String, 'orders/command', 20)
        self.create_subscription(String, 'tracks/state', self._on_tracks, LATCHED)
        self.create_subscription(String, 'tracks/event', self._on_order_event, 20)
        self.tracks_pub = self.create_publisher(String, 'tracks/command', 20)
        self.create_subscription(String, 'points/state', self._on_points, LATCHED)
        self.points_pub = self.create_publisher(String, 'points/command', 20)

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        # collision_monitor's input: manual driving through here gets the same
        # "slow down / stop before an obstacle" protection as Nav2.
        self.safe_cmd_pub = self.create_publisher(Twist, 'cmd_vel_smoothed', 10)
        self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        self.speed_pub = self.create_publisher(SpeedLimit, 'speed_limit', 10)
        self.people_guard_pub = self.create_publisher(Bool, 'perception/people_guard', LATCHED)
        # Where the robot is heading, for the detector: people there are the
        # customers it is going to, not obstacles. Empty frame_id = none.
        self.destination_pub = self.create_publisher(PoseStamped, 'perception/destination',
                                                     LATCHED)
        self.bump_pub = self.create_publisher(PointStamped, 'perception/bump', 10)
        # The panel's STOP, held by motion_guard until "Davam et" (latched: a
        # restarted guard learns it again).
        self.operator_stop_pub = self.create_publisher(Bool, '/safety/operator_stop', LATCHED)
        self.map_changes_cmd_pub = self.create_publisher(String, 'perception/map_changes_cmd', 10)

        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.route_client = ActionClient(self, FollowWaypoints, 'follow_waypoints')
        self.spin_client = ActionClient(self, Spin, 'spin')
        self.backup_client = ActionClient(self, BackUp, 'backup')
        self.clear_costmap_clients = [
            self.create_client(ClearEntireCostmap, f'{c}/clear_entirely_{c}')
            for c in ('local_costmap', 'global_costmap')]
        self.drive_on_heading_client = ActionClient(self, DriveOnHeading, 'drive_on_heading')
        self.global_loc = self.create_client(Empty, 'reinitialize_global_localization')
        # Direct cancel services, to stop goals this node didn't send (explorer, CLI).
        self.cancel_all_clients = [
            self.create_client(CancelGoal, f'{action}/_action/cancel_goal')
            for action in ('navigate_to_pose', 'follow_waypoints', 'spin', 'backup',
                           'drive_on_heading')]

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Resent every second: controller_server comes and goes with the mode.
        self.create_timer(1.0, self._publish_speed_limit)
        self.create_timer(1.0, self._manage_camera_subs)
        self.create_timer(0.1, self._send_held)

    # ---------------- state in ----------------

    def event(self, level, text):
        self.events.append((level, text))
        if self.journal is not None:
            self.journal.write('event', level=level, text=text)

    def _on_drive_status(self, msg):
        try:
            status = json.loads(msg.data)
        except ValueError:
            return
        prev, self.drive_status = self.drive_status, status
        changed = prev is None or prev.get('firmware') != status.get('firmware') or \
            status.get('uptime_s', 0) < prev.get('uptime_s', 0)   # the board restarted
        if self.journal is not None and changed:
            self.journal.write('firmware', version=status.get('firmware'),
                               reset=status.get('reset_text'))

    def _on_terrain(self, msg):
        try:
            report = json.loads(msg.data)
        except ValueError:
            return
        self.terrain = (time.monotonic(), report)

    def camera_mount(self):
        """
        Get where the camera really is, when that is far from its place in the profile.

        {'height', 'profile_height' (m), 'roll_deg', 'pitch_deg'} from
        rover_depth, or None: it is where it should be, or nobody has measured.
        """
        at, report = self.terrain
        return report.get('mount') if time.monotonic() - at < 3.0 else None

    def _seen(self, key):
        def callback(_msg):
            self.last_seen[key] = time.monotonic()
        return callback

    def _scan_callback(self, key):
        def callback(msg):
            # Receive time, not header stamps: the camera's may run on its own clock.
            self.scans[key] = (time.monotonic(), msg)
            if key == 'lidar':
                self.last_seen['lidar'] = time.monotonic()
                self.lidar_recent.append(self.scans[key])
        return callback

    def lidar_points(self, since):
        """
        Merge the lidar scans received after `since` (monotonic) into robot-frame points.

        Returns (Nx2 array, number of scans), or None.
        """
        scans = [m for t, m in list(self.lidar_recent) if t > since]
        if not scans:
            return None
        try:
            t = self.tf_buffer.lookup_transform('base_footprint', scans[0].header.frame_id,
                                                rclpy.time.Time())
        except TransformException:
            return None
        rot, tr = quat_matrix(t.transform.rotation), t.transform.translation
        pts = []
        for msg in scans:
            r = np.asarray(msg.ranges, dtype=float)
            a = msg.angle_min + msg.angle_increment * np.arange(len(r))
            ok = np.isfinite(r) & (r > max(msg.range_min, 0.05)) & (r < min(msg.range_max, 15.0))
            local = np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok]), np.zeros(ok.sum())])
            world = rot @ local
            pts.append(np.stack([world[0] + tr.x, world[1] + tr.y], axis=1))
        return np.concatenate(pts), len(scans)

    def scan_points(self, frame):
        """Recent scans as flat [x0, y0, x1, y1, ...] lists in `frame`, for drawing."""
        out = {}
        now = time.monotonic()
        for key, (_, step, max_range) in SCAN_SOURCES.items():
            received, msg = self.scans.get(key, (0.0, None))
            if msg is None or now - received > 1.0:
                continue
            try:
                t = self.tf_buffer.lookup_transform(frame, msg.header.frame_id, rclpy.time.Time())
            except TransformException:
                continue
            ranges = np.asarray(msg.ranges, dtype=np.float32)[::step]
            angles = msg.angle_min + np.arange(len(ranges)) * step * msg.angle_increment
            ok = np.isfinite(ranges) & (ranges > max(msg.range_min, 0.05)) & \
                (ranges < min(msg.range_max, max_range))
            r, a = ranges[ok], angles[ok]
            local = np.stack([r * np.cos(a), r * np.sin(a), np.zeros_like(r)])
            world = quat_matrix(t.transform.rotation) @ local
            tr = t.transform.translation
            xy = np.stack([world[0] + tr.x, world[1] + tr.y], axis=1)
            out[key] = np.round(xy, 2).ravel().tolist()
        return out

    # ---------------- camera pictures (on demand) ----------------

    def want_camera(self, kind):
        self.camera_wanted[kind] = time.monotonic()

    def _manage_camera_subs(self):
        now = time.monotonic()
        for kind, topic in CAMERA_TOPICS.items():
            wanted = now - self.camera_wanted.get(kind, -1e9) < CAMERA_IDLE_S
            if wanted and kind not in self.camera_subs:
                self.camera_subs[kind] = self.create_subscription(
                    Image, topic, self._image_callback(kind), qos_profile_sensor_data)
            elif not wanted and kind in self.camera_subs:
                self.destroy_subscription(self.camera_subs.pop(kind))
                self.camera_msgs.pop(kind, None)

    def _image_callback(self, kind):
        def callback(msg):
            self.camera_msgs[kind] = msg
        return callback

    def _on_map(self, msg):
        with self.lock:
            self.map_msg = msg
            self.map_version += 1

    def _on_amcl(self, msg):
        cov = msg.pose.covariance
        p = msg.pose.pose
        with self.lock:
            self.amcl = {
                'x': p.position.x, 'y': p.position.y, 'yaw': quat_to_yaw(p.orientation),
                'std_xy': math.sqrt(max(cov[0], cov[7], 0.0)),
                'std_yaw': math.sqrt(max(cov[35], 0.0)),
            }
            self.amcl_count += 1

    def _on_odom(self, msg):
        self.last_seen['esp32'] = time.monotonic()
        self.velocity = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)

    def _on_explore(self, msg):
        self.explore_status = msg.data

    def _on_objects(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            self.objects = data
            self.objects_time = time.monotonic()

    def _on_people_cloud(self, _msg):
        self.people_cloud_time = time.monotonic()

    def people_source_alive(self):
        """Tell whether the people source of the collision monitor (2 s timeout) is live."""
        return time.monotonic() - self.people_cloud_time < 2.0

    def _on_perception_status(self, msg):
        self.perception_status = msg.data

    def _on_loc_status(self, msg):
        try:
            status = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(status, dict):
            self.loc_status = (time.monotonic(), status)

    def localization_state(self, max_age=5.0):
        """loc_keeper's latest state ('good', 'lost', ...), or None if not heard lately."""
        t, status = self.loc_status
        if status is None or time.monotonic() - t > max_age:
            return None
        return status.get('state')

    def _on_monitor_state(self, msg):
        # Published when the collision monitor's action changes.
        self.monitor_state = (msg.action_type, msg.polygon_name)

    def _on_drive_fault(self, msg):
        # motor_bridge has already stopped the motors; make sure nothing keeps
        # commanding them and tell the operator what to look at.
        if not msg.data:
            if self.drive_fault is not None:
                self.event('info', 'Ötürücü nasazlığı aradan qalxdı, robot yenidən '
                                   'hərəkət edə bilər')
            self.drive_fault = None
            return
        try:
            fault = json.loads(msg.data)
        except ValueError:
            return
        if self.drive_fault is not None and self.drive_fault.get('time') == fault.get('time'):
            return
        self.drive_fault = fault
        decision, why = self.recovery.on_fault(fault, time.monotonic())
        # The goals go either way (the board has stopped the motors); a
        # recovery keeps the mission to send it again.
        self.cancel_everything(end_mission=False)
        if decision == 'recover':
            # Where it stalled; marked once the robot has backed off (the spot
            # is under its own outline until then).
            self._bump = (self.robot_pose(), fault.get('wheel'), self.recovery.forward)
            side = {'left': 'Sol', 'right': 'Sağ'}.get(fault.get('wheel'), 'Bir')
            self.event('warn', f'{side} təkər ilişdi: robot geri çəkilib həmin yeri maneə kimi '
                               'qeyd edəcək və onu yan keçən yolla davam edəcək '
                               f'(cəhd {self.recovery.attempts}/{stall_recovery.MAX_ATTEMPTS})')
        else:
            self.recovery.end_mission()
            # The operator's message first: nothing after it may keep it from the panel.
            text = drive_fault_text(fault)
            if why == 'attempts':
                text += (f' Robot bu tapşırıqda {stall_recovery.MAX_ATTEMPTS} dəfə ilişdi: '
                         'tapşırıq dayandırıldı.')
            elif why == 'backing':
                text += ' Geri çəkilərkən də ilişdi: tapşırıq dayandırıldı.'
            self.event('error', text)
        if self.journal is not None:
            fields = {('fault_kind' if k == 'kind' else k): v
                      for k, v in fault.items() if k != 'time'}
            self.journal.write('drive_fault', recovery=decision, **fields)

    def latest_objects(self, max_age=1.5):
        with self.lock:
            if self.objects is None or time.monotonic() - self.objects_time > max_age:
                return None
            return self.objects

    def set_people_guard(self, on):
        """Turn the people zones of the collision monitor on or off (via the detector)."""
        self.people_guard_pub.publish(Bool(data=bool(on)))

    def set_destination(self, x, y):
        """Tell the detector where the robot is heading (map frame)."""
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.orientation.w = 1.0
        self.destination_pub.publish(msg)

    def clear_destination(self):
        """Tell the detector the robot is heading nowhere: nobody is exempt."""
        self.destination_pub.publish(PoseStamped())

    def odom_pose(self):
        """Robot pose in odom: smooth, for short closed-loop moves."""
        try:
            t = self.tf_buffer.lookup_transform('odom', 'base_footprint', rclpy.time.Time())
        except TransformException:
            return None
        tr = t.transform
        return {'x': tr.translation.x, 'y': tr.translation.y, 'yaw': quat_to_yaw(tr.rotation)}

    def sensors(self):
        now = time.monotonic()
        return {k: (now - t) < 1.5 for k, t in self.last_seen.items()}

    def robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        except TransformException:
            return None
        tr = t.transform
        return {'x': tr.translation.x, 'y': tr.translation.y, 'yaw': quat_to_yaw(tr.rotation)}

    # ---------------- manual driving / speed ----------------

    def drive(self, v, w):
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        if self.count_subscribers('cmd_vel_smoothed') > 0:
            self.safe_cmd_pub.publish(msg)
        else:
            self.cmd_pub.publish(msg)

    def _publish_speed_limit(self):
        msg = SpeedLimit()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.percentage = False
        msg.speed_limit = float(self.nav_speed)
        self.speed_pub.publish(msg)
        self._tune_controller()

    def _tune_controller(self):
        """
        Keep Regulated Pure Pursuit's turn regulation in step with the speed slider.

        The params file holds the value for the top speed, so a controller
        that was never tuned is careful rather than fast in turns. Retried
        every second until it takes, and again whenever the controller comes
        back (it restarts with the mode).
        """
        if not self.controller_params.services_are_ready():
            self.tuned_speed = None
            return
        speed = self.nav_speed
        if self._tuning or self.tuned_speed == speed:
            return
        self._tuning = True
        future = self.controller_params.set_parameters([Parameter(
            'FollowPath.regulated_linear_scaling_min_radius',
            value=float(robot_profile.min_turn_radius(speed)))])
        future.add_done_callback(lambda f: self._on_tuned(speed, f))

    def _on_tuned(self, speed, future):
        self._tuning = False
        try:
            results = future.result().results
        except Exception:  # noqa: B902 - service gone mid-call: retried next second
            results = []
        if results and all(r.successful for r in results):
            self.tuned_speed = speed

    # ---------------- localization ----------------

    def set_initial_pose(self, x, y, yaw, std_xy=0.3, std_yaw=0.25):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        msg.pose.covariance[0] = std_xy ** 2
        msg.pose.covariance[7] = std_xy ** 2
        msg.pose.covariance[35] = std_yaw ** 2
        self.initialpose_pub.publish(msg)

    def relocalize(self):
        """Scatter AMCL's particles over the whole map, then turn twice in place to settle."""
        if not self.global_loc.service_is_ready() or not self.spin_client.server_is_ready():
            self.event('error', 'Lokallaşma hazır deyil (naviqasiya rejimi işləyirmi?)')
            return
        self.cancel()
        self.global_loc.call_async(Empty.Request())
        self._spins_left = 2
        self._send_spin()

    def _send_spin(self):
        goal = Spin.Goal()
        goal.target_yaw = 2.0 * math.pi
        goal.time_allowance = Duration(sec=40)
        self._send(self.spin_client, goal, 'relocalize', 'Mövqe axtarılır (yerində dönür)',
                   total=2)

    # ---------------- goals ----------------

    def goal_yaw(self, x, y):
        pose = self.robot_pose()
        if pose is None:
            return 0.0
        return math.atan2(y - pose['y'], x - pose['x'])

    def goto(self, x, y, yaw, label, kind='goto', resume=False):
        """
        Drive to (x, y), facing yaw there.

        kind: 'goto', 'table', 'home' (a trip to the charging spot) or 'track'
        (a piece of a taught way: tracks_node says how it went, not this node).
        """
        goal = NavigateToPose.Goal()
        goal.pose = make_pose(x, y, yaw, self.get_clock().now().to_msg())
        sent = self._send(self.nav_client, goal, kind, label, total=1)
        if sent:
            self._mark_goal({'x': x, 'y': y, 'yaw': yaw}, label, kind, resume)
            if kind == 'track':
                self.clear_destination()   # nobody waits there: people are gone round
            else:
                self.set_destination(x, y)
            if not resume:
                self.recovery.new_mission({'type': 'goto', 'x': x, 'y': y, 'yaw': yaw,
                                           'label': label, 'kind': kind})
        return sent

    def route(self, points, loops, label, resume=False, start=0):
        """
        Drive through `points`: [(x, y, yaw or None)], and round again `loops` times.

        A missing heading means arrive facing the direction of travel.
        start: the point (from 0) the first round begins with.
        """
        stamp = self.get_clock().now().to_msg()
        pose = self.robot_pose()
        prev = (pose['x'], pose['y']) if pose else None
        poses = []
        for x, y, yaw in points:
            if yaw is None:
                yaw = math.atan2(y - prev[1], x - prev[0]) if prev and (x, y) != prev else 0.0
            poses.append(make_pose(x, y, yaw, stamp))
            prev = (x, y)
        goal = FollowWaypoints.Goal()
        goal.poses = poses
        goal.number_of_loops = int(loops)
        goal.goal_index = int(start)
        sent = self._send(self.route_client, goal, 'route', label, total=len(points))
        if sent:
            end = poses[-1].pose
            self._mark_goal({'x': end.position.x, 'y': end.position.y,
                             'yaw': 2.0 * math.atan2(end.orientation.z, end.orientation.w),
                             'route': [[round(x, 3), round(y, 3)] for x, y, _ in points]},
                            label, 'route', resume)
            self.route_points = [(x, y) for x, y, _ in points]
            with self.lock:
                self.nav['current'] = int(start)
            self.set_destination(*self.route_points[start])
            if not resume:
                self.recovery.new_mission({'type': 'route', 'points': list(points),
                                           'loops': int(loops), 'label': label})
        return sent

    def _mark_goal(self, goal, label, kind, resume):
        """Put the goal on the map; a new mission also clears the last result."""
        with self.lock:
            if not resume:
                self.goal_id += 1
            goal = {k: round(v, 3) if isinstance(v, float) else v for k, v in goal.items()}
            self.nav['goal'] = dict(goal, id=self.goal_id, label=label, kind=kind)
            self.last_goal = None

    def _finish_goal(self, status, missed=()):
        """Record how close the robot ended to the goal; return the text for the log."""
        with self.lock:
            goal = self.nav.get('goal')
        if not goal:
            return ''
        report = arrival_report(goal, self.robot_pose(), status)
        if missed:
            report['missed'] = list(missed)   # route points (from 1) given up on
        with self.lock:
            self.last_goal = report
        return arrival_text(report)

    def _send(self, client, goal, kind, label, total):
        if not client.server_is_ready():
            self.event('error', 'Naviqasiya hazır deyil')
            return False
        if kind != 'relocalize' or self._spins_left == 2:
            self._drop_goal()
        self.goal_seq += 1
        seq = self.goal_seq
        with self.lock:
            self.nav = {'active': True, 'kind': kind, 'text': label, 'current': 0,
                        'total': total, 'remaining': None}

        def send():
            future = client.send_goal_async(
                goal, feedback_callback=lambda fb: self._on_feedback(seq, kind, fb))
            future.add_done_callback(lambda f: self._on_goal_response(seq, f))

        if self._borders_in_the_way(kind):
            with self.lock:
                self._held = (seq, send, time.monotonic() + 5.0)
        else:
            send()
        return True

    def _borders_in_the_way(self, kind):
        """Whether the planner still has borders this goal is not meant for (rover_tracks)."""
        borders = (self.latest_tracks() or {}).get('borders')
        return borders == 'going' or (borders == 'up' and kind in ('goto', 'table', 'home',
                                                                   'route'))

    def _send_held(self):
        """
        Send the goal that waited for a taught way's borders to be taken away.

        Planned at once, its way was looked for between them: none, for a place outside.
        """
        held = self._held
        if held is None:
            return
        seq, send, until = held
        current = seq == self.goal_seq
        if current and self._borders_in_the_way(self.nav['kind']) and time.monotonic() < until:
            return
        with self.lock:
            if self._held is not held:
                return
            self._held = None
        if current:
            send()

    def _on_goal_response(self, seq, future):
        handle = future.result()
        if seq != self.goal_seq:
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()
            return
        if handle is None or not handle.accepted:
            with self.lock:
                self.nav['active'] = False
            self.event('error', 'Hədəf qəbul edilmədi')
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f: self._on_result(seq, f))

    def _on_feedback(self, seq, kind, fb):
        if seq != self.goal_seq:
            return
        next_point = None
        with self.lock:
            if kind in ('goto', 'home', 'table', 'track'):
                self.nav['remaining'] = round(fb.feedback.distance_remaining, 2)
            elif kind == 'route':
                current = fb.feedback.current_waypoint
                if current != self.nav['current'] and current < len(self.route_points):
                    next_point = self.route_points[current]
                if current < self.nav['current'] and self.recovery.mission is not None:
                    # Round again: one round less to drive after a stall.
                    m = self.recovery.mission
                    m['loops'] = max(0, m['loops'] - 1)
                self.nav['current'] = current
        if next_point is not None:
            self.set_destination(*next_point)

    def _on_result(self, seq, future):
        if seq != self.goal_seq:
            return
        wrapped = future.result()
        status, result = wrapped.status, wrapped.result
        self.goal_handle = None
        with self.lock:
            kind, label = self.nav['kind'], self.nav['text']
            self.nav['active'] = False
        # A table reached hands over to the camera-guided approach, which still
        # needs the customers there left out; it clears the destination itself.
        if not (kind == 'table' and status == SUCCEEDED and self.on_table_arrived is not None):
            self.clear_destination()

        if kind == 'relocalize':
            self._spins_left -= 1
            if status == SUCCEEDED and self._spins_left > 0:
                self._send_spin()
                with self.lock:
                    self.nav['current'] = 1
            elif status == SUCCEEDED:
                self.event('info', 'Mövqe axtarışı bitdi')
            elif status != CANCELED:
                self.event('error', 'Yerində dönmək mümkün olmadı (yaxında maneə var?)')
            return

        mission = kind in ('goto', 'table', 'home', 'route', 'track')
        if mission and status not in (SUCCEEDED, CANCELED) and \
                self.recovery.on_abort(time.monotonic()):
            self.event('warn', f'{label}: naviqasiya yol tapa bilmədi, xəritə qatları '
                               'təmizlənir və bir də cəhd edilir')
            self._clear_costmaps()
            return
        if mission and not self.recovery.busy():
            self.recovery.end_mission()
        # A route "succeeds" even with points given up on: then it was not driven.
        missed = ([m.index + 1 for m in getattr(result, 'missed_waypoints', [])]
                  if status == SUCCEEDED else [])
        how = ''
        if mission:
            outcome = {SUCCEEDED: 'failed' if missed else 'reached',
                       CANCELED: 'canceled'}.get(status, 'failed')
            how = self._finish_goal(outcome, missed)
        if kind == 'track':
            return
        if status == SUCCEEDED:
            if missed:
                self.event('warn', f'{label}: bu nöqtələrə çatmaq olmadı: {missed}{how}')
            elif kind == 'home':
                self.event('info', 'Robot evə çatdı' + how)
            elif kind == 'table' and self.on_table_arrived is not None:
                self.on_table_arrived(label)
            else:
                self.event('info', f'Çatdı: {label}{how}')
        elif status == CANCELED:
            self.event('info', f'Ləğv edildi: {label}')
        else:
            why = self.why_unreachable(self.last_goal) if how else ''
            self.event('error', f'Çatmaq mümkün olmadı: {label}{how}{why}')

    def _drop_goal(self):
        self.goal_seq += 1
        handle, self.goal_handle = self.goal_handle, None
        if handle is not None:
            handle.cancel_goal_async()

    def cancel(self, end_mission=True):
        """Cancel the goal this node sent; the robot heads nowhere."""
        with self.lock:
            # During a stall recovery the goal is down but the mission is on.
            stopped = (self.nav['active'] or self.recovery.busy()) and self.nav.get('goal')
        if end_mission:
            self.recovery.end_mission()
            if stopped:
                self._finish_goal('canceled')
        self._spins_left = 0
        self._drop_goal()
        with self.lock:
            self.nav['active'] = False
        self.clear_destination()

    def cancel_everything(self, end_mission=True):
        """Cancel every navigation goal, whoever sent it."""
        self.cancel(end_mission)
        for client in self.cancel_all_clients:
            if client.service_is_ready():
                # Zero goal id and zero stamp: "all goals" in the action protocol.
                client.call_async(CancelGoal.Request())

    def nav_active(self):
        with self.lock:
            return self.nav['active'] or self.recovery.busy()

    # ---------------- a stalled wheel on a mission ----------------

    def _on_map_changes(self, msg):
        try:
            self.map_changes = json.loads(msg.data)
        except ValueError:
            pass

    def _on_nearest(self, msg):
        try:
            self.nearest = (time.monotonic(), json.loads(msg.data))
        except ValueError:
            pass

    def _on_guard(self, msg):
        try:
            self.guard = (time.monotonic(), json.loads(msg.data))
        except ValueError:
            pass

    def _on_orders(self, msg):
        try:
            self.orders = (time.monotonic(), json.loads(msg.data))
        except ValueError:
            pass

    def _on_order_event(self, msg):
        try:
            event = json.loads(msg.data)
            self.event(event['level'], event['text'])
        except (ValueError, KeyError, TypeError):
            pass

    def latest_orders(self, max_age=4.0):
        """Get orders_node's last report (it sends one every second), or None: it is gone."""
        at, report = self.orders
        return report if time.monotonic() - at < max_age else None

    def order_command(self, cmd, **args):
        msg = String()
        msg.data = json.dumps({'cmd': cmd, **args}, ensure_ascii=False)
        self.orders_pub.publish(msg)

    def _on_tracks(self, msg):
        try:
            self.tracks = (time.monotonic(), json.loads(msg.data))
        except ValueError:
            pass

    def latest_tracks(self, max_age=4.0):
        """Get tracks_node's last report (it sends one every second), or None: it is gone."""
        at, report = self.tracks
        return report if time.monotonic() - at < max_age else None

    def track_command(self, cmd, **args):
        msg = String()
        msg.data = json.dumps({'cmd': cmd, **args}, ensure_ascii=False)
        self.tracks_pub.publish(msg)

    def _on_points(self, msg):
        try:
            self.points = (time.monotonic(), json.loads(msg.data))
        except ValueError:
            pass

    def latest_points(self, max_age=4.0):
        """Get the points put down by driving (rover_tracks), or None if not heard lately."""
        at, report = self.points
        return report if time.monotonic() - at < max_age else None

    def point_command(self, cmd, **args):
        msg = String()
        msg.data = json.dumps({'cmd': cmd, **args}, ensure_ascii=False)
        self.points_pub.publish(msg)

    def _on_reversed(self, msg):
        self.drive_reversed = bool(msg.data)

    def _on_plan(self, msg):
        if not msg.poses:
            return
        corners = traverse_corners([(p.pose.position.x, p.pose.position.y) for p in msg.poses])
        end = corners[-1]
        with self.lock:
            last = self.traverse
            # The same goal (a route's next leg is a goal of its own): drawn again.
            same = last is not None and math.hypot(end[0] - last['end'][0],
                                                   end[1] - last['end'][1]) < 0.05
            self.traverse = {
                'points': [[round(x, 3), round(y, 3)] for x, y in corners],
                'length': round(path_length(corners), 2),
                'redrawn': last['redrawn'] + 1 if same else 0,
                'end': end, 'at': time.time()}
            traverse = dict(self.traverse)
        if self.journal is not None:
            self.journal.write('event', what='traverse', legs=len(corners) - 1,
                               length=traverse['length'], redrawn=traverse['redrawn'],
                               corners=traverse['points'])

    def _on_plan_straight(self, msg):
        if not msg.poses:
            return
        corners = traverse_corners([(p.pose.position.x, p.pose.position.y) for p in msg.poses])
        with self.lock:
            last = self.traverse
            end = corners[-1]
            if last is None or math.hypot(end[0] - last['end'][0], end[1] - last['end'][1]) > 0.05:
                return   # not the traverse just drawn
            last['points'] = [[round(x, 3), round(y, 3)] for x, y in corners]
            last['length'] = round(path_length(corners), 2)
            straight = dict(last)
        if self.journal is not None:
            self.journal.write('event', what='traverse_straight', legs=len(corners) - 1,
                               length=straight['length'], corners=straight['points'])

    def latest_guard(self, max_age=2.0):
        """Return motion_guard's last report while fresh (it sends one a second), else None."""
        t, data = self.guard
        return data if time.monotonic() - t < max_age else None

    def set_operator_stop(self, held):
        self.operator_stop_pub.publish(Bool(data=bool(held)))

    def latest_nearest(self, max_age=1.5):
        """Return the obstacle monitor's last report while it is fresh, else None."""
        t, data = self.nearest
        return data if time.monotonic() - t < max_age else None

    def _clear_costmaps(self):
        """Wipe what the sensors marked in both costmaps (learned obstacles stay)."""
        for client in self.clear_costmap_clients:
            if client.service_is_ready():
                client.call_async(ClearEntireCostmap.Request())

    def clear_map_changes(self, what='clear'):
        """Forget learned obstacles and bumps: 'clear', 'clear_learned', 'clear_bumps'."""
        self.map_changes_cmd_pub.publish(String(data=what))

    def _mark_bump(self, backed_off):
        """
        Tell the map updater where the stalled wheel ran into something.

        backed_off: the spot where it stalled, now clear of the robot; else
        just beyond the outline in front of that wheel, from where it is now.
        """
        pose, wheel, forward = self._bump or (None, None, True)
        self._bump = None
        if not backed_off:
            pose = self.robot_pose()
        if pose is None or wheel not in ('left', 'right'):
            return
        d = robot_profile.derive(robot_profile.load())
        track = 2.0 * max(abs(w['y']) for w in d['wheels'])
        ahead = None
        if not backed_off:
            edge = max(x for x, _ in d['footprint']) if forward else \
                -min(x for x, _ in d['footprint'])
            ahead = edge + BUMP_RADIUS_M + 0.02
        x, y = stall_recovery.bump_point(pose, wheel, forward, track, d['wheel_radius'], ahead)
        msg = PointStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.point.x, msg.point.y = float(x), float(y)
        self.bump_pub.publish(msg)

    def recovery_tick(self):
        """Advance a running recovery (the web server calls this every 0.2 s)."""
        if not self.recovery.busy():
            return
        result = self._backoff_pending if self.recovery.state == 'backing' else None
        action = self.recovery.step(time.monotonic(), self.drive_fault is not None, result)
        if action == 'backoff':
            self._start_backoff(self.recovery.forward)
        elif action == 'backed_off':
            self._mark_bump(backed_off=True)
        elif action == 'resume':
            self._resume_mission()
        elif action == 'fault_stays':
            self.event('error', 'Ötürücü nasazlığı aradan qalxmadı: tapşırıq dayandırıldı.')
        elif action == 'no_room':
            self._mark_bump(backed_off=False)
            self.event('warn', 'Arxada geri çəkilməyə yer yoxdur: robot olduğu yerdən '
                               'ilişdiyi yeri yan keçərək davam edəcək')
        elif action == 'backoff_failed':
            self.event('error', 'Robot geri çəkilməni bitirə bilmədi: tapşırıq dayandırıldı. '
                                'Robotu əllə azad edib tapşırığı yenidən verin.')

    def _start_backoff(self, forward):
        """Back off the way the robot came: backward after a stall going forward."""
        client = self.backup_client if forward else self.drive_on_heading_client
        goal = (BackUp if forward else DriveOnHeading).Goal()
        goal.target.x = stall_recovery.BACKOFF_M
        goal.speed = stall_recovery.BACKOFF_SPEED
        goal.time_allowance = Duration(sec=int(stall_recovery.BACKOFF_TIMEOUT_S) - 2)
        self._backoff_pending = None
        if not client.server_is_ready():
            self._backoff_pending = 'failed'
            return

        def done(future):
            handle = future.result()
            if handle is None or not handle.accepted:
                self._backoff_pending = 'failed'
                return
            handle.get_result_async().add_done_callback(
                lambda f: setattr(self, '_backoff_pending',
                                  'ok' if f.result().status == SUCCEEDED else 'failed'))

        client.send_goal_async(goal).add_done_callback(done)

    def _resume_mission(self, note='ilişdiyi yer yan keçilir'):
        mission = self.recovery.mission
        if mission is None:
            return
        reasons = self.recovery_blockers() if self.recovery_blockers is not None else []
        if reasons:
            self.recovery.end_mission()
            self.event('error', 'Maneədən sonra davam etmək olmur: ' + '; '.join(reasons) + '.')
            return
        self.event('info', f"Davam edir: {mission['label']} ({note})")
        if mission['type'] == 'goto':
            self.goto(mission['x'], mission['y'], mission['yaw'], mission['label'],
                      kind=mission['kind'], resume=True)
        else:
            with self.lock:
                done = self.nav.get('current', 0) if self.nav.get('kind') == 'route' else 0
            # From the point it was heading for, with the rounds still to drive.
            points = mission['points']
            self.route(points, mission['loops'], mission['label'], resume=True,
                       start=min(done, len(points) - 1))
