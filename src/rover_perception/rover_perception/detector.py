"""
Object recognition: people, chairs and tables from the RealSense camera.

YOLO, pretrained on COCO (these classes need no training), runs on the colour
image: on the NVIDIA card when there is one, else on OpenVINO (Intel's runtime,
its own copy of the model exported on first use; no torch in memory), else on
PyTorch on the CPU (parameter backend). The depth image gives each object a 3D
position; a small tracker keeps ids stable and positions smooth in the odom frame.

Publishes
  /perception/objects       std_msgs/String, JSON for the web panel. Per
                            object: 'dist' (m to its near side) and, when
                            known, 'base' / 'map': the near side's (x, y) in
                            base_footprint / map.
  /perception/people_cloud  sensor_msgs/PointCloud2 in odom: each person seen
                            within person_max_age as a ring of points, for
                            Nav2's collision monitor (slow down near people,
                            wait for them to pass). Sent at a fixed rate even
                            when empty or when the camera or model is missing:
                            the collision monitor stops the robot when one of
                            its sources goes silent.
  /perception/people_obstacles  PointCloud2 in base_footprint: each person as
                            a filled disk (social_radius, 0.35 m), for the people layer
                            of both costmaps: the planner routes around people
                            with that much room instead of the robot stopping
                            for them. A person who walks out of the camera's
                            view (the robot passing them) is remembered for
                            memory_age; one in view but no longer seen is gone.
  /perception/people_clearing   PointCloud2 in base_footprint: a dense ring at
                            clearing_reach, a clearing-only source that wipes
                            the people layer around the robot before each
                            update, so people who left leave no marks behind.
  /perception/status        std_msgs/String (latched)
Listens to
  /perception/destination   geometry_msgs/PoseStamped (latched), from the web
                            server: where the robot is heading. People close
                            to it (customers at the destination table) are
                            left out of the cloud, or the robot could never
                            arrive. An empty frame_id means no destination.
  /perception/people_guard  std_msgs/Bool (latched); false = always empty cloud
"""
import json
import os
import threading
import time

from geometry_msgs.msg import PoseStamped
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rover_perception.geometry import (clearing_ring, depth_points, in_view, locate,
                                       person_disks, person_rings, project, quat_to_matrix,
                                       scale_intrinsics, transform)
from rover_perception.tracker import Tracker
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

# COCO class ids the robot cares about.
CLASSES = {0: 'person', 56: 'chair', 57: 'sofa', 60: 'table'}

# ultralytics pip-installs what it misses (openvino, ...) unless told not to:
# the robot's Python packages change only through tools/python_env/robot_pip.sh.
os.environ.setdefault('YOLO_AUTOINSTALL', 'false')
# torch's OpenMP threads spin for a while after every operation unless told to
# sleep: on 2026-12-22 the detector took 2.3 cores at 3 Hz on the CPU, half of
# it spinning.
os.environ.setdefault('OMP_WAIT_POLICY', 'PASSIVE')


def choose_backend(requested, cuda, ov_devices, ov_device='auto'):
    """
    Where YOLO runs: (kind, predict device, status).

    requested   auto: the NVIDIA card (CUDA), else OpenVINO, else PyTorch on
                the CPU; openvino: OpenVINO even with an NVIDIA card; torch:
                PyTorch only (the card, else the CPU).
    cuda        an NVIDIA card is usable
    ov_devices  OpenVINO's devices (['CPU', 'GPU', ...]); None: not installed
    ov_device   auto: the Intel graphics when OpenVINO sees it, else the CPU;
                cpu; gpu (the CPU when there is no Intel graphics)

    On the CPU OpenVINO finds the same people with less load, not sooner: at
    3 Hz on four 3.4 GHz cores (2026-12-22) 62 % of a core and 209 MB against
    90 % and 644 MB for PyTorch, both about 100 ms a frame (OpenVINO on its two
    threads; on all four 50 ms, for more CPU).
    """
    if cuda and requested in ('auto', 'torch'):
        return 'torch', 0, 'ok'
    if ov_devices is not None and requested in ('auto', 'openvino'):
        gpu = any(d == 'GPU' or d.startswith('GPU.') for d in ov_devices)
        if gpu and ov_device in ('auto', 'gpu'):
            return 'openvino', 'intel:gpu', 'ok (OpenVINO GPU)'
        return 'openvino', 'intel:cpu', 'ok (OpenVINO CPU)'
    if cuda:
        return 'torch', 0, 'ok'
    return 'torch', 'cpu', 'ok (CPU)'


def openvino_model_stale(model_dir, pt_path, imgsz):
    """Tell whether model_dir has to be exported (again) from pt_path for this image size."""
    import yaml
    xml = os.path.join(model_dir, os.path.basename(os.path.splitext(pt_path)[0]) + '.xml')
    meta = os.path.join(model_dir, 'metadata.yaml')
    if not (os.path.exists(xml) and os.path.exists(meta)):
        return True
    try:
        with open(meta) as f:
            size = list((yaml.safe_load(f) or {}).get('imgsz') or [])
    except (OSError, yaml.YAMLError):
        return True
    # A new .pt (another model) or another camera size: export again.
    return size != list(imgsz) or os.path.getmtime(pt_path) > os.path.getmtime(xml)


def export_openvino(pt_path, model_dir, imgsz):
    """
    Export the YOLO model pt_path as the OpenVINO model folder model_dir.

    Sized for the camera image (rows, cols): no letterbox bars to compute.
    Made in a temporary folder next to it first, so a robot switched off
    mid-export leaves no half model behind.
    """
    import shutil
    import tempfile
    from ultralytics import YOLO
    model_dir = os.path.abspath(model_dir)
    parent = os.path.dirname(model_dir)
    os.makedirs(parent, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=parent, prefix='.openvino-export-') as tmp:
        pt = os.path.join(tmp, os.path.basename(pt_path))
        shutil.copy2(pt_path, pt)
        made = str(YOLO(pt).export(format='openvino', imgsz=[int(v) for v in imgsz])).rstrip('/')
        if os.path.exists(model_dir):
            shutil.rmtree(model_dir)
        os.replace(made, model_dir)
    return model_dir


def export_openvino_in_child(pt_path, model_dir, imgsz):
    """export_openvino in a process of its own: torch, needed only for it, then leaves memory."""
    import subprocess
    import sys
    code = ('import sys; from rover_perception.detector import export_openvino; '
            'export_openvino(sys.argv[1], sys.argv[2], [int(v) for v in sys.argv[3:]])')
    done = subprocess.run([sys.executable, '-c', code, pt_path, model_dir, *map(str, imgsz)],
                          capture_output=True, text=True, timeout=600)
    if done.returncode != 0:
        raise RuntimeError(f'export failed: {done.stderr.strip()[-300:]}')


def nvidia_present():
    """Tell whether an NVIDIA card may be usable: only then is torch imported to ask for CUDA."""
    if os.environ.get('CUDA_VISIBLE_DEVICES') in ('', '-1'):   # every card hidden
        return False
    return os.path.exists('/proc/driver/nvidia/version')


def letterbox(img, rows, cols):
    """
    Fit img into rows x cols keeping its shape, with grey bars as YOLO was trained.

    Returns (image, gain, (pad_x, pad_y)): a model pixel is image pixel * gain + pad.
    """
    import cv2
    h, w = img.shape[:2]
    gain = min(rows / h, cols / w)
    nh, nw = round(h * gain), round(w * gain)
    px, py = (cols - nw) // 2, (rows - nh) // 2
    if (nh, nw) != (h, w):
        img = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
    if (nh, nw) == (rows, cols):
        return img, gain, (px, py)
    out = np.full((rows, cols, 3), 114, dtype=np.uint8)
    out[py:py + nh, px:px + nw] = img
    return out, gain, (px, py)


class OpenVinoYolo:
    """
    The exported YOLO on OpenVINO, without torch (160 MB of memory against 600).

    Its raw output is, per anchor, (cx, cy, w, h) and 80 class scores. As in
    ultralytics: an anchor's class is its best one, kept when that is one of
    the classes asked for and scores at least conf, then non-maximum
    suppression per class at IoU 0.7.
    """

    def __init__(self, model_dir, device='CPU', threads=2):
        import openvino as ov
        import yaml
        xml = next(f for f in sorted(os.listdir(model_dir)) if f.endswith('.xml'))
        with open(os.path.join(model_dir, 'metadata.yaml')) as f:
            self.rows, self.cols = [int(v) for v in yaml.safe_load(f)['imgsz']]
        config = {'PERFORMANCE_HINT': 'LATENCY'}
        if device == 'CPU' and threads > 0:
            # Otherwise it takes every core, and its threads spin between frames
            # (2026-12-22, 3 Hz: 80 % of a core with all, 25 % with two).
            config['INFERENCE_NUM_THREADS'] = int(threads)
        self.model = ov.Core().compile_model(os.path.join(model_dir, xml), device, config)
        self.request = self.model.create_infer_request()

    def detect(self, bgr, conf, classes, iou=0.7):
        """Find objects in a BGR image: (boxes xyxy in its pixels, class ids, scores)."""
        import cv2
        img, gain, (px, py) = letterbox(bgr, self.rows, self.cols)
        x = np.ascontiguousarray(img[:, :, ::-1].transpose(2, 0, 1)[None], dtype=np.float32)
        x /= 255.0
        out = self.request.infer({0: x})[self.model.output(0)][0].T
        best = out[:, 4:].argmax(1)
        score = out[np.arange(len(out)), 4 + best]
        keep = (score >= conf) & np.isin(best, list(classes))
        box, cls, score = out[keep, :4], best[keep], score[keep]
        if not len(score):
            return np.zeros((0, 4)), np.zeros(0, dtype=int), np.zeros(0)
        corner = box[:, :2] - box[:, 2:] / 2
        idx = np.array(cv2.dnn.NMSBoxesBatched(np.c_[corner, box[:, 2:]].tolist(), score.tolist(),
                                               cls.tolist(), conf, iou), dtype=int).reshape(-1)
        xyxy = np.c_[corner, corner + box[:, 2:]][idx]
        xyxy[:, [0, 2]] = ((xyxy[:, [0, 2]] - px) / gain).clip(0, bgr.shape[1])
        xyxy[:, [1, 3]] = ((xyxy[:, [1, 3]] - py) / gain).clip(0, bgr.shape[0])
        return xyxy, cls[idx].astype(int), score[idx]


class TorchYolo:
    """YOLO through ultralytics on PyTorch: the NVIDIA card (device 0) or the CPU."""

    def __init__(self, model_path, device):
        from ultralytics import YOLO
        self.model, self.device = YOLO(model_path), device

    def detect(self, bgr, conf, classes):
        """Find objects in a BGR image: (boxes xyxy in its pixels, class ids, scores)."""
        boxes = self.model.predict(bgr, device=self.device, conf=conf, classes=list(classes),
                                   imgsz=640, verbose=False)[0].boxes
        return (boxes.xyxy.cpu().numpy(), boxes.cls.cpu().numpy().astype(int),
                boxes.conf.cpu().numpy())


LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
RING_POINTS = 12
RING_HEIGHT = 0.5  # m; inside the collision monitor's people source height range


def image_to_bgr(msg):
    """Turn a colour Image message into an HxWx3 BGR array."""
    channels = 4 if msg.encoding in ('rgba8', 'bgra8') else 3
    data = np.frombuffer(msg.data, dtype=np.uint8)
    img = data.reshape(msg.height, msg.step)[:, :msg.width * channels]
    img = img.reshape(msg.height, msg.width, channels)[:, :, :3]
    if msg.encoding.startswith('rgb'):
        img = img[:, :, ::-1]  # the model takes OpenCV-style BGR
    return np.ascontiguousarray(img)


def depth_to_metres(msg):
    """Turn a depth Image message (16UC1 mm or 32FC1 m) into an HxW float32 array in metres."""
    if msg.encoding in ('16UC1', 'mono16'):
        raw = np.frombuffer(msg.data, dtype='>u2' if msg.is_bigendian else '<u2')
        return raw.reshape(msg.height, msg.step // 2)[:, :msg.width].astype(np.float32) / 1000.0
    if msg.encoding == '32FC1':
        raw = np.frombuffer(msg.data, dtype='>f4' if msg.is_bigendian else '<f4')
        depth = raw.reshape(msg.height, msg.step // 4)[:, :msg.width].astype(np.float32)
        return np.nan_to_num(depth, nan=0.0, posinf=0.0, neginf=0.0)
    raise ValueError(f'unsupported depth encoding {msg.encoding}')


def make_cloud(points, frame, stamp):
    """Build an x, y, z float32 PointCloud2 from Nx3 points."""
    points = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    msg = PointCloud2()
    msg.header.frame_id = frame
    msg.header.stamp = stamp
    msg.height = 1
    msg.width = len(points)
    msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                  for i, n in enumerate('xyz')]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * len(points)
    msg.is_dense = True
    msg.data = points.tobytes()
    return msg


class Detector(Node):
    """Runs YOLO on the camera and publishes objects, people and status."""

    def __init__(self):
        super().__init__('object_detector')
        self.declare_parameter('model_path', '~/.rover/models/yolo11n.pt')
        # Where YOLO runs (choose_backend): auto | openvino | torch. OpenVINO
        # uses its own copy of the model, exported from model_path on first
        # use for the camera's image size (rows, cols).
        self.declare_parameter('backend', 'auto')
        self.declare_parameter('openvino_model', '~/.rover/models/yolo11n_openvino_model')
        self.declare_parameter('openvino_device', 'auto')
        self.declare_parameter('openvino_imgsz', [480, 640])
        # OpenVINO threads on the CPU (0: as many as it likes, and they spin).
        self.declare_parameter('openvino_threads', 2)
        self.declare_parameter('rate_hz', 8.0)
        # Recognition on the CPU shares it with navigation: at most this often.
        self.declare_parameter('cpu_rate_hz', 3.0)
        self.declare_parameter('confidence', 0.45)
        self.declare_parameter('person_radius', 0.3)
        self.declare_parameter('person_max_age', 1.0)
        self.declare_parameter('goal_exclusion_radius', 1.2)
        # A destination nobody renewed for this long is ignored (e.g. the web
        # server died mid-trip): better a robot that waits than one that
        # ignores people.
        self.declare_parameter('destination_max_age', 300.0)
        self.declare_parameter('cloud_rate_hz', 10.0)
        # Room the planner keeps around a person (from their middle), how long
        # someone out of the camera's view is remembered, and how far the
        # people layer is wiped each update.
        # 0.35 m: body plus a little; the costmap inflation adds the rest.
        self.declare_parameter('social_radius', 0.35)
        self.declare_parameter('memory_age', 3.0)
        self.declare_parameter('clearing_reach', 6.0)
        self.declare_parameter('color_topic', '/camera/camera/color/image_raw')
        self.declare_parameter('depth_topic', '/camera/camera/depth/image_rect_raw')

        p = self.get_parameter
        self.model_path = os.path.expanduser(p('model_path').value)
        self.backend = p('backend').value
        self.ov_model = os.path.expanduser(p('openvino_model').value)
        self.ov_device = p('openvino_device').value
        self.ov_imgsz = [int(v) for v in p('openvino_imgsz').value]
        self.ov_threads = p('openvino_threads').value
        self.cpu_rate = p('cpu_rate_hz').value
        self.backend_status = 'ok'
        self.rate = p('rate_hz').value
        self.conf = p('confidence').value
        self.person_radius = p('person_radius').value
        self.person_max_age = p('person_max_age').value
        self.goal_exclusion = p('goal_exclusion_radius').value
        self.destination_max_age = p('destination_max_age').value
        self.social_radius = p('social_radius').value
        self.memory_age = max(p('memory_age').value, self.person_max_age)
        self.clearing = clearing_ring(p('clearing_reach').value, 0.05, RING_HEIGHT)
        color_topic = p('color_topic').value
        depth_topic = p('depth_topic').value

        self.lock = threading.Lock()
        self.color = None
        self.color_seq = 0
        self.color_time = 0.0
        self.depth = None
        self.depth_time = 0.0
        self.info = {}           # 'color' | 'depth' -> (K, width, height) from camera_info
        self.people = []         # [(x, y, seen)] in odom; seen: monotonic time
        self.destination = None  # (PoseStamped, monotonic time received)
        self.guard = True
        self.status = ''
        self.view = None         # (colour frame, K, width, height) of the last processed image

        self.create_subscription(Image, color_topic, self._on_color, qos_profile_sensor_data)
        self.create_subscription(Image, depth_topic, self._on_depth, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, color_topic.rsplit('/', 1)[0] + '/camera_info',
                                 self._info_callback('color'), qos_profile_sensor_data)
        self.create_subscription(CameraInfo, depth_topic.rsplit('/', 1)[0] + '/camera_info',
                                 self._info_callback('depth'), qos_profile_sensor_data)
        self.create_subscription(PoseStamped, 'perception/destination', self._on_destination,
                                 LATCHED)
        self.create_subscription(Bool, 'perception/people_guard', self._on_guard, LATCHED)

        self.objects_pub = self.create_publisher(String, 'perception/objects', 10)
        self.cloud_pub = self.create_publisher(PointCloud2, 'perception/people_cloud', 10)
        self.obstacles_pub = self.create_publisher(PointCloud2, 'perception/people_obstacles', 10)
        self.clearing_pub = self.create_publisher(PointCloud2, 'perception/people_clearing', 10)
        self.status_pub = self.create_publisher(String, 'perception/status', LATCHED)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        # Tracks live as long as the costmaps may remember a person.
        self.tracker = Tracker(match_radius=0.6, max_age=self.memory_age)

        self.create_timer(1.0 / p('cloud_rate_hz').value, self._publish_cloud)
        self._set_status('loading')
        threading.Thread(target=self._run, daemon=True).start()

    # ---------------- inputs ----------------

    def _on_color(self, msg):
        with self.lock:
            self.color = msg
            self.color_seq += 1
            self.color_time = time.monotonic()

    def _on_depth(self, msg):
        with self.lock:
            self.depth = msg
            self.depth_time = time.monotonic()

    def _info_callback(self, kind):
        def callback(msg):
            self.info[kind] = (list(msg.k), msg.width, msg.height)
        return callback

    def _on_destination(self, msg):
        self.destination = (msg, time.monotonic()) if msg.header.frame_id else None

    def _on_guard(self, msg):
        self.guard = msg.data

    def _set_status(self, text):
        if text != self.status:
            self.status = text
            self.status_pub.publish(String(data=text))
            self.get_logger().info(f'status: {text}')

    def _intrinsics(self, kind, width, height):
        """K for an image of this size, or None before camera_info arrives."""
        info = self.info.get(kind)
        if info is None:
            return None
        k, info_width, info_height = info
        return scale_intrinsics(k, (info_width, info_height), (width, height))

    def _tf(self, target, source, stamp=None):
        """
        Get (rotation, translation) taking points from `source` into `target`, or None.

        At `stamp` (the image's time) when given and available, so motion
        between taking the picture and processing it doesn't shift positions;
        otherwise the latest transform.
        """
        times = [rclpy.time.Time()]
        if stamp is not None:
            times.insert(0, rclpy.time.Time.from_msg(stamp))
        for when in times:
            try:
                t = self.tf_buffer.lookup_transform(target, source, when)
            except TransformException:
                continue
            q, tr = t.transform.rotation, t.transform.translation
            return quat_to_matrix(q.x, q.y, q.z, q.w), np.array([tr.x, tr.y, tr.z])
        return None

    # ---------------- recognition ----------------

    def _load_model(self):
        """Get the YOLO to run (choose_backend) and its device, or (None, None) and a status."""
        if not os.path.exists(self.model_path):
            self._set_status(f'error: model file missing ({self.model_path})')
            return None, None
        cuda = False
        if nvidia_present():
            try:
                import torch
                cuda = torch.cuda.is_available()
            except Exception:  # noqa: B902 - no usable torch: no CUDA
                cuda = False
        try:
            import openvino
            ov_devices = openvino.Core().available_devices
        except Exception:  # noqa: B902 - not installed or broken: no OpenVINO
            ov_devices = None
        kind, device, status = choose_backend(self.backend, cuda, ov_devices, self.ov_device)
        yolo = None
        blank = np.zeros((480, 640, 3), dtype=np.uint8)
        if kind == 'openvino':
            try:
                if openvino_model_stale(self.ov_model, self.model_path, self.ov_imgsz):
                    self._set_status('loading')
                    self.get_logger().info(f'exporting the model for OpenVINO ({self.ov_model})')
                    export_openvino_in_child(self.model_path, self.ov_model, self.ov_imgsz)
                try:
                    yolo = OpenVinoYolo(self.ov_model, 'GPU' if device == 'intel:gpu' else 'CPU',
                                        self.ov_threads)
                    yolo.detect(blank, self.conf, CLASSES)
                except Exception as exc:  # noqa: B902 - the Intel graphics failed: its CPU
                    if device != 'intel:gpu':
                        raise
                    self.get_logger().warning(f'OpenVINO on the Intel graphics failed: {exc}')
                    device, status = 'intel:cpu', 'ok (OpenVINO CPU)'
                    yolo = OpenVinoYolo(self.ov_model, 'CPU', self.ov_threads)
                    yolo.detect(blank, self.conf, CLASSES)
            except Exception as exc:  # noqa: B902 - fall back to PyTorch, say why
                self.get_logger().warning(f'OpenVINO failed, using PyTorch: {exc}')
                yolo = None
                device, status = (0, 'ok') if cuda else ('cpu', 'ok (CPU)')
        if yolo is None:
            try:
                yolo = TorchYolo(self.model_path, device)
                yolo.detect(blank, self.conf, CLASSES)
            except Exception as exc:  # noqa: B902 - no model: the status says why
                self._set_status(f'error: model failed to load ({exc})')
                return None, None
        if device in ('cpu', 'intel:cpu'):
            self.rate = min(self.rate, self.cpu_rate)
        self.backend_status = status
        self.get_logger().info(f'recognition: {status}, at most {self.rate:g} Hz')
        return yolo, device

    def _run(self):
        model, device = self._load_model()
        if model is None:
            return  # status says why; the empty people cloud keeps going
        self._set_status(self.backend_status)
        last_seq = -1
        while rclpy.ok():
            started = time.monotonic()
            with self.lock:
                color, seq, color_time = self.color, self.color_seq, self.color_time
                depth = self.depth if started - self.depth_time < 0.5 else None
            if color is None or started - color_time > 2.0:
                # People not seen again drop out of the cloud by themselves
                # (person_max_age): no stale person keeps the robot waiting.
                self._set_status('no camera')
                time.sleep(0.2)
                continue
            if seq == last_seq:
                time.sleep(0.01)
                continue
            last_seq = seq
            try:
                self._process(model, device, color, depth)
                self._set_status(self.backend_status)
            except Exception as exc:  # noqa: B902 - keep running, report it
                self._set_status(f'error: {exc}')
                self.get_logger().warning(f'recognition failed: {exc}')
            time.sleep(max(0.0, 1.0 / self.rate - (time.monotonic() - started)))

    def _process(self, model, device, color, depth):
        img = image_to_bgr(color)
        h, w = img.shape[:2]
        boxes, classes, scores = model.detect(img, self.conf, CLASSES)

        stamp = color.header.stamp
        color_frame = color.header.frame_id
        k_color = self._intrinsics('color', w, h)
        if k_color is not None:
            self.view = (color_frame, k_color, w, h)
        pts = pixels = None
        if depth is not None and k_color is not None:
            k_depth = self._intrinsics('depth', depth.width, depth.height)
            to_color = self._tf(color_frame, depth.header.frame_id) if k_depth else None
            if to_color is not None:
                cloud = transform(depth_points(depth_to_metres(depth), k_depth), *to_color)
                pixels, front = project(cloud, k_color)
                pts, pixels = cloud[front], pixels[front]
        to_odom = self._tf('odom', color_frame, stamp)
        to_base = self._tf('base_footprint', color_frame, stamp)
        to_map = self._tf('map', color_frame, stamp)

        detections = []
        for (x1, y1, x2, y2), cls, score in zip(boxes, classes, scores):
            obj = {'cls': CLASSES[int(cls)], 'conf': round(float(score), 2),
                   'box': [round(float(x1) / w, 4), round(float(y1) / h, 4),
                           round(float(x2) / w, 4), round(float(y2) / h, 4)]}
            found = locate(pts, pixels, (x1, y1, x2, y2)) if pts is not None else None
            if found is not None and to_odom is not None:
                centre, surface, near = found
                obj['dist'] = round(near, 2)
                obj['width'] = round(float(x2 - x1) * near / k_color[0], 2)
                # Tracking (and the person rings) use the middle of the object;
                # the near side is what the web panel measures distances to.
                odom = transform(centre[None], *to_odom)[0]
                obj['pos'] = (float(odom[0]), float(odom[1]))
                if to_base is not None:
                    b = transform(surface[None], *to_base)[0]
                    obj['base'] = [round(float(b[0]), 2), round(float(b[1]), 2)]
                if to_map is not None:
                    m = transform(surface[None], *to_map)[0]
                    obj['map'] = [round(float(m[0]), 2), round(float(m[1]), 2)]
            detections.append(obj)

        now = time.monotonic()
        tracks = self.tracker.update([d for d in detections if 'pos' in d], now)
        people = [(t['pos'][0], t['pos'][1], t['seen']) for t in tracks.values()
                  if t['cls'] == 'person']
        with self.lock:
            self.people = people
        for d in detections:
            d.pop('pos', None)
        self.objects_pub.publish(String(data=json.dumps(
            {'t': time.time(), 'size': [w, h], 'depth': pts is not None, 'objects': detections})))

    # ---------------- people for the collision monitor ----------------

    def _destination_in_odom(self):
        """(x, y) of the current destination in odom, or None."""
        dest = self.destination
        if dest is None:
            return None
        msg, received = dest
        if time.monotonic() - received > self.destination_max_age:
            return None
        to_odom = self._tf('odom', msg.header.frame_id)
        if to_odom is None:
            return None
        p = msg.pose.position
        x, y, _ = transform(np.array([[p.x, p.y, 0.0]]), *to_odom)[0]
        return float(x), float(y)

    def _seen_by_camera(self, x, y):
        """Whether a person at (x, y) in odom would be in the camera's picture now."""
        view = self.view
        if view is None:
            return False
        frame, k, width, height = view
        to_camera = self._tf(frame, 'odom')
        return to_camera is not None and in_view((x, y, 0.3), *to_camera, k, width, height)

    def _publish_cloud(self):
        now = time.monotonic()
        with self.lock:
            tracked = list(self.people)
        recent = [(x, y) for x, y, seen in tracked if now - seen <= self.person_max_age]
        # Out of the camera's view (beside or behind the robot as it passes):
        # still there as far as the planner is concerned, for memory_age.
        remembered = recent + [(x, y) for x, y, seen in tracked
                               if self.person_max_age < now - seen <= self.memory_age
                               and not self._seen_by_camera(x, y)]
        if not self.guard:
            recent, remembered = [], []
        exclude = self._destination_in_odom() if remembered else None
        stamp = self.get_clock().now().to_msg()

        # Collision monitor: in odom, where the people are tracked; it moves
        # the points to the robot's pose at its own time.
        rings = person_rings(recent, self.person_radius, RING_POINTS, RING_HEIGHT,
                             exclude, self.goal_exclusion)
        self.cloud_pub.publish(make_cloud(rings, 'odom', stamp))

        # Costmaps: in base_footprint, as a costmap source measures range and
        # raytraces from the cloud's frame origin, which must be the robot.
        disks = person_disks(remembered, self.social_radius, 0.1, RING_HEIGHT,
                             exclude, self.goal_exclusion)
        to_base = self._tf('base_footprint', 'odom') if len(disks) else None
        disks = transform(disks, *to_base) if to_base is not None else disks[:0]
        self.clearing_pub.publish(make_cloud(self.clearing, 'base_footprint', stamp))
        self.obstacles_pub.publish(make_cloud(disks, 'base_footprint', stamp))


def main(args=None):
    rclpy.init(args=args)
    node = Detector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl+C or the service stopping
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
