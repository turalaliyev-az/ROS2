import glob
import math
import os

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from rover_bringup import profile as robot_profile


# This robot's own units. Used when the device isn't plugged in yet at launch
# (e.g. started at boot): motor_bridge keeps retrying and the lidar driver
# respawns, so they connect as soon as the cable is in.
ESP32_BY_ID = '/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C4E000865-if00'
LIDAR_BY_ID = ('/dev/serial/by-id/'
               'usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0')


def _resolve_port(udev_link, by_id_glob, fallback):
    """Prefer a device name that survives re-plugging over the kernel's ttyACMn/ttyUSBn."""
    if os.path.exists(udev_link):
        return udev_link
    matches = sorted(glob.glob(os.path.join('/dev/serial/by-id', by_id_glob)))
    return matches[0] if matches else fallback


def generate_launch_description():
    rover_bringup_share = get_package_share_directory('rover_bringup')
    xacro_path = os.path.join(rover_bringup_share, 'urdf', 'rover.urdf.xacro')
    # The robot's dimensions and sensor positions (web panel -> ~/.rover/robot.yaml).
    profile = robot_profile.load()
    geometry = robot_profile.derive(profile)
    lidar_mask = geometry['lidar_mask_native']
    mask_default = 'true' if profile['lidar']['mask'] and lidar_mask else 'false'

    use_lidar = LaunchConfiguration('use_lidar')
    use_camera = LaunchConfiguration('use_camera')
    esp32_port = LaunchConfiguration('esp32_port')
    lidar_port = LaunchConfiguration('lidar_port')
    lidar_rear_crop = LaunchConfiguration('lidar_rear_crop')

    declare_use_lidar = DeclareLaunchArgument(
        'use_lidar', default_value='true')
    declare_use_camera = DeclareLaunchArgument(
        'use_camera', default_value='true')
    # /dev/serial/by-id names come from the default udev rules (no sudo
    # needed) and stay the same across reconnects, unlike ttyACM0/ttyACM1.
    declare_esp32_port = DeclareLaunchArgument(
        'esp32_port',
        default_value=_resolve_port(
            '/dev/rover_esp32', '*USB_Single_Serial_5C4E000865*', ESP32_BY_ID))
    declare_lidar_port = DeclareLaunchArgument(
        'lidar_port',
        default_value=_resolve_port('/dev/rover_lidar', '*CP2102*', LIDAR_BY_ID))
    declare_lidar_rear_crop = DeclareLaunchArgument(
        'lidar_rear_crop', default_value=mask_default,
        description='Hide the lidar sector set in the robot profile (a part of the robot in view)')

    robot_description = ParameterValue(
        Command(['xacro ', xacro_path, ' ', ' '.join(robot_profile.xacro_args(profile))]),
        value_type=str)

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}],
    )

    motor_bridge_node = Node(
        package='motor_bridge',
        executable='motor_bridge_node',
        name='motor_bridge_node',
        output='screen',
        respawn=True,
        respawn_delay=3.0,
        parameters=[{
            'serial_port': esp32_port,
            'baud_rate': 115200,
            'wheel_diameter_m': profile['drive']['wheel_diameter'],
            # Track times the skid-steer slip factor: what the wheels act like in a turn.
            'wheel_separation_m': geometry['wheel_separation_cmd'],
            'ticks_per_rev_left': profile['drive']['ticks_per_rev_left'],
            'ticks_per_rev_right': profile['drive']['ticks_per_rev_right'],
            # The camera looks along the drive's back: the robot's front is
            # the drive's back, so linear motion is flipped (robot profile).
            'reverse_drive': geometry['reverse_drive'],
            # Hard cap per wheel: the profile's max_speed (5 km/h by default)
            # plus the fastest turn on the outer wheel, so neither the web
            # panel nor Nav2 is ever cut; it stops anything else (teleop's
            # 0.5 m/s default, a typo) from going faster. Speed-up and
            # braking match Nav2's velocity_smoother (profile.ACCEL / DECEL).
            'max_wheel_speed_mps': geometry['wheel_speed_cap'],
            'max_linear_accel_mps2': robot_profile.ACCEL,
            'max_linear_decel_mps2': robot_profile.DECEL,
            'max_angular_accel_rps2': 1.0,
            'max_angular_decel_rps2': robot_profile.TURN_DECEL,
            # ekf_node owns odom->base_footprint and publishes the fused /odom;
            # this wheel-only estimate feeds it as an input.
            'publish_tf': False,
        }],
        # Every command reaches the motors through motion_guard (below).
        remappings=[('odom', 'wheel_odom'), ('cmd_vel', 'cmd_vel_guarded')],
    )

    # The last check before the motors, in every mode (with Nav2 down nothing
    # else checks the web joystick): a command that would bring the robot's
    # outline within GUARD_MARGIN of what the lidar or the camera sees, on its
    # way until it could stand, is not passed on; backing or turning away
    # always is. It also holds the panel's STOP until "Davam et", and stops
    # the robot when it moves the other way than its wheels say (the drive's
    # forward/backward setting wrong). If it is down, nothing moves.
    def motion_guard(camera, condition):
        return Node(
            package='rover_depth',
            executable='motion_guard',
            name='motion_guard',
            output='screen',
            respawn=True,
            respawn_delay=1.0,
            parameters=[robot_profile.motion_guard_params(profile, camera=camera),
                        {'lidar_required': ParameterValue(use_lidar, value_type=bool)}],
            condition=condition,
        )

    motion_guard_node = motion_guard(True, IfCondition(use_camera))
    motion_guard_no_camera_node = motion_guard(False, UnlessCondition(use_camera))

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[os.path.join(rover_bringup_share, 'config', 'ekf.yaml')],
        remappings=[('odometry/filtered', 'odom')],
    )

    ldlidar_node = Node(
        package='ldlidar_stl_ros2',
        executable='ldlidar_stl_ros2_node',
        name='ldlidar_node',
        output='screen',
        respawn=True,
        respawn_delay=3.0,
        parameters=[{
            'product_name': 'LDLiDAR_LD19',
            'topic_name': 'scan',
            'frame_id': 'laser_frame',
            'port_name': lidar_port,
            'port_baudrate': 230400,
            'laser_scan_dir': True,
            # The sector set in the robot profile, converted there to the
            # driver's own clockwise angles (published = 360 - native).
            'enable_angle_crop_func': lidar_rear_crop,
            'angle_crop_min': lidar_mask[0] if lidar_mask else 175.0,
            'angle_crop_max': lidar_mask[1] if lidar_mask else 195.0,
        }],
        condition=IfCondition(use_lidar),
    )

    # Turns the RealSense depth image into a second LaserScan so obstacles
    # at the camera's height (e.g. tabletops, chair backs) that sit outside
    # the lidar's fixed scan plane still show up for the local costmap.
    # scan_height samples a vertical band of pixel rows (not just the
    # center row) so thin objects like chair/table legs are more likely to
    # be caught even if they only occupy part of that band.
    depth_to_scan_node = Node(
        package='depthimage_to_laserscan',
        executable='depthimage_to_laserscan_node',
        name='depth_to_scan',
        output='screen',
        parameters=[{
            'scan_height': 40,
            'range_min': 0.3,
            'range_max': 8.0,
            # A LaserScan needs a z-up frame; the optical frame (z forward)
            # turns the scan plane vertical.
            'output_frame': 'camera_depth_frame',
        }],
        remappings=[
            ('depth', '/camera/camera/depth/image_rect_raw'),
            ('depth_camera_info', '/camera/camera/depth/camera_info'),
            ('scan', '/camera_scan'),
        ],
        condition=IfCondition(use_camera),
    )

    # People, chairs and tables (YOLO on the GPU). Always started, camera or
    # not: its /perception/people_cloud is a collision monitor source, and a
    # source that goes silent makes the collision monitor stop the robot.
    detector_node = Node(
        package='rover_perception',
        executable='detector',
        name='object_detector',
        output='screen',
        respawn=True,
        respawn_delay=3.0,
    )

    # Distance from the robot's body to the nearest obstacle (lidar + camera),
    # and whether the two agree where both see the same surface.
    pad = profile['safety']['padding']
    body = [v for x, y in geometry['footprint']
            for v in (x - math.copysign(pad, x), y - math.copysign(pad, y))]
    obstacle_monitor_node = Node(
        package='rover_perception',
        executable='obstacle_monitor',
        name='obstacle_monitor',
        output='screen',
        respawn=True,
        respawn_delay=3.0,
        parameters=[{'body': [float(v) for v in body],
                     'lidar_height': float(profile['lidar']['height'])}],
    )

    # The depth camera read for driving (rover_depth): the camera's pose
    # measured from the floor every frame, drops and stairs, thresholds,
    # obstacles up to the robot's height, openings against its width. Always
    # reports (/depth/terrain); feeds Nav2 only when the profile's
    # terrain.enabled says so.
    terrain = profile['terrain']
    # The footprint has the padding in it already: depth_terrain adds it to
    # the body's half width itself; its memory drops points inside the footprint.
    half_width = max(abs(y) for _, y in geometry['footprint']) - profile['safety']['padding']
    front = max(x for x, _ in geometry['footprint'])
    back = min(x for x, _ in geometry['footprint'])
    depth_terrain_node = Node(
        package='rover_depth',
        executable='depth_terrain',
        name='depth_terrain',
        output='screen',
        respawn=True,
        respawn_delay=3.0,
        parameters=[{'half_width': float(half_width),
                     'padding': float(profile['safety']['padding']),
                     'robot_height': float(terrain['robot_height']),
                     'max_step': float(terrain['max_step']),
                     'min_drop': float(terrain['min_drop']),
                     'publish_drops': bool(terrain['drops']),
                     'body_front': float(front), 'body_back': float(back)}],
        condition=IfCondition(use_camera),
    )

    ld = LaunchDescription()
    ld.add_action(declare_use_lidar)
    ld.add_action(declare_use_camera)
    ld.add_action(declare_esp32_port)
    ld.add_action(declare_lidar_port)
    ld.add_action(declare_lidar_rear_crop)
    ld.add_action(robot_state_publisher_node)
    ld.add_action(motor_bridge_node)
    ld.add_action(motion_guard_node)
    ld.add_action(motion_guard_no_camera_node)
    ld.add_action(ekf_node)
    ld.add_action(ldlidar_node)
    ld.add_action(depth_to_scan_node)
    ld.add_action(detector_node)
    ld.add_action(obstacle_monitor_node)
    ld.add_action(depth_terrain_node)

    try:
        realsense_share = get_package_share_directory('realsense2_camera')
    except PackageNotFoundError:
        realsense_share = None

    if realsense_share is not None:
        realsense_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(realsense_share, 'launch', 'rs_launch.py')
            ),
            launch_arguments={
                'camera_name': 'camera',
                'camera_namespace': 'camera',
                'enable_color': 'true',
                'enable_depth': 'true',
                'pointcloud.enable': 'true',
                # Full-res depth produced a ~137k-point cloud per frame,
                # pegging the nav2 container at 100% CPU once both
                # costmaps raytraced it (observed 2026-09-21). Decimation
                # magnitude 3 cuts that by roughly 9x -- still dense
                # enough to catch chair/table legs, light enough to keep
                # goals responsive.
                'decimation_filter.enable': 'true',
                'decimation_filter.filter_magnitude': '3',
                # Edge-preserving smoothing: a flatter floor, fewer stray
                # points (rover_depth reads 1-2 cm steps). Hole filling and
                # the temporal filter stay off on purpose: both put old or
                # neighbouring depths where nothing came back, and nothing
                # coming back where the floor should be is how a drop shows.
                'spatial_filter.enable': 'true',
                # Object recognition looks at ~8 frames/s; 15 instead of 30
                # halves the raw colour traffic (~14 MB/s instead of 27).
                'rgb_camera.color_profile': '640,480,15',
            }.items(),
            condition=IfCondition(use_camera),
        )
        ld.add_action(realsense_launch)

    return ld
