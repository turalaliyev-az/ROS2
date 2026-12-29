"""
The robot's hardware, simulated (run in its own ROS domain).

Replaces bringup.launch.py's drivers: robot_state_publisher with the robot
profile's URDF, nav2_loopback_sim as motors + odometry + lidar (ray-cast into
the *world* map, which has an obstacle the robot's map lacks), and sim_glue
for /wheel_odom (motor_bridge's heartbeat), a well-formed /scan and, with
SIM_ODOM_DRIFT, odometry that drifts. With SIM_MOUNT the real motor_bridge and
EKF run too, on a simulated ESP32.
Everything above that - web server, Nav2, AMCL - is the real software, and
so is rover_depth's motion_guard between cmd_vel and the "motors", as on the
robot (lidar only: the simulation has no camera).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import Command, EnvironmentVariable
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from rover_bringup import profile as robot_profile

HERE = os.path.dirname(os.path.abspath(__file__))


def generate_launch_description():
    share = get_package_share_directory('rover_bringup')
    prof = robot_profile.load()  # ROVER_HOME/robot.yaml: the real robot's profile
    urdf = ParameterValue(Command(['xacro ', os.path.join(share, 'urdf', 'rover.urdf.xacro'), ' ',
                                   ' '.join(robot_profile.xacro_args(prof))]), value_type=str)
    # Another world can be asked for (the warehouse sim), and the simulator's
    # own lidar left out (SIM_SCAN_TOPIC=<unused topic>) where another one runs.
    world = os.environ.get('SIM_WORLD', os.path.join(HERE, 'world', 'Texnopark_world.yaml'))
    scan_topic = os.environ.get('SIM_SCAN_TOPIC', 'sim_scan_raw')
    # Odometry that drifts as a real robot's does (SIM_ODOM_DRIFT, sim_glue):
    # the simulator's exact odom->base_footprint goes to /sim/tf and sim_glue
    # publishes the drifting one on /tf.
    drift = [('/tf', '/sim/tf')] if os.environ.get('SIM_ODOM_DRIFT') else []
    # The robot put together as SIM_MOUNT=<robot.yaml> says, whatever its own
    # profile has: driven through the real motor_bridge to an ESP32 in
    # sim_glue, with the real EKF.
    mount = bool(os.environ.get('SIM_MOUNT'))
    cmd = [('cmd_vel', 'cmd_vel_guarded')]
    if mount:
        drift = [('/tf', '/sim/tf'), ('odom', '/sim/odom')]
        cmd = [('cmd_vel', '/sim/cmd_vel')]
    hardware = [
        Node(package='motor_bridge', executable='motor_bridge_node', name='motor_bridge_node',
             output='log', respawn=True, respawn_delay=3.0,
             parameters=[robot_profile.motor_bridge_params(prof), {
                 'serial_port': os.path.join(os.environ.get('ROVER_HOME', ''), 'sim_esp32'),
                 'publish_tf': False}],
             remappings=[('odom', 'wheel_odom'), ('cmd_vel', 'cmd_vel_guarded')]),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             output='log', parameters=[os.path.join(share, 'config', 'ekf.yaml')],
             remappings=[('odometry/filtered', 'odom')]),
    ] if mount else []
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf}]),
        # The simulated world, served apart from Nav2's own map_server.
        Node(package='nav2_map_server', executable='map_server', name='sim_world_server',
             parameters=[{'yaml_filename': world}], remappings=[('map', 'sim_world')]),
        TimerAction(period=2.0, actions=[
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_sim', parameters=[{
                     'autostart': True, 'node_names': ['sim_world_server']}]),
        ]),
        TimerAction(period=4.0, actions=[
            Node(package='nav2_loopback_sim', executable='loopback_simulator',
                 name='loopback_simulator', output='screen',
                 remappings=[('/map_server/map', '/sim_world_server/map'),
                             # its pose is set by the test, not by the web server
                             ('initialpose', 'sim_initialpose'),
                             ('scan', scan_topic)]
                 # driven through motion_guard, as motor_bridge is
                 + cmd + drift,
                 parameters=[{
                     'use_sim_time': False, 'publish_clock': False,
                     # It moves the robot by a fixed step per tick. At its 100 Hz
                     # Python fell behind: the robot drove 0.24 m/s when told
                     # 0.52, and slower still on a busy computer (2026-12-28).
                     'update_duration': 0.05,
                     # map->odom comes from AMCL, as on the robot
                     'publish_map_odom_tf': False,
                     'base_frame_id': 'base_footprint', 'scan_frame_id': 'laser_frame',
                     'scan_range_max': 12.0, 'scan_angle_increment': 0.0349,  # LD19: 12 m
                 }]),
        ]),
        ExecuteProcess(cmd=['python3', '-P', os.path.join(HERE, 'sim_glue.py')], output='log'),
        Node(package='rover_depth', executable='motion_guard', name='motion_guard',
             output='log', parameters=[robot_profile.motion_guard_params(prof, camera=False)]),
        # As on the real robot, the collision monitor holds the robot while the
        # people detector is silent. Without a camera the detector sends empty
        # people clouds, which lets the robot drive. harness.py publishes its
        # own simulated people instead, so it starts the simulation with
        # SIM_DETECTOR=0 and the two never mix on the same topics.
        Node(package='rover_perception', executable='detector', name='object_detector',
             parameters=[{'model_path': '/nonexistent'}],
             condition=IfCondition(EnvironmentVariable('SIM_DETECTOR', default_value='1'))),
        *hardware,
    ])
