"""
One robot's simulated hardware in the shared world (run in the robot's own ROS domain).

Environment: ROVER_HOME (the robot's data), ROBOT_ID, START_X/Y/YAW, FLEET_DIR.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from rover_bringup import profile as robot_profile

HERE = os.path.dirname(os.path.abspath(__file__))


def generate_launch_description():
    share = get_package_share_directory('rover_bringup')
    prof = robot_profile.load()
    urdf = ParameterValue(Command(['xacro ', os.path.join(share, 'urdf', 'rover.urdf.xacro'), ' ',
                                   ' '.join(robot_profile.xacro_args(prof))]), value_type=str)
    world = os.path.join(os.environ['ROVER_HOME'], 'maps', 'Texnopark.yaml')
    e = os.environ
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf}]),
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
                             ('initialpose', 'sim_initialpose'), ('scan', 'sim_scan_raw')],
                 parameters=[{
                     'use_sim_time': False, 'publish_clock': False, 'publish_map_odom_tf': False,
                     # A fixed step per tick: at its 100 Hz it fell behind and drove
                     # at half the commanded speed (as in demo/sim.launch.py).
                     'update_duration': 0.05,
                     'base_frame_id': 'base_footprint', 'scan_frame_id': 'laser_frame',
                     'scan_range_max': 12.0, 'scan_angle_increment': 0.0349,
                 }]),
        ]),
        # As on the real robot (bringup.launch.py): the collision monitor holds
        # a robot whose people detector is silent. No camera here: it sends
        # empty people clouds, which is what lets the robot drive.
        Node(package='rover_perception', executable='detector', name='object_detector',
             parameters=[{'model_path': '/nonexistent'}]),
        ExecuteProcess(cmd=['python3', '-P', os.path.join(HERE, 'fleet_glue.py'), e['ROBOT_ID'],
                            e['START_X'], e['START_Y'], e['START_YAW'], e['FLEET_DIR']],
                       output='log'),
    ])
