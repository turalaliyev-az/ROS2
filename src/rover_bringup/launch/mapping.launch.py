import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from rover_bringup import profile as robot_profile


def generate_launch_description():
    """SLAM plus Nav2's navigation servers (no AMCL/map_server): drive or explore while mapping."""
    rover_bringup_share = get_package_share_directory('rover_bringup')
    nav2_bringup_share = get_package_share_directory('nav2_bringup')
    params_file = LaunchConfiguration('params_file')

    profile = robot_profile.load()
    declare_params = DeclareLaunchArgument(
        'params_file',
        # nav2_params.yaml with this robot's footprint and inflation (robot profile).
        # Its own file: without the learned layer (no saved map to learn onto).
        default_value=robot_profile.nav2_params(
            profile,
            os.path.join(rover_bringup_share, 'config', 'nav2_params.yaml'),
            robot_profile.generated_dir() / 'nav2_params_mapping.yaml', mapping=True))

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(rover_bringup_share, 'launch', 'slam.launch.py')))

    # All Nav2 servers in one process, as nav2.launch.py does: with a process
    # per server the lifecycle manager sometimes asked a server for its state
    # before discovery had found it, and aborted the whole bring-up.
    container = Node(
        package='rclcpp_components',
        executable='component_container_isolated',
        name='nav2_container',
        parameters=[params_file, {'autostart': True}],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
        output='screen',
    )

    # slam_toolbox provides map->odom and /map; the global costmap's static
    # layer and the planner work on that live map.
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_share, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'params_file': params_file,
            'use_sim_time': 'false',
            'autostart': 'true',
            'use_composition': 'True',
            'container_name': 'nav2_container',
        }.items(),
    )

    ld = LaunchDescription()
    ld.add_action(declare_params)
    ld.add_action(slam)
    ld.add_action(container)
    ld.add_action(navigation)
    # The collision monitor's FrontStop zone, as in nav2.launch.py: the monitor
    # has no such zone without it (driving to points where there is no map yet
    # goes through this launch).
    ld.add_action(Node(package='rover_depth', executable='front_stop_gate',
                       name='front_stop_gate', output='screen', respawn=True,
                       respawn_delay=2.0,
                       parameters=[robot_profile.front_stop_gate_params(profile)]))
    return ld
