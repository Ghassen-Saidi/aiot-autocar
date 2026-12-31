"""Start Fortress, online SLAM, Nav2 navigation, and bounded frontier search."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('aiot_autocar_prime_sim_v3_nav')
    nav2_share = get_package_share_directory('nav2_bringup')
    sim_launch = os.path.join(pkg_share, 'launch', 'gazebo.launch.py')
    nav_launch = os.path.join(nav2_share, 'launch', 'navigation_launch.py')

    world = LaunchConfiguration('world')
    gui = LaunchConfiguration('gui')
    spawn_x = LaunchConfiguration('spawn_x')
    spawn_y = LaunchConfiguration('spawn_y')
    spawn_yaw = LaunchConfiguration('spawn_yaw')
    shape = LaunchConfiguration('region_shape')
    center_x = LaunchConfiguration('region_center_x')
    center_y = LaunchConfiguration('region_center_y')
    region_yaw = LaunchConfiguration('region_yaw')
    radius = LaunchConfiguration('radius')
    width = LaunchConfiguration('width')
    length = LaunchConfiguration('length')

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(sim_launch),
        launch_arguments={
            'world': world, 'gui': gui, 'spawn_x': spawn_x, 'spawn_y': spawn_y,
            'spawn_yaw': spawn_yaw, 'use_sim_time': 'true',
        }.items(),
    )

    slam = Node(
        package='slam_toolbox', executable='async_slam_toolbox_node',
        name='slam_toolbox', output='screen',
        parameters=[os.path.join(pkg_share, 'config', 'mapper_params_online_async.yaml'),
                    {'use_sim_time': True}],
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav_launch),
        launch_arguments={
            'use_sim_time': 'true',
            'params_file': os.path.join(pkg_share, 'config', 'nav2_params.yaml'),
            'autostart': 'true',
            'use_composition': 'False',
        }.items(),
    )

    cmd_vel_relay = Node(
        package='aiot_autocar_prime_sim_v3_nav',
        executable='cmd_vel_to_twist_stamped.py',
        name='nav2_cmd_vel_to_ackermann_relay',
        parameters=[{'use_sim_time': True}], output='screen',
    )

    explorer = Node(
        package='aiot_autocar_desktop', executable='frontier_explorer',
        name='frontier_explorer', output='screen',
        respawn=True,
        respawn_delay=3.0,
        parameters=[{
            'use_sim_time': True,
            'region_shape': shape,
            'region_center_x': center_x,
            'region_center_y': center_y,
            'region_yaw': region_yaw,
            'radius': radius,
            'width': width,
            'length': length,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=os.path.join(pkg_share, 'worlds', 'prime_mapping_maze.world')),
        DeclareLaunchArgument('gui', default_value='false', description='Open the optional Gazebo GUI; the desktop map is always available.'),
        DeclareLaunchArgument('spawn_x', default_value='2.0'),
        DeclareLaunchArgument('spawn_y', default_value='-2.0'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
        DeclareLaunchArgument('region_shape', default_value='circle'),
        DeclareLaunchArgument('region_center_x', default_value='0.0', description='Region center in map coordinates, relative to start pose.'),
        DeclareLaunchArgument('region_center_y', default_value='0.0', description='Region center in map coordinates, relative to start pose.'),
        DeclareLaunchArgument('region_yaw', default_value='0.0'),
        DeclareLaunchArgument('radius', default_value='4.0'),
        DeclareLaunchArgument('width', default_value='8.0'),
        DeclareLaunchArgument('length', default_value='8.0'),
        simulation,
        # Gazebo starts the robot and controllers first. Then start SLAM; start
        # navigation after SLAM has begun publishing its live map and TF.
        TimerAction(period=14.0, actions=[slam]),
        TimerAction(period=21.0, actions=[cmd_vel_relay, navigation]),
        TimerAction(period=38.0, actions=[explorer]),
    ])
