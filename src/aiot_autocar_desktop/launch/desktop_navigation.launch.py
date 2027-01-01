"""Start the simulation and standalone map/control app without RViz."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav_share = get_package_share_directory('aiot_autocar_prime_sim_v3_nav')
    simulation_launch = os.path.join(nav_share, 'launch', 'simulation_navigation.launch.py')

    world = LaunchConfiguration('world')
    gui = LaunchConfiguration('gui')
    map_file = LaunchConfiguration('map')

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(simulation_launch),
        launch_arguments={
            'world': world,
            'gui': gui,
            'map': map_file,
            'use_sim_time': 'true',
        }.items(),
    )

    desktop_app = Node(
        package='aiot_autocar_desktop',
        executable='control',
        name='aiot_autocar_desktop',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value=os.path.join(nav_share, 'worlds', 'prime_mapping_maze.world'),
            description='Gazebo Fortress world that matches the saved map.',
        ),
        DeclareLaunchArgument(
            'gui', default_value='true',
            description='Start the Gazebo graphical client.',
        ),
        DeclareLaunchArgument(
            'map',
            default_value=os.path.join(nav_share, 'maps', 'prime_map.yaml'),
            description='Saved occupancy map YAML for AMCL and Nav2.',
        ),
        simulation,
        # The included launch brings up Nav2 after its 18-second TF/sensor
        # delay. Start the GUI after that same settling window used by RViz.
        TimerAction(period=35.0, actions=[desktop_app]),
    ])
