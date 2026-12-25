#!/usr/bin/env python3

from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():
    gazebo_share = Path(get_package_share_directory('amr_gazebo'))
    simulation_launch = gazebo_share / 'launch' / 'simulation.launch.py'

    return LaunchDescription([
        DeclareLaunchArgument(
            'ekf',
            default_value='false',
            description='Enable the optional EKF state estimator.',
        ),
        DeclareLaunchArgument(
            'noise',
            default_value='false',
        ),
        DeclareLaunchArgument(
            'noise_seed',
            default_value='443',
        ),
        DeclareLaunchArgument(
            'drive',
            default_value='true',
            description='Enable autonomous lane following.',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Open RViz with simulation.rviz.',
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(simulation_launch)),
            launch_arguments={
                'world_file': 'task1_lane.world',
                'rviz': LaunchConfiguration('rviz'),
                'use_sim_time': 'true',
                'noise': LaunchConfiguration('noise'),
                'noise_seed': LaunchConfiguration('noise_seed'),
                'ekf': LaunchConfiguration('ekf'),
                'x': '0.0',
                'y': '0.0',
                'yaw': '0.0',
            }.items(),
        ),

        Node(
            package='amr_lane_following',
            executable='lane_detection.py',
            name='lane_detection',
            parameters=[{
                'use_sim_time': True,
                'black_threshold': 85,
            }],
            output='screen',
        ),

        Node(
            package='amr_lane_following',
            executable='lane_controller.py',
            name='lane_controller',
            parameters=[{
                'use_sim_time': True,
                'goal_distance': 10.0,
                'cruise_speed': 0.18,
                'sensor_timeout': 0.60,
            }],
            condition=IfCondition(LaunchConfiguration('drive')),
            output='screen',
        ),
    ])