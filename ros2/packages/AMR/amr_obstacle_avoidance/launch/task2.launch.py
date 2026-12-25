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
            description='Enable the Task 2 controller.',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Open the AMR RViz configuration.',
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(simulation_launch)),
            launch_arguments={
                'world_file': 'task2_two_lane.world',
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
            package='amr_obstacle_avoidance',
            executable='task2_lane_vision.py',
            parameters=[{
                'use_sim_time': True,
            }],
            output='screen',
        ),

        Node(
            package='amr_obstacle_avoidance',
            executable='task2_controller.py',
            parameters=[{
                'use_sim_time': True,
                'goal_distance': 10.0,
                'lane_spacing': 0.42,
                'trigger_distance': 0.76,
                'change_length': 0.78,
                'cruise_speed': 0.16,
                'change_speed': 0.11,
            }],
            condition=IfCondition(LaunchConfiguration('drive')),
            output='screen',
        ),
    ])