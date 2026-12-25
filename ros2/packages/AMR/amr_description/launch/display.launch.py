from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('amr_description'))
    model_path = share / 'urdf' / 'amr.urdf.xacro'
    rviz_config = share / 'config' / 'simulation.rviz'

    simulation = LaunchConfiguration('simulation')
    animate_wheels = LaunchConfiguration('animate_wheels')
    use_sim_time = ParameterValue(
        LaunchConfiguration('use_sim_time'),
        value_type=bool,
    )

    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', str(model_path)]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'simulation',
            default_value='false',
            description='Connect RViz to an already running Gazebo simulation.',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Open RViz with the AMR simulation configuration.',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value=simulation,
            description='Use the simulation clock when Gazebo is running.',
        ),
        DeclareLaunchArgument(
            'animate_wheels',
            default_value='false',
            description='Animate the wheels in standalone model view.',
        ),

        # Standalone model view supplies the transforms that Gazebo normally provides.
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='standalone_odom_tf',
            condition=UnlessCondition(simulation),
            arguments=[
                '--x', '0', '--y', '0', '--z', '0',
                '--roll', '0', '--pitch', '0', '--yaw', '0',
                '--frame-id', 'odom',
                '--child-frame-id', 'base_footprint',
            ],
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            condition=UnlessCondition(simulation),
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': use_sim_time,
            }],
            output='screen',
        ),
        Node(
            package='amr_description',
            executable='zero_joint_state_publisher.py',
            condition=UnlessCondition(simulation),
            parameters=[{
                'animate': ParameterValue(animate_wheels, value_type=bool),
                'use_sim_time': use_sim_time,
            }],
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            condition=IfCondition(LaunchConfiguration('rviz')),
            arguments=['-d', str(rviz_config)],
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
        ),
    ])