#!/usr/bin/env python3

import os
from pathlib import Path

import yaml

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)

from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    gazebo_share = Path(get_package_share_directory('amr_gazebo'))
    description_share = Path(
        get_package_share_directory('amr_description')
    )
    ros_gz_share = Path(get_package_share_directory('ros_gz_sim'))

    simulation_model = gazebo_share / 'urdf' / 'amr_sim.urdf.xacro'
    bridge_config = gazebo_share / 'config' / 'ros_gz_bridge.yaml'
    gazebo_launch = ros_gz_share / 'launch' / 'gz_sim.launch.py'
    display_launch = description_share / 'launch' / 'display.launch.py'

    launch_arguments = [
        DeclareLaunchArgument(
            'ekf',
            default_value='false',
            description='Enable the optional EKF state estimator.',
        ),
        DeclareLaunchArgument(
            'noise',
            default_value='false',
            description='Enable optional motion and sensor noise.',
        ),
        DeclareLaunchArgument(
            'noise_seed',
            default_value='443',
            description='Random seed for the noise experiment.',
        ),
        DeclareLaunchArgument(
            'world_file',
            default_value='test.world',
            description='World filename inside amr_gazebo/worlds.',
        ),
        DeclareLaunchArgument(
            'robot_name',
            default_value='amr',
            description='Robot entity name in Gazebo.',
        ),
        DeclareLaunchArgument(
            'headless',
            default_value='false',
            description='Run Gazebo without its GUI.',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Open the AMR configuration in RViz.',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use the Gazebo clock.',
        ),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.02'),
        DeclareLaunchArgument('roll', default_value='0.0'),
        DeclareLaunchArgument('pitch', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
    ]

    headless = LaunchConfiguration('headless')
    noise = LaunchConfiguration('noise')
    ekf = LaunchConfiguration('ekf')
    use_sim_time = LaunchConfiguration('use_sim_time')

    sim_clock = ParameterValue(
        use_sim_time,
        value_type=bool,
    )

    world_path = PathJoinSubstitution([
        str(gazebo_share),
        'worlds',
        LaunchConfiguration('world_file'),
    ])

    # Gazebo mesh lookup.
    resource_paths = [str(description_share.parent)]
    existing_paths = os.environ.get('GZ_SIM_RESOURCE_PATH')

    if existing_paths:
        resource_paths.append(existing_paths)

    set_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.pathsep.join(resource_paths),
    )

    robot_description = ParameterValue(
        Command([
            FindExecutable(name='xacro'),
            ' ',
            str(simulation_model),
        ]),
        value_type=str,
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': sim_clock,
        }],
        output='screen',
    )

    gazebo_with_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(gazebo_launch)),
        launch_arguments={
            'gz_args': ['-r -v 3 ', world_path],
        }.items(),
        condition=UnlessCondition(headless),
    )

    gazebo_server_only = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(gazebo_launch)),
        launch_arguments={
            'gz_args': ['-r -s -v 3 ', world_path],
        }.items(),
        condition=IfCondition(headless),
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        parameters=[{
            'config_file': str(bridge_config),
            'use_sim_time': sim_clock,
        }],
        output='screen',
    )

    with (
        description_share / 'config' / 'ultrasonic.yaml'
    ).open() as stream:
        ultrasonic_settings = yaml.safe_load(stream)

    ultrasonic_sensor = Node(
        package='amr_gazebo',
        executable='ultrasonic_simulator.py',
        name='ultrasonic_simulator',
        parameters=[
            ultrasonic_settings,
            {'use_sim_time': sim_clock},
        ],
        output='screen',
    )

    # Noise remaps affect only the producers inside these groups.
    bridge_group = GroupAction([
        SetRemap(
            '/cmd_vel',
            '/noise/cmd_vel_applied',
            condition=IfCondition(noise),
        ),
        SetRemap(
            '/imu/data',
            '/noise/imu_clean',
            condition=IfCondition(noise),
        ),
        SetRemap(
            '/odom',
            '/noise/odom_clean',
            condition=IfCondition(noise),
        ),
        bridge,
    ])

    ultrasonic_group = GroupAction([
        SetRemap(
            '/ultrasonic/range',
            '/noise/ultrasonic_clean',
            condition=IfCondition(noise),
        ),
        ultrasonic_sensor,
    ])

    noise_experiment = Node(
        package='amr_gazebo',
        executable='simulation_noise.py',
        name='simulation_noise',
        parameters=[
            str(gazebo_share / 'config' / 'simulation_noise.yaml'),
            {
                'use_sim_time': sim_clock,
                'seed': ParameterValue(
                    LaunchConfiguration('noise_seed'),
                    value_type=int,
                ),
            },
        ],
        condition=IfCondition(noise),
        output='screen',
    )

    # Optional observer: reads normal sensor topics without remapping
    # controller inputs or publishing a competing odometry transform.
    ekf_inputs = Node(
        package='amr_gazebo',
        executable='ekf_inputs.py',
        name='ekf_inputs',
        parameters=[{
            'use_sim_time': sim_clock,
        }],
        condition=IfCondition(ekf),
        output='screen',
    )

    ekf_filter = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        parameters=[
            str(gazebo_share / 'config' / 'ekf.yaml'),
            {
                'use_sim_time': sim_clock,
                'publish_tf': False,
            },
        ],
        remappings=[
            ('odometry/filtered', '/odometry/filtered'),
        ],
        condition=IfCondition(ekf),
        output='screen',
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', '/robot_description',
            '-name', LaunchConfiguration('robot_name'),
            '-x', LaunchConfiguration('x'),
            '-y', LaunchConfiguration('y'),
            '-z', LaunchConfiguration('z'),
            '-R', LaunchConfiguration('roll'),
            '-P', LaunchConfiguration('pitch'),
            '-Y', LaunchConfiguration('yaw'),
        ],
        output='screen',
    )

    rviz_display = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(display_launch)),
        launch_arguments={
            'simulation': 'true',
            'rviz': 'true',
            'use_sim_time': use_sim_time,
        }.items(),
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription([
        *launch_arguments,
        set_resource_path,
        robot_state_publisher,
        gazebo_with_gui,
        gazebo_server_only,
        bridge_group,
        ultrasonic_group,
        noise_experiment,
        ekf_inputs,
        ekf_filter,
        spawn_robot,
        rviz_display,
    ])