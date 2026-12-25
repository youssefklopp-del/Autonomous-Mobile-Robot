"""Modes: mock=software loop, bench=real camera/no motor port, hardware=serial."""
import json
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, EmitEvent
from launch.events import Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def start(context):
    mode = LaunchConfiguration('mode').perform(context)
    path = str(Path(LaunchConfiguration('config_file').perform(context)).expanduser().resolve())
    cfg = json.loads(Path(path).read_text())
    if cfg['mode'] != mode:
        raise ValueError('Mode does not match config_file')
    nodes = [Node(package='amr_system', executable=exe,
                  parameters=[{'config_file': path, 'mode': mode, 'use_sim_time': False}], output='screen')
             for exe in ('driver_node', 'control_node')]
    if mode in ('bench', 'hardware'):
        vp = str((Path(path).parent/cfg['vision_config']).resolve())
        nodes.extend([
            Node(package='amr_system', executable='camera_node',
                 parameters=[{'config_file': path, 'use_sim_time': False}], output='screen'),
            Node(package='amr_vision', executable='vision_node',
                 parameters=[{'config_file': vp, 'use_sim_time': False}], output='screen')])
    handlers = [RegisterEventHandler(OnProcessExit(target_action=n,
                on_exit=[EmitEvent(event=Shutdown(reason='A required node exited'))])) for n in nodes]
    return handlers+nodes


def generate_launch_description():
    default = str(Path(get_package_share_directory('amr_system'))/'config/system.mock.task1.json')
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mock'),
        DeclareLaunchArgument('config_file', default_value=default),
        OpaqueFunction(function=start)])
