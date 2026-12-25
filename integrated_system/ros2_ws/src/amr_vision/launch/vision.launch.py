from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration,PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config=PathJoinSubstitution([FindPackageShare('amr_vision'),'config','bench.json'])
    return LaunchDescription([
        DeclareLaunchArgument('config_file',default_value=config),
        DeclareLaunchArgument('with_camera',default_value='false'),
        DeclareLaunchArgument('video_device',default_value='/dev/video0'),
        DeclareLaunchArgument('pixel_format',default_value='mjpeg2rgb'),
        DeclareLaunchArgument('image_topic',default_value='/camera/image_raw'),
        DeclareLaunchArgument('use_sim_time',default_value='false'),
        Node(package='usb_cam',executable='usb_cam_node_exe',name='amr_camera',condition=IfCondition(LaunchConfiguration('with_camera')),
             parameters=[{'video_device':LaunchConfiguration('video_device'),'framerate':15.0,'image_width':640,'image_height':480,
                          'io_method':'mmap','pixel_format':LaunchConfiguration('pixel_format'),'camera_name':'amr_usb_camera','frame_id':'camera_optical_frame'}],
             remappings=[('image_raw',LaunchConfiguration('image_topic')),('camera_info','/camera/camera_info')],output='screen'),
        Node(package='amr_vision',executable='vision_node',name='amr_vision',
             parameters=[{'config_file':LaunchConfiguration('config_file'),'image_topic':LaunchConfiguration('image_topic'),'use_sim_time':LaunchConfiguration('use_sim_time')}],output='screen')])
