import os

from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))

def generate_launch_description():
    usb_cam = Node(
        package='usb_cam',
        executable='usb_cam_node_exe',
        name='usb_cam',
        output='screen',
        parameters=[{
            'video_device': '/dev/video0',
            'image_width': 640,
            'image_height': 480,
            'pixel_format': 'mjpeg2rgb',
            'framerate': 30.0,
        }],
    )

    rotate180 = ExecuteProcess(
        cmd=['python3', os.path.join(HERE, 'rotate180.py')],
        output='screen',
    )

    web_video_server = Node(
        package='web_video_server',
        executable='web_video_server',
        name='web_video_server',
        output='screen',
        parameters=[{
            'port': 8080,
        }],
    )

    return LaunchDescription([
        usb_cam,
        rotate180,
        web_video_server,
    ])