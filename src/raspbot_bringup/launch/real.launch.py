"""
실물 라즈봇: 드라이버 + 안전 계층 + 상태 보고 (+ 카메라). Raspberry Pi 에서 실행.

실행: ros2 launch raspbot_bringup real.launch.py
"""
import math
from pathlib import Path
import sys

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = Path(get_package_share_directory('raspbot_bringup'))
# install/raspbot_bringup 의 두 단계 위 = 워크스페이스(저장소) 루트
REPO = Path(get_package_prefix('raspbot_bringup')).parents[1]

sys.path.insert(0, str(REPO / 'simulation' / 'models' / 'raspbot'))
import make_raspbot as raspbot  # noqa: E402


def static_tf(parent, child, **pose):
    args = [a for key, value in pose.items() for a in (f'--{key}', str(value))]
    return Node(package='tf2_ros', executable='static_transform_publisher',
                arguments=[*args, '--frame-id', parent, '--child-frame-id', child])


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'camera', default_value='false',
            description='true 면 usb_cam 으로 /camera/image_raw 발행 (Pi 에 설치 필요)'),
        Node(package='raspbot_bringup', executable='raspbot_driver',
             parameters=[str(PKG / 'config' / 'raspbot.yaml')], output='screen'),
        Node(package='raspbot_bringup', executable='safety_monitor',
             parameters=[str(PKG / 'config' / 'safety.yaml')], output='screen'),
        Node(package='raspbot_bringup', executable='robot_status', output='screen'),
        # 센서 위치·각도는 시뮬과 같은 값 (make_raspbot.py). 실측하면 그 파일을 고침
        static_tf('base_link', 'raspbot/base_link/ultrasonic', x=raspbot.US_X, z=raspbot.US_Z),
        static_tf('base_link', 'camera_link',
                  x=raspbot.CAM_X, z=raspbot.CAM_Z, pitch=raspbot.CAM_PITCH),
        static_tf('camera_link', raspbot.CAM_FRAME, roll=-math.pi / 2, yaw=-math.pi / 2),
        # 카메라 (manual_jiy.py 와 같은 640x480 MJPG). B 파트가 /camera/image_raw 를 구독
        Node(package='usb_cam', executable='usb_cam_node_exe',
             condition=IfCondition(LaunchConfiguration('camera')),
             parameters=[{'video_device': '/dev/video0', 'image_width': 640,
                          'image_height': 480, 'pixel_format': 'mjpeg2rgb',
                          'frame_id': raspbot.CAM_FRAME}],
             remappings=[('image_raw', 'camera/image_raw'),
                         ('image_raw/compressed', 'camera/image_raw/compressed'),
                         ('camera_info', 'camera/camera_info')]),
    ])
