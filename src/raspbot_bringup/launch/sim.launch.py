"""
교실 월드 + 라즈봇 + ROS 브리지 (A-NFR-02).

실행: ros2 launch raspbot_bringup sim.launch.py
"""
import math
from pathlib import Path
import sys

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PKG = Path(get_package_share_directory('raspbot_bringup'))
# install/raspbot_bringup 의 두 단계 위 = 워크스페이스(저장소) 루트
REPO = Path(get_package_prefix('raspbot_bringup')).parents[1]
WORLD = REPO / 'simulation' / 'examples' / 'classroom' / 'classroom.sdf'

sys.path.insert(0, str(REPO / 'simulation' / 'models' / 'raspbot'))
sys.path.insert(0, str(WORLD.parent))
import make_classroom as classroom  # noqa: E402
import make_raspbot as raspbot  # noqa: E402


def static_tf(parent, child, **pose):
    args = [a for key, value in pose.items() for a in (f'--{key}', str(value))]
    return Node(package='tf2_ros', executable='static_transform_publisher',
                arguments=[*args, '--frame-id', parent, '--child-frame-id', child])


def generate_launch_description():
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(Path(get_package_share_directory('ros_gz_sim')) / 'launch' / 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': [LaunchConfiguration('gz_flags'), ' ', LaunchConfiguration('world')],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        parameters=[{'config_file': str(PKG / 'config' / 'bridge.yaml'), 'use_sim_time': True}],
        output='screen',
    )

    # 센서 위치는 모델 생성기 설정값을 그대로 써서 모델과 TF 가 어긋나지 않게 함
    sensor_tfs = [
        static_tf('base_link', 'camera_link',
                  x=raspbot.CAM_X, z=raspbot.CAM_Z, pitch=raspbot.CAM_PITCH),
        # 광학 좌표계: z 앞, x 오른쪽, y 아래
        static_tf('camera_link', raspbot.CAM_FRAME, roll=-math.pi / 2, yaw=-math.pi / 2),
        static_tf('base_link', 'raspbot/base_link/ultrasonic', x=raspbot.US_X, z=raspbot.US_Z),
        static_tf('base_link', 'raspbot/base_link/lidar', x=raspbot.LIDAR_X, z=raspbot.LIDAR_Z),
        # 고정 CCTV (DEC-011): 시뮬 map = Gazebo 월드 좌표라 월드 생성기 값을 그대로 씀
        static_tf('map', 'cctv_link', x=classroom.CCTV['x'], y=classroom.CCTV['y'],
                  z=classroom.CCTV['z'], yaw=classroom.CCTV['yaw'], pitch=classroom.CCTV['pitch']),
        static_tf('cctv_link', classroom.CCTV_FRAME, x=0.07, roll=-math.pi / 2, yaw=-math.pi / 2),

    ]

    safety = Node(
        package='raspbot_bringup', executable='safety_monitor',
        parameters=[str(PKG / 'config' / 'safety.yaml')],
        output='screen',
    )

    # 상태 보고(C·D 연동)와 시뮬 모의 배터리. /clock 을 받지 않게 시뮬 시간은 쓰지 않음
    status = Node(package='raspbot_bringup', executable='robot_status', output='screen')
    battery = Node(package='raspbot_bringup', executable='battery_sim', output='screen',
                   parameters=[str(PKG / 'config' / 'battery.yaml'),
                               {'initial_percent': ParameterValue(
                                   LaunchConfiguration('battery'), value_type=float),
                                'tf_clock': True,
                                'speed': ParameterValue(
                                   LaunchConfiguration('battery_speed'), value_type=float)}])

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=str(WORLD)),
        DeclareLaunchArgument('gz_flags', default_value='-r',
                              description='gz sim 옵션. -r 바로 재생, 화면 없이는 "-r -s"'),
        DeclareLaunchArgument('battery', default_value='100.0', description='시작 배터리 %'),
        DeclareLaunchArgument('battery_speed', default_value='1.0',
                              description='배터리가 닳고 차는 배속'),
        gz_sim,
        bridge,
        *sensor_tfs,
        safety,
        status,
        battery,
    ])
