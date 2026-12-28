"""
실물 라즈봇: 드라이버 + 안전 계층 + 상태 보고 (+ 카메라). Raspberry Pi 에서 실행.

실행: ros2 launch raspbot_bringup real.launch.py   (카메라 기본 켬, 끄려면 camera:=false)
지도 좌표(map)까지: 다른 터미널에서 nav.launch.py use_sim_time:=false start_x:=… start_y:=… start_yaw:=…
PC 에서 모터 없이 시험: ... real.launch.py mock:=true (안 주면 Raspbot_Lib 가 없을 때 전체 종료)
로봇 여러 대(로직 시험): namespace:=r1 / namespace:=r2 → /r1/..., TF 는 /r1/tf (D-A2)
"""
import math
from pathlib import Path
import sys

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, PushRosNamespace, SetRemap
from launch_ros.parameter_descriptions import ParameterValue

PKG = Path(get_package_share_directory('raspbot_bringup'))
# install/raspbot_bringup 의 두 단계 위 = 워크스페이스(저장소) 루트
REPO = Path(get_package_prefix('raspbot_bringup')).parents[1]

sys.path.insert(0, str(REPO / 'simulation' / 'models' / 'raspbot'))
import make_raspbot as raspbot  # noqa: E402
from nav2_common.launch import RewrittenYaml  # noqa: E402


def params_of(name):
    """config/<name>.yaml 을 이름 붙은 노드(/r1/…)에도 맞게 씀 (파일 키만으로는 안 맞음)."""
    return RewrittenYaml(source_file=str(PKG / 'config' / f'{name}.yaml'),
                         root_key=LaunchConfiguration('namespace'),
                         param_rewrites={}, convert_types=True)


def static_tf(parent, child, **pose):
    args = [a for key, value in pose.items() for a in (f'--{key}', str(value))]
    return Node(package='tf2_ros', executable='static_transform_publisher',
                arguments=[*args, '--frame-id', parent, '--child-frame-id', child])


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('battery', default_value='100.0',
                              description='mock 일 때 시뮬 배터리 시작 % (배터리 판단 시험용)'),
        DeclareLaunchArgument('battery_speed', default_value='1.0',
                              description='mock 일 때 배터리가 닳고 차는 배속'),
        DeclareLaunchArgument('namespace', default_value='',
                              description='로봇 이름 (D-A2: 1대면 빈 값, 2대면 r1·r2)'),
        DeclareLaunchArgument(
            'mock', default_value='false',
            description='true 면 모터 없이 모의 모드 (PC 시험용). 실물에서는 켜지 말 것'),
        # 기본: 실물이면 켬(B·C·D 가 압축 영상을 기다림), mock 이면 끔(PC 에 카메라 없음). mock 보다 뒤에 선언해야 함
        DeclareLaunchArgument(
            'camera',
            default_value=PythonExpression(["'", LaunchConfiguration('mock'), "' != 'true'"]),
            description='true 면 usb_cam 으로 /camera/image_raw 발행 (Pi 에 설치 필요)'),
        # 로봇마다 토픽·TF 를 이름 아래로 (/r1/tf). 빈 값이면 지금과 같음
        GroupAction([
            PushRosNamespace(LaunchConfiguration('namespace')),
            SetRemap('/tf', 'tf'), SetRemap('/tf_static', 'tf_static'),
            # 드라이버가 끝나면(모터 연결 실패 포함) 나머지도 끝냄 → 모터 없이 정상처럼 보이지 않게
            Node(package='raspbot_bringup', executable='raspbot_driver',
                 parameters=[params_of('raspbot'),
                             {'mock': ParameterValue(LaunchConfiguration('mock'),
                                                     value_type=bool)}],
                 output='screen', on_exit=Shutdown(reason='raspbot_driver 종료')),
            Node(package='raspbot_bringup', executable='safety_monitor',
                 parameters=[params_of('safety')], output='screen'),
            Node(package='raspbot_bringup', executable='robot_status', output='screen'),
            # 모의(로직 시험)에는 실물 배터리가 없음 → 시뮬 배터리로 /battery_state (없으면 NaN → C 출동 거부)
            Node(package='raspbot_bringup', executable='battery_sim', output='screen',
                 parameters=[params_of('battery'),
                             {'initial_percent': ParameterValue(
                                 LaunchConfiguration('battery'), value_type=float),
                              'speed': ParameterValue(
                                 LaunchConfiguration('battery_speed'), value_type=float)}],
                 condition=IfCondition(LaunchConfiguration('mock'))),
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
        ]),
    ])
