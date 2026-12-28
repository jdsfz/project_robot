"""
D 관제 화면 실행.

    ros2 launch robot_console console.launch.py                 # 화면 + 가짜 B 관측
    ros2 launch robot_console console.launch.py fake_observations:=false   # 화면만
    ros2 launch robot_console console.launch.py mock_mode:=a_silent        # A 무응답 시험

실물(Pi) 입력은 뒤에 fake_observations:=false camera_transport:=compressed 를 붙인다 (압축 영상 구독,
가짜 관측 없음. README 「실물(Pi) 연결」). 모의 임무 대신 임무 서버(TCP, 주소는 console.yaml)에 붙으려면
mission_link:=tcp 를 붙인다.

로봇 2대 (접두어 /r1·/r2 토픽을 구독. 가짜 관측은 접두어 없는 공통 토픽 하나에만 낸다):
    ros2 launch robot_console console.launch.py fake_observations:=false \
        robots:=[r1,r2] robot_names:=[R1,R2] robot_prefixes:=[/r1,/r2]

Gazebo 영상·위치까지 보려면 다른 터미널에서 raspbot_bringup sim.launch.py를 띄운다.
브라우저: http://127.0.0.1:8080/
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CONFIG = Path(get_package_share_directory('robot_console')) / 'config' / 'console.yaml'


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('fake_observations', default_value='true',
                              description='가짜 B 관측 발행 노드도 함께 띄울지'),
        DeclareLaunchArgument('scenario', default_value='demo',
                              description='가짜 관측 시나리오 demo|static'),
        DeclareLaunchArgument('mock_mode', default_value='normal',
                              description='모의 C 응답 normal|c_reject|c_silent|a_silent|a_fail'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        # 기본값은 console.yaml과 같은 raw (인자를 안 주면 전과 같은 구독). 모르는 값이면 노드가 시작하지 않는다
        DeclareLaunchArgument('camera_transport', default_value='raw',
                              description='탑재 카메라 수신 방식 raw|compressed (실물 Pi는 compressed)'),
        # 기본 mock은 전과 같다. tcp면 모의 임무를 만들지 않아, 임무 서버가 없을 때 임무가 「수신 전」으로 보인다
        DeclareLaunchArgument('mission_link', default_value='mock',
                              description='임무 연결 mock(모의)|tcp(임무 서버, 주소는 console.yaml)'),
        # 로봇 목록 (작업 29). 세 목록은 같은 길이·순서. 기본값은 console.yaml과 같은 1대(r1, 접두어 없음)다.
        # 값은 [r1,r2]처럼 YAML 목록으로 쓴다. 잘못된 값은 여기서 고치지 않고 노드가 시작을 거부한다 (parse_robots).
        DeclareLaunchArgument('robots', default_value='[r1]',
                              description='로봇 ID 목록. 예: [r1,r2]'),
        DeclareLaunchArgument('robot_names', default_value='[R1]',
                              description='화면에 보일 로봇 이름 목록 (robots와 같은 순서). 예: [R1,R2]'),
        DeclareLaunchArgument('robot_prefixes', default_value="['']",
                              description="로봇별 토픽 접두어 목록. 빈 값('')이면 접두어 없는 토픽. "
                                          '예: [/r1,/r2]'),
        Node(
            package='robot_console', executable='console_node',
            parameters=[str(CONFIG), {
                'mock_mode': LaunchConfiguration('mock_mode'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'camera_transport': LaunchConfiguration('camera_transport'),
                'mission_link': LaunchConfiguration('mission_link'),
                'robots': LaunchConfiguration('robots'),
                'robot_names': LaunchConfiguration('robot_names'),
                'robot_prefixes': LaunchConfiguration('robot_prefixes'),
            }],
            output='screen',
        ),
        Node(
            package='robot_perception', executable='fake_observation_publisher',
            parameters=[{'scenario': LaunchConfiguration('scenario')}],
            condition=IfCondition(LaunchConfiguration('fake_observations')),
            output='screen',
        ),
    ])
