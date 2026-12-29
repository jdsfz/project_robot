"""
D 관제 화면 실행.

    ros2 launch robot_console console.launch.py                 # 화면 + 가짜 B 관측
    ros2 launch robot_console console.launch.py fake_observations:=false   # 화면만
    ros2 launch robot_console console.launch.py mock_mode:=a_silent        # A 무응답 시험

실물(Pi) 입력은 뒤에 fake_observations:=false camera_transport:=compressed 를 붙인다 (압축 영상 구독,
가짜 관측 없음. README 「실물(Pi) 연결」). 모의 임무 대신 임무 서버(TCP, 주소는 console.yaml)에 붙으려면
mission_link:=tcp 를 붙인다.

camera_transport·mission_link·robots·robot_names·robot_prefixes와 input_link·telemetry_version·
telemetry_host·telemetry_port는 준 경우에만 노드에 넘긴다. 안 주면 console.yaml의 값이 쓰인다 (작업 30 R2).

입력을 중계 2판(CTM2)으로 받기 (ROS 구독·발행 없음, 비상 정지도 중계 경유. README 「중계 입력」):
    ros2 launch robot_console console.launch.py fake_observations:=false \
        input_link:=telemetry telemetry_version:=2

로봇 2대 (접두어 /r1·/r2 토픽을 구독. 가짜 관측은 접두어 없는 공통 토픽 하나에만 낸다):
    ros2 launch robot_console console.launch.py fake_observations:=false \
        robots:=[r1,r2] robot_names:=[R1,R2] robot_prefixes:=[/r1,/r2]

Gazebo 영상·위치까지 보려면 다른 터미널에서 raspbot_bringup sim.launch.py를 띄운다.
브라우저: http://127.0.0.1:8080/
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from robot_console.console_state import check_string_list
import yaml

CONFIG = Path(get_package_share_directory('robot_console')) / 'config' / 'console.yaml'
# console.yaml에 같은 이름 값이 있는 인자. 준 경우에만 노드에 넘기고, 안 주면(빈 값) yaml 값을 그대로 둔다 (작업 30 R2)
YAML_BACKED = ('camera_transport', 'mission_link', 'robots', 'robot_names', 'robot_prefixes',
               'input_link', 'telemetry_version', 'telemetry_host', 'telemetry_port')
FROM_YAML = '안 주면 console.yaml 값'
ROBOT_LISTS = ('robots', 'robot_names', 'robot_prefixes')


def console_node(context):
    """
    인자를 준 것만 덮어쓰는 값으로 넘겨 console_node를 만든다.

    로봇 목록 인자가 문자열 목록이 아니면 노드를 띄우지 않고 사유(ValueError)로 launch를 끝낸다.
    노드도 같은 검사를 하지만, 노드만 죽으면 ros2 launch가 0으로 끝나고 [r1,2]처럼 섞인 목록은
    launch_ros의 영어 형 오류만 나오기 때문에 여기서 먼저 본다 (작업 30 R1).
    """
    overrides = {
        'mock_mode': LaunchConfiguration('mock_mode'),
        'use_sim_time': LaunchConfiguration('use_sim_time'),
    }
    for name in YAML_BACKED:
        text = LaunchConfiguration(name).perform(context)
        if text == '':
            continue
        if name in ROBOT_LISTS:
            try:
                value = yaml.safe_load(text)
            except yaml.YAMLError:
                value = text                 # 대괄호를 닫지 않은 값 등: 받은 글자 그대로 사유에 보인다
            check_string_list(name, value)
        overrides[name] = LaunchConfiguration(name)
    return [Node(
        package='robot_console', executable='console_node',
        parameters=[str(CONFIG), overrides],
        output='screen',
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('fake_observations', default_value='true',
                              description='가짜 B 관측 발행 노드도 함께 띄울지'),
        DeclareLaunchArgument('scenario', default_value='demo',
                              description='가짜 관측 시나리오 demo|static'),
        DeclareLaunchArgument('mock_mode', default_value='normal',
                              description='모의 C 응답 normal|c_reject|c_silent|a_silent|a_fail'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        # 아래 다섯 인자의 기본값은 빈 값(= 안 줌)이다. 모르는 값·잘못된 목록이면 노드가 시작하지 않는다
        DeclareLaunchArgument('camera_transport', default_value='',
                              description='탑재 카메라 수신 방식 raw|compressed (실물 Pi는 compressed). '
                                          f'{FROM_YAML}(raw)'),
        # tcp면 모의 임무를 만들지 않아, 임무 서버가 없을 때 임무가 「수신 전」으로 보인다
        DeclareLaunchArgument('mission_link', default_value='',
                              description='임무 연결 mock(모의)|tcp(임무 서버, 주소는 console.yaml). '
                                          f'{FROM_YAML}(mock)'),
        # 로봇 목록 (작업 29). 세 목록은 같은 길이·순서. 값은 [r1,r2]처럼 YAML 목록으로 쓴다.
        # 목록 형식이 틀리면 launch가 사유를 내고 끝나고(check_string_list), 길이·ID·접두어 오류는
        # 노드가 시작을 거부한다(parse_robots). 어느 쪽도 값을 고쳐 받지 않는다.
        DeclareLaunchArgument('robots', default_value='',
                              description=f'로봇 ID 목록. 예: [r1,r2]. {FROM_YAML}(1대 r1)'),
        DeclareLaunchArgument('robot_names', default_value='',
                              description='화면에 보일 로봇 이름 목록 (robots와 같은 순서). 예: [R1,R2]. '
                                          f'{FROM_YAML}(R1)'),
        DeclareLaunchArgument('robot_prefixes', default_value='',
                              description="로봇별 토픽 접두어 목록. 빈 값('')이면 접두어 없는 토픽. "
                                          f'예: [/r1,/r2]. {FROM_YAML}(접두어 없음)'),
        # 입력 경로 (작업 33 R1). 값 검사는 노드가 한다: 모르는 값·조합이면 노드가 시작하지 않는다
        DeclareLaunchArgument('input_link', default_value='',
                              description='입력 경로 ros(직접 구독)|telemetry(중계 TCP). '
                                          f'{FROM_YAML}(ros)'),
        DeclareLaunchArgument('telemetry_version', default_value='',
                              description='중계 전문 판 1(CTM1)|2(CTM2: 지도·CCTV·비상 정지도 중계 경유). '
                                          f'2는 input_link:=telemetry일 때만. {FROM_YAML}(1)'),
        DeclareLaunchArgument('telemetry_host', default_value='',
                              description=f'중계 주소. {FROM_YAML}(127.0.0.1)'),
        DeclareLaunchArgument('telemetry_port', default_value='',
                              description=f'중계 포트 1~65535. {FROM_YAML}(18766)'),
        OpaqueFunction(function=console_node),
        Node(
            package='robot_perception', executable='fake_observation_publisher',
            parameters=[{'scenario': LaunchConfiguration('scenario')}],
            condition=IfCondition(LaunchConfiguration('fake_observations')),
            output='screen',
        ),
    ])
