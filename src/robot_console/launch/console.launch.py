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

관제 노드가 스스로 0이 아닌 값으로 끝나면(설정 오류로 시작 거부 등) 함께 띄운 것을 내리고 ros2 launch도
1로 끝난다 (작업 36 R2). Ctrl+C로 끝낼 때는 전과 같이 0이다.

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
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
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


class ConsoleNodeFailed(RuntimeError):
    """관제 노드가 스스로 0이 아닌 값으로 끝났다. launch가 사유를 내고 1로 끝나게 하는 예외."""


def exit_failure(returncode, shutting_down):
    """
    관제 노드 종료가 launch를 실패로 끝낼 일이면 사유 문구를, 아니면 None을 돌려준다.

    launch가 이미 내려가는 중(Ctrl+C 등)이면 종료 코드와 관계없이 실패로 보지 않는다. 노드가 스스로
    0으로 끝난 것도 실패가 아니다 (전과 같이 launch는 그대로 둔다).
    """
    if shutting_down or returncode == 0:
        return None
    return (f'관제 노드(console_node)가 종료 코드 {returncode}로 끝났습니다. '
            '사유는 위 노드 로그에 있습니다. launch를 끝냅니다')


def _on_console_exit(event, context):
    message = exit_failure(event.returncode, context.is_shutdown)
    if message:
        raise ConsoleNodeFailed(message)   # launch가 사유를 적고 나머지를 내린 뒤 1로 끝난다


def console_node(context, extra_parameters=()):
    """
    인자를 준 것만 덮어쓰는 값으로 넘겨 console_node와 그 종료 감시를 만든다.

    extra_parameters는 맨 뒤에 덧붙일 파라미터(dict)들이다. 시험이 HTTP 포트를 바꿔 띄울 때만 쓴다.

    로봇 목록 인자가 문자열 목록이 아니면 노드를 띄우지 않고 사유(ValueError)로 launch를 끝낸다.
    노드도 같은 검사를 하지만, [r1,2]처럼 섞인 목록은 launch_ros의 영어 형 오류만 나오기 때문에
    여기서 먼저 본다 (작업 30 R1).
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
    node = Node(
        package='robot_console', executable='console_node',
        parameters=[str(CONFIG), overrides, *extra_parameters],
        output='screen',
    )
    # 노드만 죽고 ros2 launch가 0으로 끝나지 않게 한다 (작업 36 R2)
    return [node, RegisterEventHandler(OnProcessExit(target_action=node,
                                                     on_exit=_on_console_exit))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('fake_observations', default_value='true',
                              description='가짜 B 관측 발행 노드도 함께 띄울지'),
        DeclareLaunchArgument('scenario', default_value='demo',
                              description='가짜 관측 시나리오 demo|static'),
        DeclareLaunchArgument('mock_mode', default_value='normal',
                              description='모의 C 응답 normal|c_reject|c_silent|a_silent|a_fail'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        # 아래 인자들(YAML_BACKED)의 기본값은 빈 값(= 안 줌)이다. 모르는 값·잘못된 목록이면 노드가 시작하지 않는다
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
