"""
PC 한 대에서 로봇(Pi 5)과 고정 CCTV(Pi 4)를 보는 관제 실행.

기본은 PC에 C 중계(telemetry_server)와 D 화면(console_node) 두 개만 띄운다. Pi 쪽은 띄우지 않는다.
로봇 입력 다섯 가지는 C 중계를 거치고, CCTV 영상과 CCTV 인식 결과는 D가 직접 구독한다.

[주의] C 임의, 다른 파트 미합의. 실물에서 확인한 것이 아니다.
[주의] 보기 전용이 아니다. D 화면의 비상 정지 켬·해제는 C를 거치지 않고 로봇(A)으로 바로 나가고, C 임무 노드가
       따로 떠 있으면 출동 승인·취소·모드 요청도 실제로 전달된다.

  ros2 launch robot_mission pi_monitor.launch.py
  ros2 launch robot_mission pi_monitor.launch.py cctv:=false http_port:=8081

띄우지 않는 것: 가짜 입력, 모터·주행, C 임무 노드(mission_node), B 인식. 필요하면 따로 띄운다 (TELEMETRY.md).

전문 판과 로봇 (고정)
  C 중계는 늘 CTM1, 로봇 r1 하나로 띄운다. D 기본 수신 설정과 맞춘다. 셸에 C_TELEMETRY_VERSION=2 나
  C_TELEMETRY_ROBOTS=r1,r2 가 남아 있어도 이 launch의 중계에는 쓰이지 않는다. CTM2·2대는 이 launch로 띄울 수 없다.

인자
  http_port       D 화면 포트 (127.0.0.1, 기본 8080)
  telemetry_port  C 중계 포트 (127.0.0.1, 기본 18766)
  mission_port    따로 띄운 C 임무 노드의 TCP 포트 (127.0.0.1, 기본 8765). 없으면 D 임무 칸은 「수신 전」
  cctv            true면 D가 CCTV 압축 영상과 CCTV 인식 결과를 직접 구독한다 (기본 true)
  devices         true면 중계 준비 후 C 장비 조회를 함께 시작한다 (기본 false, Pi 응답기는 별도)

시작·종료 순서
  D는 이 launch가 띄운 중계가 포트를 연 뒤에만 뜬다. 포트가 이미 쓰이면 중계가 끝나고 launch도 실패(종료 코드 1)로
  끝나므로, D가 같은 포트의 다른 서버에 붙지 않는다. 둘 중 하나라도 먼저 끝나면 나머지도 끄고 실패로 끝난다.
"""

import os
import re

# launch / launch_ros are imported inside the functions that need them (same as
# mission.launch.py), so plan() can be checked by plain pytest without a sourced ROS.

LOCALHOST = '127.0.0.1'
READY_TIMEOUT_SEC = 20.0        # C 임의: 중계가 이 시간 안에 준비되지 않으면 실패
# D 정식 수신기의 기본 설정은 CTM1이고, CTM1은 r1 하나만 나른다. 셸 값보다 우선한다.
TELEMETRY_VERSION = '1'
TELEMETRY_ROBOTS = 'r1'
CCTV_TOPIC = '/cctv/image_raw/compressed'
CCTV_OBSERVATIONS_TOPIC = '/perception/cctv/observations'


class PiMonitorFailed(RuntimeError):
    """A needed process ended or never became ready; makes `ros2 launch` exit non-zero."""


def _port(name, value):
    if not re.fullmatch(r'[1-9][0-9]{0,4}', value) or int(value) > 65535:
        raise ValueError(f'{name} must be 1-65535, got {value!r}')
    return int(value)


def plan(console_yaml, *, http_port='8080', telemetry_port='18766', mission_port='8765',
         cctv='true'):
    """Return (server, console) as launch_ros Node arguments. ValueError on a bad argument."""
    ports = {'http_port': _port('http_port', http_port),
             'telemetry_port': _port('telemetry_port', telemetry_port),
             'mission_port': _port('mission_port', mission_port)}
    if len(set(ports.values())) != len(ports):
        raise ValueError(f'ports must differ: {ports}')
    if cctv not in ('true', 'false'):
        raise ValueError(f'cctv must be true or false, got {cctv!r}')
    on = cctv == 'true'
    server = {
        'package': 'robot_mission', 'executable': 'telemetry_server',
        'parameters': [{'use_sim_time': False, 'camera_transport': 'compressed'}],
        # additional_env wins over the inherited environment, so leftovers have no effect.
        'additional_env': {'C_TELEMETRY_PORT': str(ports['telemetry_port']),
                           'C_TELEMETRY_VERSION': TELEMETRY_VERSION,
                           'C_TELEMETRY_ROBOTS': TELEMETRY_ROBOTS},
    }
    console = {
        'package': 'robot_console', 'executable': 'console_node',
        'parameters': [console_yaml, {
            'use_sim_time': False,
            'http_host': LOCALHOST, 'http_port': ports['http_port'],
            'input_link': 'telemetry',
            'telemetry_host': LOCALHOST, 'telemetry_port': ports['telemetry_port'],
            'mission_link': 'tcp',
            'mission_tcp_host': LOCALHOST, 'mission_tcp_port': ports['mission_port'],
            'camera_transport': 'compressed', 'camera_reliability': 'best_effort',
            'cctv_transport': 'compressed',
            'cctv_topic': CCTV_TOPIC if on else '',
            'cctv_observations_topic': CCTV_OBSERVATIONS_TOPIC if on else '',
        }],
    }
    return server, console


class ReadyWatch:
    """
    Tells once when our own telemetry_server printed 'PI_TELEMETRY_READY <port>' on stdout.

    The server prints it only after bind() and its subscriptions succeeded, so a foreign server
    on the same port can never look ready. A server too old to know camera_transport never
    prints it. Output may arrive in pieces; only whole lines are checked.
    """

    def __init__(self, port):
        self._line = f'PI_TELEMETRY_READY {port}'.encode()
        self._tail = b''
        self.ready = False

    def feed(self, data):
        """Return True exactly once, when the ready line is first seen."""
        *lines, self._tail = (self._tail + data).split(b'\n')
        if self.ready or self._line not in [line.rstrip(b'\r') for line in lines]:
            return False
        self.ready = True
        return True


def exit_error(name, returncode, shutting_down):
    """Message when a process ended on its own (any code), else None."""
    return None if shutting_down else f'{name} ended on its own (exit code {returncode})'


def _on_exit(event, context, name):
    message = exit_error(name, event.returncode, context.is_shutdown)
    if message:
        raise PiMonitorFailed(message)  # launch logs it, stops the rest and returns 1


def _launch(context):
    from ament_index_python.packages import get_package_share_directory
    from launch.actions import OpaqueFunction, RegisterEventHandler, TimerAction
    from launch.event_handlers import OnProcessExit, OnProcessIO
    from launch_ros.actions import Node

    args = {name: context.launch_configurations[name]
            for name in ('http_port', 'telemetry_port', 'mission_port', 'cctv')}
    console_yaml = os.path.join(get_package_share_directory('robot_console'),
                                'config', 'console.yaml')
    server_spec, console_spec = plan(console_yaml, **args)
    server = Node(output='screen', **server_spec)
    console = Node(output='screen', **console_spec)
    watch = ReadyWatch(int(args['telemetry_port']))

    def on_stdout(event):
        if not watch.feed(event.text):
            return None
        actions = [console]
        if context.launch_configurations.get('devices') == 'true':
            actions.append(Node(package='robot_mission', executable='device_monitor',
                                output='screen'))
        return actions

    def check_ready(_context):
        if not watch.ready:
            raise PiMonitorFailed(f'telemetry_server not ready in {READY_TIMEOUT_SEC:g} s '
                                  '(old robot_mission install?)')

    print(f'[pi_monitor] C 중계 CTM{TELEMETRY_VERSION}, 로봇 {TELEMETRY_ROBOTS} 고정 '
          '(셸의 C_TELEMETRY_VERSION·C_TELEMETRY_ROBOTS는 쓰지 않음)', flush=True)
    print(f'[pi_monitor] {args} — 화면 http://{LOCALHOST}:{args["http_port"]}/ '
          '(비상 정지 켬·해제는 A로 바로 나감)', flush=True)
    return [
        RegisterEventHandler(OnProcessIO(target_action=server, on_stdout=on_stdout)),
        RegisterEventHandler(OnProcessExit(
            target_action=server, on_exit=lambda e, c: _on_exit(e, c, 'telemetry_server'))),
        RegisterEventHandler(OnProcessExit(
            target_action=console, on_exit=lambda e, c: _on_exit(e, c, 'console_node'))),
        TimerAction(period=READY_TIMEOUT_SEC, actions=[OpaqueFunction(function=check_ready)]),
        server,
    ]


def generate_launch_description():
    """Declare the arguments; the two nodes are decided in plan() at launch time."""
    from launch import LaunchDescription
    from launch.actions import DeclareLaunchArgument, OpaqueFunction
    return LaunchDescription([
        DeclareLaunchArgument('http_port', default_value='8080',
                              description='D 화면 포트 (127.0.0.1)'),
        DeclareLaunchArgument('telemetry_port', default_value='18766',
                              description='C 중계 포트 (127.0.0.1)'),
        DeclareLaunchArgument('mission_port', default_value='8765',
                              description='따로 띄운 C 임무 노드의 TCP 포트 (127.0.0.1)'),
        DeclareLaunchArgument('cctv', default_value='true', choices=['true', 'false'],
                              description='D가 CCTV 압축 영상·인식 결과를 직접 구독할지'),
        DeclareLaunchArgument('devices', default_value='false', choices=['true', 'false'],
                              description='C 장비 조회를 함께 실행할지'),
        OpaqueFunction(function=_launch),
    ])
