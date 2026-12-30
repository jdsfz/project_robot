"""
실행·설정 낮음 항목 시험 (작업 36).

기대값 출처: _workspace/36_instruction_low_launch.md
  R1 launch 인자를 안 주면 console.yaml 값이 쓰이고 준 인자만 덮는다 (중계 인자 넷. 나머지 다섯은
     test_console_launch.py가 본다).
  R2 설정 오류로 관제 노드가 1로 끝나면 launch도 0이 아닌 값으로 끝난다. Ctrl+C 종료는 전과 같이 0.
  R3 EstopFleet.view는 확인 기한을 단조 시각으로만 잰다 (벽시계 경로 없음).
"""
import contextlib
import os
import shutil
import signal
import subprocess
import sys
import time

import pytest
from robot_console.estop import CONF_UNCONFIRMED, CONF_WAITING, EstopFleet
from test_console_launch import _cli_value, _console_params, _description, LAUNCH

RELAY_ARGS = ('input_link', 'telemetry_version', 'telemetry_host', 'telemetry_port')
DOMAIN = '96'               # 이 패키지 시험이 쓰는 고정 도메인 (test_console_launch.py와 같다)
ESTOP, NONE = 2, 0          # 주행 쪽 safety_monitor 정지 사유: ESTOP=2, NONE=0 (robot-conventions §3)


# --- R1 중계 인자 넷 ------------------------------------------------------

def _relay_yaml(tmp_path):
    """console.yaml 사본에서 중계 값 넷을 바꿔 그 경로를 돌려준다 (그 포트에는 아무도 듣지 않는다)."""
    import yaml
    data = yaml.safe_load((LAUNCH.parents[1] / 'config' / 'console.yaml').read_text())
    data['robot_console']['ros__parameters'].update(
        input_link='telemetry', telemetry_version=2, telemetry_host='localhost',
        telemetry_port=18631)
    path = tmp_path / 'console_relay.yaml'
    path.write_text(yaml.safe_dump(data, allow_unicode=True))
    return str(path)


@contextlib.contextmanager
def _node(files, values):
    """그 파라미터로 실제 ConsoleNode를 띄워 넘기고, 끝나면 중계 수신까지 정리한다."""
    os.environ['ROS_DOMAIN_ID'] = DOMAIN
    import rclpy
    from robot_console.console_node import ConsoleNode
    args = ['--ros-args']
    for path in files:
        args += ['--params-file', path]
    for key, value in values.items():
        args += ['-p', f'{key}:={_cli_value(value)}']
    rclpy.init(args=args + ['-p', 'http_port:=0'])
    node = None
    try:
        node = ConsoleNode()
        yield node
    finally:
        if node is not None:
            if node.relay is not None:
                assert node.relay.close(2.0), '중계 수신 스레드가 끝나지 않음'
            assert node.link.close(2.0), '임무 연결 스레드가 끝나지 않음'
            node.server.shutdown()
            node.server.server_close()
            node.destroy_node()
        rclpy.try_shutdown()


def _relay_settings(node):
    return (node.input_link, node.telemetry_version, node.telemetry_host, node.telemetry_port)


def test_without_arguments_changed_yaml_relay_values_are_used(tmp_path):
    """인자 없이 띄우면 yaml 사본의 바뀐 중계 값(telemetry·2판·주소·포트)이 그대로 쓰인다."""
    _, values = _console_params({})
    assert not set(RELAY_ARGS) & set(values)
    with _node([_relay_yaml(tmp_path)], values) as node:
        got = _relay_settings(node)
        subscriptions = list(node.subscriptions)
    assert got == ('telemetry', 2, 'localhost', 18631)
    assert subscriptions == []          # 2판은 ROS 구독을 만들지 않는다 (console.yaml 설명)


def test_given_relay_arguments_override_changed_yaml(tmp_path):
    """중계 인자를 주면 yaml 사본 값이 아니라 인자 값이 쓰인다."""
    _, values = _console_params({'input_link': 'ros', 'telemetry_version': '1',
                                 'telemetry_host': '127.0.0.1', 'telemetry_port': '18632'})
    with _node([_relay_yaml(tmp_path)], values) as node:
        got = _relay_settings(node)
        topics = {s.topic_name for s in node.subscriptions}
    assert got == ('ros', 1, '127.0.0.1', 18632)
    assert '/odom' in topics            # ros 입력이면 직접 구독한다


def test_only_given_relay_argument_overrides_and_rest_stay_yaml(tmp_path):
    """넷 가운데 하나만 주면 그것만 덮고 나머지 셋은 yaml 사본 값이다."""
    _, values = _console_params({'telemetry_port': '18633'})
    assert set(RELAY_ARGS) & set(values) == {'telemetry_port'}
    with _node([_relay_yaml(tmp_path)], values) as node:
        got = _relay_settings(node)
    assert got == ('telemetry', 2, 'localhost', 18633)


# --- R2 launch 종료 코드 ---------------------------------------------------

def _launch_module():
    import importlib.util
    spec = importlib.util.spec_from_file_location('console_launch', LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize('returncode, shutting_down, failed', [
    (1, False, True),        # 설정 오류로 시작 거부
    (-11, False, True),      # 신호로 죽음
    (0, False, False),       # 스스로 0으로 끝남: 전과 같이 실패로 보지 않는다
    (0, True, False),        # Ctrl+C 뒤 정상 종료
    (-2, True, False),       # launch가 내리는 중이면 종료 코드와 관계없이 실패가 아니다
    (1, True, False),
])
def test_exit_failure_only_for_nonzero_exit_outside_shutdown(returncode, shutting_down, failed):
    """관제 노드가 내려가는 중이 아닐 때 0이 아닌 값으로 끝난 경우만 실패 사유가 나온다."""
    message = _launch_module().exit_failure(returncode, shutting_down)
    assert (message is not None) == failed
    if failed:
        assert str(returncode) in message and '관제 노드' in message


def test_launch_watches_console_node_exit():
    """launch가 console_node와 함께 그 노드의 종료 감시를 등록한다."""
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
    from launch.event_handlers import OnProcessExit
    from launch_ros.actions import Node
    context = LaunchContext()
    made = []
    for entity in _description().entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(context)
        elif isinstance(entity, OpaqueFunction):
            made = entity.execute(context)
    nodes = [a for a in made if isinstance(a, Node)]
    handlers = [a.event_handler for a in made if isinstance(a, RegisterEventHandler)]
    assert len(nodes) == 1 and len(handlers) == 1
    assert isinstance(handlers[0], OnProcessExit)
    assert handlers[0].matches(_exit_event(nodes[0]))


def _exit_event(action):
    from launch.events.process import ProcessExited
    return ProcessExited(action=action, name='console_node', cmd=['console_node'], cwd=None,
                         env=None, pid=1, returncode=1)


# launch 파일의 console_node(관제 노드 + 종료 감시)를 그대로 쓰되 HTTP 포트만 0(빈 포트)으로 바꿔 돌린다.
# 가짜 관측 발행기는 뺀다. 종료 코드는 ros2 launch와 같이 LaunchService.run()의 값이다.
RUNNER = """
import importlib.util, sys
from launch import LaunchDescription, LaunchService
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetLaunchConfiguration
spec = importlib.util.spec_from_file_location('console_launch', sys.argv[1])
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
given = [SetLaunchConfiguration(*a.split(':=', 1)) for a in sys.argv[2:]]
declared = [e for e in module.generate_launch_description().entities
            if isinstance(e, DeclareLaunchArgument)]
service = LaunchService()
service.include_launch_description(LaunchDescription(given + declared + [OpaqueFunction(
    function=module.console_node, kwargs={'extra_parameters': [{'http_port': 0}]})]))
sys.exit(service.run())
"""


def _start_launch(*args):
    env = dict(os.environ, ROS_DOMAIN_ID=DOMAIN, PYTHONUNBUFFERED='1')
    return subprocess.Popen([sys.executable, '-c', RUNNER, str(LAUNCH), *args], env=env,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)


def _finish(proc, timeout=30.0):
    """프로세스가 끝나기를 기다려 (종료 코드, 출력)을 돌려준다. 안 끝나면 죽이고 실패한다."""
    try:
        out, _ = proc.communicate(timeout=timeout)
    except subprocess.TimeoutExpired:
        proc.kill()
        out, _ = proc.communicate()
        pytest.fail(f'launch가 {timeout} s 안에 끝나지 않음:\n{out}')
    return proc.returncode, out


# 잘못된 설정과 노드가 로그에 남기는 사유 (console_node.py의 시작 거부 문구)
BAD_SETTINGS = [
    (['camera_transport:=jpeg'], 'camera_transport'),
    (['robots:=[r1,r2]'], '길이가 다릅니다'),
    (['mission_link:=bogus'], "mission_link='bogus'"),
    (['telemetry_port:=0'], 'telemetry_port=0'),
    (['input_link:=ros', 'telemetry_version:=2'], "input_link='ros'에서는"),
]


@pytest.mark.parametrize('args, reason', BAD_SETTINGS)
def test_bad_setting_ends_launch_with_nonzero_code(args, reason):
    """잘못된 설정으로 관제 노드가 시작을 거부하면 launch가 사유를 내고 0이 아닌 값으로 끝난다."""
    code, out = _finish(_start_launch(*args))
    assert code != 0, out
    assert reason in out, out                      # 노드가 남긴 사유
    assert '종료 코드 1로 끝났습니다' in out, out    # launch가 남긴 사유


def test_real_ros2_launch_command_returns_nonzero_for_bad_setting():
    """실제 ros2 launch 명령도 잘못된 설정에서 0이 아닌 값으로 끝난다 (노드가 포트를 열기 전에 거부)."""
    ros2 = shutil.which('ros2')
    if ros2 is None:
        pytest.skip('ros2 명령이 없음 (ROS 환경을 source하지 않음)')
    env = dict(os.environ, ROS_DOMAIN_ID=DOMAIN)
    done = subprocess.run(
        [ros2, 'launch', str(LAUNCH), 'fake_observations:=false', 'camera_transport:=jpeg'],
        env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=60)
    assert done.returncode != 0, done.stdout
    assert 'camera_transport' in done.stdout


def test_ctrl_c_still_ends_launch_with_zero():
    """정상으로 뜬 뒤 Ctrl+C(SIGINT)로 끝내면 전과 같이 launch가 0으로 끝나고 실패 사유를 내지 않는다."""
    proc = _start_launch()
    lines = []
    deadline = time.monotonic() + 30.0
    signalled = False
    try:
        while time.monotonic() < deadline:
            line = proc.stdout.readline()
            if not line:
                break
            lines.append(line)
            if '관제 화면 http://' in line:       # 노드 시작 로그: 다 떴다
                break
        else:
            pytest.fail('관제 노드가 30 s 안에 뜨지 않음:\n' + ''.join(lines))
        assert proc.poll() is None, ''.join(lines)
        proc.send_signal(signal.SIGINT)
        signalled = True
    finally:
        if not signalled:
            proc.kill()          # 시험이 중간에 실패해도 띄운 프로세스를 남기지 않는다
            proc.wait()
    code, out = _finish(proc)
    out = ''.join(lines) + out
    assert code == 0, out
    assert '끝났습니다' not in out and 'Traceback' not in out, out


# --- R3 비상 정지 확인 기한의 시계 -----------------------------------------

def _inp(code, timeout_s=1.0):
    return {'status': 'ok', 'timeout_s': timeout_s, 'value': {'code': code}}


def test_fleet_view_requires_monotonic_now():
    """EstopFleet.view는 단조 시각 없이 부를 수 없다 (벽시계로 기한을 재는 경로가 없다)."""
    fleet = EstopFleet(['r1'], 1.0)
    with pytest.raises(TypeError):
        fleet.view({'r1': _inp(NONE)}, 1000.0)


@pytest.mark.parametrize('wall', [900.0, 1000.5, 5000.0])
def test_fleet_deadline_ignores_wall_clock(wall):
    """벽시계가 뒤로 가든 크게 뛰든 확인 기한은 켠 뒤 지난 단조 시간(기한 1 s)으로만 정해진다."""
    fleet = EstopFleet(['r1'], 1.0)
    fleet.turn_on(10.0, 1000.0, '갑')
    quiet = {'r1': _inp(NONE)}
    assert fleet.view(quiet, wall, 10.5)['confirmation'] == CONF_WAITING
    assert fleet.view(quiet, wall, 11.5)['confirmation'] == CONF_UNCONFIRMED
