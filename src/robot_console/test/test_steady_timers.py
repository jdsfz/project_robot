"""
주기 타이머의 시계 종류, 벽시계가 뒤로 갈 때의 기한·앞뒤 판정, 종료 신호 처리 시험 (작업 28).

기대값 출처: _workspace/28_instruction_steady_timers_shutdown.md
  R2 타이머는 단조 시계, R3 간격·기한은 단조 시계로 계산, R4 종료 신호에서 traceback 없이 정상 종료하되
  종료 중이 아닌 때의 RCLError는 그대로 드러난다.
"""
import os
import pathlib
import signal
import subprocess
import sys
import time

import pytest
from robot_console.console_state import AutoOffWatch, RequestTracker
from robot_console.estop import CONF_UNCONFIRMED, CONF_WAITING, EstopController

CONFIG = pathlib.Path(__file__).resolve().parents[1] / 'config' / 'console.yaml'
ESTOP, NONE = 2, 0          # 주행 쪽 safety_monitor 정지 사유: ESTOP=2, NONE=0 (robot-conventions §3)


# --- R2 타이머 시계 ------------------------------------------------------

def test_periodic_timers_use_steady_clock():
    """노드의 주기 타이머 3개(0.2·0.1·1.0 s)는 모두 단조 시계로 돈다."""
    os.environ['ROS_DOMAIN_ID'] = '96'
    import rclpy
    from rclpy.clock import ClockType
    from robot_console.console_node import ConsoleNode
    rclpy.init(args=['--ros-args', '--params-file', str(CONFIG), '-p', 'http_port:=0'])
    node = None
    try:
        node = ConsoleNode()
        got = sorted((round(t.timer_period_ns / 1e9, 3), t.clock.clock_type) for t in node.timers)
        assert got == [(0.1, ClockType.STEADY_TIME), (0.2, ClockType.STEADY_TIME),
                       (1.0, ClockType.STEADY_TIME)]
    finally:
        if node is not None:
            node.link.close(2.0)
            node.server.shutdown()
            node.server.server_close()
            node.destroy_node()
        rclpy.try_shutdown()


# --- R3 벽시계가 뒤로 가도 기한·앞뒤가 바뀌지 않는다 ------------------------

def _stop_input(code, timeout=1.0):
    return {'r1': {'status': 'ok', 'timeout_s': timeout, 'value': {'code': code, 'label': 'x'}}}


def test_estop_confirmation_deadline_ignores_wall_clock_step_back():
    """켠 뒤 단조 시간으로 기한(1 s)이 지났으면 벽시계가 2.9 s 뒤로 가 있어도 「확인 안 됨」이다."""
    c = EstopController(1.0)
    c.turn_on(10.0, 1000.0, '갑')
    # 단조 1.5 s 경과, 벽시계는 2.9 s 뒤로 가서 켠 시각보다 앞(998.6)이다
    view = c.view(_stop_input(NONE), 998.6, 11.5)
    assert view['confirmation'] == CONF_UNCONFIRMED
    assert view['on_since'] == 1000.0          # 화면에 보일 시각은 벽시계 그대로


def test_estop_confirmation_deadline_ignores_wall_clock_step_forward():
    """벽시계가 앞으로 뛰어도 단조 시간으로 기한 안이면 아직 「확인 대기」다."""
    c = EstopController(1.0)
    c.turn_on(10.0, 1000.0, '갑')
    assert c.view(_stop_input(NONE), 1005.0, 10.5)['confirmation'] == CONF_WAITING


def test_estop_confirmation_restarts_from_new_turn_on():
    """해제 뒤 다시 켜면 기한은 새로 켠 단조 시각부터 센다."""
    c = EstopController(1.0)
    c.turn_on(10.0, 1000.0, '갑')
    c.turn_off(12.0, 1002.0, '갑')
    assert c.on_since is None
    c.turn_on(20.0, 1010.0, '갑')
    assert c.view(_stop_input(NONE), 1010.5, 20.5)['confirmation'] == CONF_WAITING
    assert c.view(_stop_input(NONE), 1011.5, 21.5)['confirmation'] == CONF_UNCONFIRMED


def test_auto_off_request_sent_after_wall_step_back_is_still_a_request():
    """자동 모드를 본 뒤 벽시계가 뒤로 간 상태에서 보낸 끄기 요청도 요청으로 친다 (단조 시각으로 앞뒤 판단)."""
    w = AutoOffWatch()
    t = RequestTracker(3.0, 10.0)
    w.observe(True, [], 1000.0, t.auto_off_since_now, 10.0)
    t.new('auto_off', '', '갑', 11.0, 998.1)      # 단조로는 1 s 뒤, 벽시계로는 켜짐보다 앞
    w.observe(False, ['operator'], 998.6, t.auto_off_since_now, 11.5)
    assert w.event is None


def test_auto_off_without_request_is_noticed_with_monotonic_time():
    """단조 시각으로 견줄 때도 요청 없이 꺼지면 알림을 남기고, 알림 시각은 벽시계다."""
    w = AutoOffWatch()
    t = RequestTracker(3.0, 10.0)
    t.new('auto_off', '', '갑', 5.0, 1003.0)       # 켜지기 전(단조 5 < 10)에 보낸 요청은 이번 꺼짐과 무관
    w.observe(True, [], 1000.0, t.auto_off_since_now, 10.0)
    w.observe(False, ['estop'], 1002.0, t.auto_off_since_now, 12.0)
    assert w.event == {'wall': 1002.0, 'reasons': ['estop']}


# --- R4 종료 ------------------------------------------------------------

def _rcl_error():
    from robot_console.console_node import RCLError
    return RCLError('failed to initialize wait set: the given context is not valid')


def test_rcl_error_after_shutdown_ends_quietly():
    """context가 닫힌 뒤(ok가 거짓) spin에서 난 RCLError는 종료로 본다."""
    from robot_console.console_node import spin_until_shutdown

    def spin(node, executor):
        raise _rcl_error()
    spin_until_shutdown(object(), spin=spin, ok=lambda: False)


def test_rcl_error_while_running_is_not_swallowed():
    """종료 중이 아닌데(ok가 참) 난 RCLError는 삼키지 않고 그대로 올린다."""
    from robot_console.console_node import RCLError, spin_until_shutdown

    def spin(node, executor):
        raise _rcl_error()
    with pytest.raises(RCLError, match='context is not valid'):
        spin_until_shutdown(object(), spin=spin, ok=lambda: True)


def test_spin_gets_the_given_executor():
    """받은 실행기를 그대로 spin에 넘긴다 (main이 노드보다 먼저 만든 실행기)."""
    from robot_console.console_node import spin_until_shutdown
    seen = []
    spin_until_shutdown('노드', '실행기', spin=lambda node, executor: seen.append((node, executor)))
    assert seen == [('노드', '실행기')]


def test_shutdown_exceptions_end_quietly_and_other_errors_propagate():
    """Ctrl+C·외부 종료는 조용히 끝나고, 그 밖의 오류는 종료 뒤에 났더라도 그대로 올라온다."""
    from rclpy.executors import ExternalShutdownException
    from robot_console.console_node import spin_until_shutdown

    def raiser(exc):
        def spin(node, executor):
            raise exc
        return spin
    spin_until_shutdown(object(), spin=raiser(KeyboardInterrupt()), ok=lambda: True)
    spin_until_shutdown(object(), spin=raiser(ExternalShutdownException()), ok=lambda: False)
    with pytest.raises(ValueError):
        spin_until_shutdown(object(), spin=raiser(ValueError('x')), ok=lambda: False)


@pytest.mark.parametrize('signum', [signal.SIGINT, signal.SIGTERM])
def test_node_process_exits_cleanly_on_signal(signum):
    """실제 노드 프로세스가 SIGINT·SIGTERM에서 traceback 없이 종료 코드 0으로 끝난다."""
    env = dict(os.environ, ROS_DOMAIN_ID='96')
    proc = subprocess.Popen(
        [sys.executable, '-c', 'from robot_console.console_node import main; main()',
         '--ros-args', '--params-file', str(CONFIG), '-p', 'http_port:=0'],
        env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    lines = []
    try:
        for line in proc.stdout:          # 시작 로그가 나오면 spin에 들어간 것이다
            lines.append(line)
            if '관제 화면 http://' in line:
                break
        assert lines and '관제 화면 http://' in lines[-1], ''.join(lines)   # 뜨지도 않고 끝난 것은 통과가 아니다
        assert proc.poll() is None, ''.join(lines)
        time.sleep(1.0)                   # 타이머·구독이 돌고 있는 상태에서 내린다
        proc.send_signal(signum)
        rest, _ = proc.communicate(timeout=20)
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.communicate()
    text = ''.join(lines) + rest
    assert 'Traceback' not in text, text
    assert proc.returncode == 0, text
