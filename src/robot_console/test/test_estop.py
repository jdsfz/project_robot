"""작업 12 비상 정지 시험: 순수 로직(ROS 없음), HTTP, 실제 노드의 publish."""
from http.client import HTTPConnection
from http.server import ThreadingHTTPServer
import json
import os
import threading
import time

import pytest

from robot_console.estop import (
    CONF_CONFIRMED, CONF_NONE, CONF_OTHER, CONF_UNCONFIRMED, CONF_WAITING, confirmation,
    EstopController)
from robot_console.web_api import make_handler

# --- 순수 로직 (R3·R4·R5·R6) ------------------------------------------------


def test_nothing_is_sent_at_start():
    """시작했을 때와 그냥 시간이 흐를 때 아무것도 내지 않는다 (R1)."""
    c = EstopController(1.0)
    assert c.due(100.0, 1000.0) == []
    assert c.on is False and c.log == []


def test_on_publishes_true_immediately_and_repeats_each_second():
    c = EstopController(1.0)
    assert c.turn_on(10.0, 1000.0, '운영자') == [True]
    assert c.due(10.5, 1000.5) == []            # 주기 전
    assert c.due(11.0, 1001.0) == [True]
    assert c.due(11.5, 1001.5) == []
    assert c.due(12.0, 1002.0) == [True]
    assert c.view({}, 1002.0)['last_on'] == 1002.0


def test_pressing_on_again_keeps_first_since_and_restarts_period():
    c = EstopController(1.0)
    c.turn_on(10.0, 1000.0, 'a')
    c.turn_on(10.4, 1000.4, 'a')
    assert c.on_since_wall == 1000.0
    assert c.due(11.0, 1001.0) == []            # 다시 눌러 주기가 늦춰짐
    assert c.due(11.4, 1001.4) == [True]


def test_off_publishes_false_once_and_stops_repeating():
    c = EstopController(1.0)
    c.turn_on(10.0, 1000.0, 'a')
    assert c.turn_off(10.2, 1000.2, 'a') == [False]
    assert all(c.due(10.2 + k, 1000.2 + k) == [] for k in range(1, 6))
    assert c.on is False and c.last_off_wall == 1000.2


def test_off_without_on_still_publishes_one_false():
    """다른 곳에서 켠 것을 풀 때처럼 D가 켜지 않았어도 해제는 한 번 낸다."""
    c = EstopController(1.0)
    assert c.turn_off(1.0, 2.0, 'a') == [False]


def test_log_keeps_kind_operator_and_time_newest_first_in_view():
    c = EstopController(1.0)
    c.turn_on(1.0, 100.0, '갑')
    c.turn_off(2.0, 101.0, '을')
    log = c.view({}, 101.0)['log']
    assert [(x['kind'], x['operator'], x['wall']) for x in log] == [
        ('off', '을', 101.0), ('on', '갑', 100.0)]
    assert '비상 정지 해제' in log[0]['label'] and '로봇에 직접' in log[0]['label']


def _inp(code, status='ok', timeout=1.0):
    return {'status': status, 'timeout_s': timeout, 'value': None if status == 'never' else
            {'code': code, 'label': 'x'}}


def test_confirmation_stages():
    estop, none = 2, 0
    assert confirmation(True, 100.0, {'r1': _inp(estop)}, 100.2) == CONF_CONFIRMED
    assert confirmation(True, 100.0, {'r1': _inp(none)}, 100.5) == CONF_WAITING
    assert confirmation(True, 100.0, {'r1': _inp(none)}, 101.5) == CONF_UNCONFIRMED
    # 단절·수신 전인 입력은 확인으로 치지 않는다
    assert confirmation(True, 100.0, {'r1': _inp(estop, 'stale')}, 101.5) == CONF_UNCONFIRMED
    assert confirmation(True, 100.0, {'r1': _inp(0, 'never')}, 101.5) == CONF_UNCONFIRMED
    # D가 켜지 않았는데 A가 비상 정지: 다른 곳에서 켠 것
    assert confirmation(False, None, {'r1': _inp(estop)}, 100.0) == CONF_OTHER
    assert confirmation(False, None, {'r1': _inp(none)}, 100.0) == CONF_NONE


def test_confirmation_needs_all_robots():
    two = {'r1': _inp(2), 'r2': _inp(0)}
    assert confirmation(True, 100.0, two, 100.2) == CONF_WAITING
    assert confirmation(True, 100.0, two, 102.0) == CONF_UNCONFIRMED


# --- HTTP (R9) -------------------------------------------------------------


class _Log:
    def error(self, text):
        self.last = text


class _Node:
    page = b''
    max_body_bytes = 4096
    body_read_timeout = 0.5

    def __init__(self):
        self.calls = []

    def get_logger(self):
        return _Log()

    def set_estop(self, on, operator, t_recv=None, robot=None):
        if operator is not None and not isinstance(operator, str):
            raise ValueError('operator')
        self.calls.append((on, operator, t_recv))
        return {'on': on, 'operator': operator or 'D', 'latency_ms': 0.1}


@pytest.fixture
def server():
    node = _Node()
    srv = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(node))
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    yield node, srv.server_address[1]
    srv.shutdown()
    srv.server_close()


def _post(port, obj, path='/api/estop'):
    body = json.dumps(obj).encode()
    conn = HTTPConnection('127.0.0.1', port, timeout=3)
    conn.request('POST', path, body, {'Content-Type': 'application/json'})
    r = conn.getresponse()
    out = (r.status, json.loads(r.read() or b'null'))
    conn.close()
    return out


@pytest.mark.parametrize('body', [{}, {'on': 'true'}, {'on': 1}, {'on': 0}, {'on': None},
                                  {'on': 'on', 'operator': 'x'}])
def test_on_not_bool_is_400_and_nothing_published(server, body):
    node, port = server
    code, data = _post(port, body)
    assert code == 400 and 'on' in data['error']
    assert node.calls == []


@pytest.mark.parametrize('value', [True, False])
def test_on_bool_is_200(server, value):
    node, port = server
    code, data = _post(port, {'on': value, 'operator': '홍'})
    assert code == 200 and data['on'] is value
    assert node.calls[0][:2] == (value, '홍') and node.calls[0][2] is not None   # 수신 시각 전달


def test_estop_needs_json_content_type(server):
    node, port = server
    conn = HTTPConnection('127.0.0.1', port, timeout=3)
    conn.request('POST', '/api/estop', b'{"on": true}', {'Content-Type': 'text/plain'})
    assert conn.getresponse().status == 415
    assert node.calls == []


# --- 실제 노드: 구독자로 본 publish (R1·R3·R4·R8) --------------------------------

@pytest.fixture(scope='module')
def ros_node():
    os.environ['ROS_DOMAIN_ID'] = '98'
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import Bool
    from robot_console.console_node import ConsoleNode
    rclpy.init(args=['--ros-args', '-p', 'http_port:=0'])
    node = ConsoleNode()
    got = []
    probe = rclpy.create_node('estop_probe')
    probe.create_subscription(
        Bool, '/safety/estop', lambda m: got.append((time.monotonic(), m.data)), 10)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    ex.add_node(probe)
    stop = threading.Event()

    def spin():
        while not stop.is_set():
            ex.spin_once(timeout_sec=0.02)
    t = threading.Thread(target=spin, daemon=True)
    t.start()
    time.sleep(1.0)    # 연결 대기
    yield node, got
    stop.set()
    t.join(2)
    node.server.shutdown()
    node.server.server_close()
    node.destroy_node()
    probe.destroy_node()
    rclpy.try_shutdown()


def test_node_estop_on_repeat_off_once(ros_node):
    node, got = ros_node
    time.sleep(1.5)
    assert got == []                                  # 시작해서 지금까지 아무것도 내지 않음
    t0 = time.monotonic()
    out = node.set_estop(True, '시험', t0)
    time.sleep(0.3)
    assert [v for _, v in got] == [True]              # 켬은 바로 True 하나
    assert out['latency_ms'] is not None and out['latency_ms'] < 100
    end = time.monotonic() + 8.0     # 부하가 있어도 3번째 True까지 기다린다 (주기는 아래서 따로 본다)
    while len(got) < 4 and time.monotonic() < end:
        time.sleep(0.1)
    trues = [v for _, v in got]
    assert trues.count(True) >= 3 and set(trues) == {True}   # 1 s마다 반복
    gaps = [b[0] - a[0] for a, b in zip(got[1:], got[2:])]
    assert all(0.7 < g < 1.5 for g in gaps)
    node.set_estop(False, '시험')
    time.sleep(0.4)
    n = len(got)
    assert got[-1][1] is False and [v for _, v in got].count(False) == 1
    time.sleep(2.2)
    assert len(got) == n                              # 해제 뒤 더 내지 않음


def test_node_estop_works_with_default_c_link_and_state_key(ros_node):
    """C 연결과 무관하게 동작하고 /api/state에 estop 키가 더해진다 (R7·R8)."""
    node, _ = ros_node
    s = node.state()
    assert s['estop']['sending'] is False and s['estop']['confirmation'] == 'none'
    assert isinstance(s['estop']['log'], list)
    assert 'requests' in s and s['estop']['robots'] == ['r1']
    with pytest.raises(ValueError):
        node.set_estop('true', 'x')
