"""
작업 31 로봇별 비상 정지 시험: 순수 로직(EstopFleet), HTTP 대상 전달·거부, 실제 노드의 토픽, 화면 함수.

기대값은 작업 31 지시의 R1~R9에서 가져온다. 순수 로직은 가상 시계로 본다.
화면 함수는 index.html에서 꺼내 node로 돌린다 (test_robot_tags와 같은 방식).
"""
from http.client import HTTPConnection
from http.server import ThreadingHTTPServer
import json
import os
import pathlib
import shutil
import subprocess
import threading
import time

import pytest

from robot_console.estop import (
    CONF_CONFIRMED, CONF_NONE, CONF_OTHER, CONF_UNCONFIRMED, CONF_WAITING, EstopController,
    EstopFleet, overall_confirmation)
from robot_console.web_api import make_handler

ESTOP, NONE = 2, 0      # 주행 쪽 safety_monitor 정지 사유 코드 (REASON_ESTOP, REASON_NONE)


def _inp(code, status='ok', timeout=1.0):
    return {'status': status, 'timeout_s': timeout,
            'value': None if status == 'never' else {'code': code, 'label': 'x'}}


def _fleet():
    return EstopFleet(['r1', 'r2'], 1.0)


# --- 순수 로직: 켬·반복·해제 (R2·R3) ---------------------------------------

def test_nothing_is_sent_at_start_for_any_robot():
    """시작하고 시간이 흘러도 어느 로봇에도 내지 않는다."""
    f = _fleet()
    assert f.due(100.0, 1000.0) == []
    assert f.sending_robots() == [] and f.log == []


def test_one_robot_on_publishes_and_repeats_only_for_that_robot():
    """R2: r2만 켜면 r2에만 True가 바로 나가고 1 s마다 r2에만 반복된다. r1에는 아무것도 없다."""
    f = _fleet()
    assert f.turn_on(10.0, 1000.0, '갑', 'r2') == [('r2', True)]
    assert f.due(10.5, 1000.5) == []
    assert f.due(11.0, 1001.0) == [('r2', True)]
    assert f.due(12.0, 1002.0) == [('r2', True)]
    assert f.sending_robots() == ['r2']
    assert f.units['r1'].on is False and f.units['r1'].last_on_wall is None


def test_one_robot_off_publishes_false_only_for_that_robot():
    """R2: r2 해제는 r2에만 False 한 번이고 반복이 멈춘다. 켜 둔 r1은 계속 반복한다."""
    f = _fleet()
    f.turn_on(10.0, 1000.0, '갑')
    assert f.turn_off(10.2, 1000.2, '갑', 'r2') == [('r2', False)]
    assert f.due(11.0, 1001.0) == [('r1', True)]
    assert f.due(12.0, 1002.0) == [('r1', True)]
    assert f.sending_robots() == ['r1']


def test_one_robot_off_without_on_still_publishes_one_false():
    """관제가 켜지 않은 로봇도 해제는 한 번 낸다 (다른 곳에서 켠 것을 풀 수 있게)."""
    f = _fleet()
    assert f.turn_off(1.0, 2.0, '갑', 'r1') == [('r1', False)]
    assert f.due(5.0, 6.0) == []


def test_all_on_turns_every_robot_on_and_keeps_earlier_on_time():
    """R3: r2만 켠 뒤 전부 켬 → r1·r2 모두 True·반복, r2의 켠 시각은 그대로."""
    f = _fleet()
    f.turn_on(10.0, 1000.0, '갑', 'r2')
    assert f.turn_on(13.0, 1003.0, '갑') == [('r1', True), ('r2', True)]
    assert f.units['r2'].on_since == 10.0 and f.units['r2'].on_since_wall == 1000.0
    assert f.units['r1'].on_since == 13.0
    assert f.due(14.0, 1004.0) == [('r1', True), ('r2', True)]
    view = f.view({'r1': _inp(ESTOP), 'r2': _inp(ESTOP)}, 1004.0, 14.0)
    assert view['on_since'] == 1000.0          # 전체 값은 가장 먼저 켠 시각
    assert view['per_robot']['r1']['on_since'] == 1003.0


def test_all_off_publishes_false_once_to_every_robot_even_if_off():
    """R3: 전부 해제는 꺼져 있던 로봇에도 False를 한 번씩 내고 반복을 멈춘다."""
    f = _fleet()
    f.turn_on(10.0, 1000.0, '갑', 'r2')
    assert f.turn_off(11.0, 1001.0, '갑') == [('r1', False), ('r2', False)]
    assert all(f.due(11.0 + k, 1001.0 + k) == [] for k in range(1, 5))
    assert f.sending_robots() == []


@pytest.mark.parametrize('bad', ['r3', '', 'R2', 2, 0, True, ['r2'], {'id': 'r2'}])
def test_unknown_or_non_string_target_is_refused_without_change(bad):
    """R1: 모르는 ID·문자열이 아닌 값은 ValueError이고 켬 상태·기록이 바뀌지 않는다."""
    f = _fleet()
    for call in (f.turn_on, f.turn_off):
        with pytest.raises(ValueError):
            call(10.0, 1000.0, '갑', bad)
    assert f.sending_robots() == [] and f.log == []
    assert f.due(20.0, 1010.0) == []


# --- 순수 로직: 로봇별 확인 판정 (R4·R5) -----------------------------------

def test_confirmation_is_per_robot():
    """R4: r2만 켜고 r2가 비상 정지를 알리면 r2 confirmed·r1 none."""
    f = _fleet()
    f.turn_on(10.0, 1000.0, '갑', 'r2')
    view = f.view({'r1': _inp(NONE), 'r2': _inp(ESTOP)}, 1000.2, 10.2)
    assert view['per_robot']['r2']['confirmation'] == CONF_CONFIRMED
    assert view['per_robot']['r1']['confirmation'] == CONF_NONE
    assert view['confirmation'] == CONF_CONFIRMED
    assert view['sending'] is True and view['sending_robots'] == ['r2']
    assert view['per_robot']['r1']['sending'] is False


def test_quiet_robot_becomes_unconfirmed_after_its_own_deadline():
    """R4: 기한은 그 로봇의 stop_reason 기한이다. r1 기한이 길어도 r2(1 s)는 1 s 뒤 미확인."""
    f = _fleet()
    f.turn_on(10.0, 1000.0, '갑', 'r2')
    quiet = {'r1': _inp(NONE, timeout=5.0), 'r2': _inp(NONE, timeout=1.0)}
    assert f.view(quiet, 1000.5, 10.5)['per_robot']['r2']['confirmation'] == CONF_WAITING
    late = f.view(quiet, 1001.5, 11.5)
    assert late['per_robot']['r2']['confirmation'] == CONF_UNCONFIRMED
    assert late['per_robot']['r1']['confirmation'] == CONF_NONE
    assert late['confirmation'] == CONF_UNCONFIRMED


def test_deadline_counts_from_that_robots_on_time_in_monotonic_clock():
    """R4: 기한은 그 로봇을 켠 단조 시각부터 센다. 벽시계가 뒤로 가도 바뀌지 않는다."""
    f = _fleet()
    f.turn_on(10.0, 1000.0, '갑', 'r1')
    f.turn_on(13.0, 1003.0, '갑', 'r2')
    quiet = {'r1': _inp(NONE), 'r2': _inp(NONE)}
    view = f.view(quiet, 990.0, 13.5)          # 벽시계는 13.5 s 뒤로 갔다
    assert view['per_robot']['r1']['confirmation'] == CONF_UNCONFIRMED   # 3.5 s 지남
    assert view['per_robot']['r2']['confirmation'] == CONF_WAITING       # 0.5 s 지남


def test_robot_in_estop_that_console_did_not_turn_on_is_other():
    """R4·R5: 관제가 안 켠 r1이 비상 정지를 알리면 r1 other, 전체 값도 경고 쪽(other)이다."""
    f = _fleet()
    f.turn_on(10.0, 1000.0, '갑', 'r2')
    view = f.view({'r1': _inp(ESTOP), 'r2': _inp(ESTOP)}, 1000.2, 10.2)
    assert view['per_robot']['r1']['confirmation'] == CONF_OTHER
    assert view['per_robot']['r2']['confirmation'] == CONF_CONFIRMED
    assert view['confirmation'] == CONF_OTHER   # r2의 「확인」에 가려지지 않는다


def test_stale_or_missing_input_is_never_confirmed():
    """단절·수신 전·입력 없음은 확인으로 치지 않는다."""
    f = _fleet()
    f.turn_on(10.0, 1000.0, '갑', 'r2')
    for r2 in (_inp(ESTOP, 'stale'), _inp(0, 'never')):
        view = f.view({'r1': _inp(NONE), 'r2': r2}, 1002.0, 12.0)
        assert view['per_robot']['r2']['confirmation'] == CONF_UNCONFIRMED
    view = f.view({'r1': _inp(NONE)}, 1002.0, 12.0)      # r2 입력이 아예 없음
    assert view['per_robot']['r2']['confirmation'] == CONF_UNCONFIRMED


@pytest.mark.parametrize('per_robot, expected', [
    ([CONF_NONE, CONF_NONE], CONF_NONE),
    ([CONF_CONFIRMED, CONF_NONE], CONF_CONFIRMED),
    ([CONF_CONFIRMED, CONF_WAITING], CONF_WAITING),
    ([CONF_CONFIRMED, CONF_OTHER], CONF_OTHER),
    ([CONF_WAITING, CONF_OTHER], CONF_OTHER),
    ([CONF_OTHER, CONF_UNCONFIRMED], CONF_UNCONFIRMED),
    ([CONF_CONFIRMED, CONF_UNCONFIRMED], CONF_UNCONFIRMED),
    ([], CONF_NONE),
])
def test_overall_confirmation_prefers_warnings(per_robot, expected):
    """R5: 한 대라도 unconfirmed·other면 전체 값도 그 값이다 (unconfirmed가 가장 앞)."""
    assert overall_confirmation(per_robot) == expected


# --- 순수 로직: 기록 (R6) --------------------------------------------------

def test_log_records_target_for_each_of_the_four_actions():
    """R6: 로봇별 켬·해제, 전부 켬·해제가 기록의 kind와 robot(None이면 전부)으로 구분된다."""
    f = _fleet()
    f.turn_on(1.0, 100.0, '갑', 'r2')
    f.turn_off(2.0, 101.0, '을', 'r2')
    f.turn_on(3.0, 102.0, '병')
    f.turn_off(4.0, 103.0, '정')
    log = f.view({}, 103.0, 4.0)['log']       # 최신순
    assert [(x['kind'], x['robot'], x['robots'], x['operator'], x['wall']) for x in log] == [
        ('off', None, ['r1', 'r2'], '정', 103.0),
        ('on', None, ['r1', 'r2'], '병', 102.0),
        ('off', 'r2', ['r2'], '을', 101.0),
        ('on', 'r2', ['r2'], '갑', 100.0)]
    # 기존 키도 그대로 있다
    assert all({'kind', 'label', 'operator', 'wall', 'latency_ms'} <= set(x) for x in log)
    assert '로봇에 직접' in log[0]['label']


def test_one_request_is_one_log_line_even_for_all_robots():
    """전부 켬 한 번은 기록 한 줄이다 (로봇 수만큼 늘지 않는다)."""
    f = _fleet()
    f.turn_on(1.0, 100.0, '갑')
    assert len(f.log) == 1


# --- 순수 로직: 로봇 1대면 기존 값과 같다 (R5) -----------------------------

OLD_KEYS = ('sending', 'on_since', 'last_on', 'last_off', 'repeat_sec', 'last_latency_ms',
            'confirmation')
OLD_LOG_KEYS = ('kind', 'label', 'operator', 'wall', 'latency_ms')


def test_single_robot_fleet_gives_same_old_keys_as_controller():
    """R5: 로봇 1대·전부 대상이면 기존 키 값이 EstopController와 단계마다 같다 (반복 뒤 last_on 포함)."""
    old, new = EstopController(1.0), EstopFleet(['r1'], 1.0)
    steps = [('view', 5.0, NONE), ('on', 10.0, NONE), ('due', 10.5, NONE), ('due', 11.0, ESTOP),
             ('due', 12.0, ESTOP), ('on', 12.3, NONE), ('due', 13.3, NONE), ('due', 14.5, NONE),
             ('off', 15.0, ESTOP), ('due', 16.5, ESTOP), ('off', 17.0, NONE), ('on', 20.0, NONE),
             ('due', 21.0, NONE), ('due', 23.0, NONE)]
    for op, now, code in steps:
        wall = 1000.0 + now
        if op == 'on':
            assert [v for _, v in new.turn_on(now, wall, '갑')] == old.turn_on(now, wall, '갑')
        elif op == 'off':
            assert [v for _, v in new.turn_off(now, wall, '갑')] == old.turn_off(now, wall, '갑')
        elif op == 'due':
            assert [v for _, v in new.due(now, wall)] == old.due(now, wall)
        inputs = {'r1': _inp(code)}
        a, b = old.view(inputs, wall, now), new.view(inputs, wall, now)
        assert {k: b[k] for k in OLD_KEYS} == {k: a[k] for k in OLD_KEYS}, (op, now)
        assert [{k: x[k] for k in OLD_LOG_KEYS} for x in b['log']] == a['log'], (op, now)
        # 로봇 1대의 로봇별 판정은 전체 판정과 같다
        assert b['per_robot']['r1']['confirmation'] == a['confirmation']


def test_last_on_follows_repeats_of_any_robot():
    """기존 키 last_on은 어느 로봇에든 마지막으로 True를 낸 시각이다 (반복 포함)."""
    f = _fleet()
    f.turn_on(10.0, 1000.0, '갑', 'r2')
    f.due(11.0, 1001.0)
    view = f.view({}, 1001.0, 11.0)
    assert view['last_on'] == 1001.0 and view['last_off'] is None
    assert view['per_robot']['r1']['last_on'] is None


# --- HTTP: 대상 전달과 거부 (R1) -------------------------------------------

class _Log:
    def error(self, text):
        self.last = text


class _Node:
    """대상 검사는 실제 노드처럼 EstopFleet에 맡기고, 낸 값만 적는다."""

    page = b''
    max_body_bytes = 4096
    body_read_timeout = 0.5

    def __init__(self):
        self.fleet = _fleet()
        self.sent = []

    def get_logger(self):
        return _Log()

    def set_estop(self, on, operator, t_recv=None, robot=None):
        self.fleet.check_target(robot)
        call = self.fleet.turn_on if on else self.fleet.turn_off
        pairs = call(time.monotonic(), time.time(), operator or 'D', robot)
        self.sent += pairs
        return {'on': on, 'operator': operator or 'D', 'wall': 1.0, 'latency_ms': 0.1,
                'robot': robot, 'robots': [rid for rid, _ in pairs]}


@pytest.fixture
def server():
    node = _Node()
    srv = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(node))
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    yield node, srv.server_address[1]
    srv.shutdown()
    srv.server_close()


def _post(port, obj):
    conn = HTTPConnection('127.0.0.1', port, timeout=3)
    conn.request('POST', '/api/estop', json.dumps(obj).encode(),
                 {'Content-Type': 'application/json'})
    r = conn.getresponse()
    out = (r.status, json.loads(r.read() or b'null'))
    conn.close()
    return out


def test_api_passes_robot_target_to_node(server):
    """R1: robot에 설정된 로봇 ID를 주면 그 로봇만 대상이고 응답에 대상이 들어 있다."""
    node, port = server
    code, data = _post(port, {'on': True, 'operator': '홍', 'robot': 'r2'})
    assert code == 200 and data['robot'] == 'r2' and data['robots'] == ['r2']
    assert node.sent == [('r2', True)]


@pytest.mark.parametrize('body', [{'on': True}, {'on': True, 'robot': None}])
def test_api_without_robot_targets_all(server, body):
    """R1: robot이 없거나 null이면 전부이고 응답의 기존 키가 그대로 있다."""
    node, port = server
    code, data = _post(port, body)
    assert code == 200 and node.sent == [('r1', True), ('r2', True)]
    assert {'on', 'operator', 'wall', 'latency_ms'} <= set(data)
    assert data['robot'] is None and data['robots'] == ['r1', 'r2']


@pytest.mark.parametrize('robot', ['r3', '', 2, 0, False, ['r2'], {'id': 'r2'}])
@pytest.mark.parametrize('on', [True, False])
def test_api_refuses_unknown_or_non_string_robot_and_sends_nothing(server, robot, on):
    """R1: 모르는 ID·문자열이 아닌 값은 400이고 아무것도 내지 않는다 (전부로 바꿔 내지 않는다)."""
    node, port = server
    code, data = _post(port, {'on': on, 'robot': robot})
    assert code == 400 and 'error' in data
    assert node.sent == [] and node.fleet.log == []


# --- 실제 노드: 어느 토픽에 나가는지 (R1·R2·R3·R5·R6) ------------------------

@pytest.fixture(scope='module')
def two_robot_node():
    os.environ['ROS_DOMAIN_ID'] = '98'
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import Bool
    from robot_console.console_node import ConsoleNode
    rclpy.init(args=['--ros-args', '-p', 'http_port:=0', '-p', 'robots:=[r1, r2]',
                     '-p', 'robot_names:=[R1, R2]', '-p', 'robot_prefixes:=[/r1, /r2]'])
    node = ConsoleNode()
    got = {'r1': [], 'r2': [], 'bare': []}
    probe = rclpy.create_node('estop_probe_two')
    for key, topic in (('r1', '/r1/safety/estop'), ('r2', '/r2/safety/estop'),
                       ('bare', '/safety/estop')):
        probe.create_subscription(
            Bool, topic, lambda m, k=key: got[k].append((time.monotonic(), m.data)), 10)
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
    node.link.close(2.0)
    node.server.shutdown()
    node.server.server_close()
    node.destroy_node()
    probe.destroy_node()
    rclpy.try_shutdown()


def _values(got, key):
    return [v for _, v in got[key]]


def _wait(cond, timeout=8.0):
    end = time.monotonic() + timeout
    while not cond() and time.monotonic() < end:
        time.sleep(0.05)
    return cond()


def test_node_publishes_only_to_the_target_robot(two_robot_node):
    """R1·R2·R3: 거부는 아무 토픽에도 안 나가고, r2 켬·해제는 /r2/…에만, 전부는 둘 다에 나간다."""
    node, got = two_robot_node
    port = node.server.server_address[1]
    time.sleep(1.2)
    assert got == {'r1': [], 'r2': [], 'bare': []}          # 시작 뒤 아무것도 내지 않음

    # 거부: 실제 HTTP로 보내도 발행이 없다
    for bad in ('r3', 2, ['r2']):
        assert _post(port, {'on': True, 'robot': bad})[0] == 400
    with pytest.raises(ValueError):
        node.set_estop(True, '시험', robot='r3')
    time.sleep(1.3)
    assert got == {'r1': [], 'r2': [], 'bare': []}
    assert node.state()['estop']['log'] == []

    # r2만 켬: /r2에만 True가 반복, /r1에는 없음
    code, out = _post(port, {'on': True, 'operator': '시험', 'robot': 'r2'})
    assert code == 200 and out['robot'] == 'r2' and out['robots'] == ['r2']
    assert out['latency_ms'] is not None and out['latency_ms'] < 100
    assert _wait(lambda: len(got['r2']) >= 3)
    assert set(_values(got, 'r2')) == {True} and got['r1'] == []
    gaps = [b[0] - a[0] for a, b in zip(got['r2'][1:], got['r2'][2:])]
    assert all(0.7 < g < 1.5 for g in gaps)
    es = node.state()['estop']
    assert es['sending'] is True and es['sending_robots'] == ['r2']
    assert es['per_robot']['r1']['sending'] is False and es['per_robot']['r2']['sending'] is True
    r2_since = es['per_robot']['r2']['on_since']

    # 전부 켬: r1도 True, r2의 켠 시각은 그대로
    out = node.set_estop(True, '시험')
    assert out['robot'] is None and out['robots'] == ['r1', 'r2']
    assert _wait(lambda: len(got['r1']) >= 2)
    assert set(_values(got, 'r1')) == {True}
    es = node.state()['estop']
    assert es['per_robot']['r2']['on_since'] == r2_since and es['sending_robots'] == ['r1', 'r2']

    # r2만 해제: /r2에 False 한 번, /r1에는 False가 없고 True가 이어진다
    node.set_estop(False, '시험', robot='r2')
    assert _wait(lambda: False in _values(got, 'r2'))
    n1, n2 = len(got['r1']), len(got['r2'])
    time.sleep(2.2)
    assert len(got['r2']) == n2 and _values(got, 'r2').count(False) == 1
    assert len(got['r1']) > n1 and set(_values(got, 'r1')) == {True}

    # 전부 해제: 둘 다 False 한 번씩 (꺼져 있던 r2에도), 그 뒤 조용
    node.set_estop(False, '시험')
    assert _wait(lambda: False in _values(got, 'r1') and _values(got, 'r2').count(False) == 2)
    n1, n2 = len(got['r1']), len(got['r2'])
    time.sleep(2.2)
    assert (len(got['r1']), len(got['r2'])) == (n1, n2)
    assert _values(got, 'r1').count(False) == 1
    assert got['bare'] == []                                 # 접두어 없는 토픽에는 내지 않는다

    # R6: 기록에 네 가지가 대상과 함께 남는다 (최신순)
    log = node.state()['estop']['log']
    assert [(x['kind'], x['robot']) for x in log] == [
        ('off', None), ('off', 'r2'), ('on', None), ('on', 'r2')]
    assert log[-1]['latency_ms'] is not None                 # HTTP로 보낸 건은 지연이 남는다


def test_node_state_keeps_old_keys_and_adds_per_robot(two_robot_node):
    """R5: /api/state의 estop 기존 키가 모두 있고 로봇별 값이 새 키로 더해진다."""
    node, _ = two_robot_node
    es = node.state()['estop']
    assert {'sending', 'on_since', 'last_on', 'last_off', 'repeat_sec', 'last_latency_ms', 'log',
            'confirmation', 'robots'} <= set(es)
    assert es['robots'] == ['r1', 'r2'] and list(es['per_robot']) == ['r1', 'r2']
    assert set(es['per_robot']['r1']) == {'sending', 'on_since', 'last_on', 'last_off',
                                          'confirmation'}


# --- 화면 함수 (R7·R8·R9) ---------------------------------------------------

HTML = pathlib.Path(__file__).resolve().parents[1] / 'web' / 'index.html'
needs_node = pytest.mark.skipif(shutil.which('node') is None, reason='node 없음')

JS = r"""
const src = require('fs').readFileSync(process.argv[1], 'utf8');
const states = JSON.parse(process.argv[2]);
const pick = (name) => {
  const i = src.indexOf('function ' + name + '(');
  if (i < 0) throw new Error('함수 없음: ' + name);
  let d = 0, j = src.indexOf('{', i);
  for (let k = j; ; k++) {
    if (src[k] === '{') d++;
    if (src[k] === '}' && --d === 0) { j = k + 1; break; }
  }
  return src.slice(i, j);
};
// 화면의 다른 부분은 흉내로 대신한다
const ENT = {'&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;'};
const esc = (v) => String(v).replace(/[&<>"]/g, (c) => ENT[c]);
const hms = (w) => 'T' + w;
const robotName = (s, rid) => rid == null ? '전체' : (s.robots[rid] ? s.robots[rid].name : rid);
const cEstopView = () => ({text: ''});
const robotCardHtml = (s, rid) => `<button class="rc" data-select="${rid}"></button>`;
const el = () => {
  const cls = new Set();
  const e = {dataset: {}, _html: '', sets: 0, kids: {},
    classList: {contains: (c) => cls.has(c),
                toggle: (c, on) => { if (on) cls.add(c); else cls.delete(c); }},
    get innerHTML() { return this._html; },
    set innerHTML(v) {
      this._html = v; this.sets++;
      // 로봇별 묶음(data-rcw)을 자식으로 만든다
      this.children = [...v.matchAll(/data-rcw="([^"]*)"/g)].map(() => {
        const kids = {'.rcc': el(), '.rce': el()};
        return {querySelector: (q) => kids[q], kids};
      });
    },
    set textContent(v) { this._html = esc(v); this.sets++; },
    children: []};
  return e;
};
const els = {};
const $ = (name) => els[name] || (els[name] = el());
const NAMES = ['estopPerRobot', 'estopSentText', 'estopAText', 'estopSentTextMulti',
               'estopATextMulti', 'estopReasonText', 'robotEstopRow', 'estopLogTarget',
               'estopBody', 'estopOffDialogText', 'renderFleet', 'renderEstop'];
eval(NAMES.map(pick).join('\n') + ';globalThis.f = {' + NAMES.join(',') + '};');
const out = {body: [f.estopBody(true, '갑', null), f.estopBody(true, '갑', undefined),
                    f.estopBody(false, '갑', 'r2')]};
for (const [k, s] of Object.entries(states)) {
  for (const n of Object.keys(els)) delete els[n];
  $('es-on')._html = '비상 정지 켬'; $('es-off')._html = '비상 정지 해제';
  f.renderFleet(s); f.renderEstop(s);
  const fleet = $('fleet');
  const rows = fleet.children.map((c) => c.kids['.rce'].innerHTML);
  const rowSets = fleet.children.map((c) => c.kids['.rce'].sets);
  f.renderFleet(s);    // 같은 상태로 다시 그림: 줄을 갈아 끼우지 않아야 한다
  out[k] = {
    multi: f.estopPerRobot(s), fleet: fleet.innerHTML, rows,
    rowSetsAgain: fleet.children.map((c, i) => c.kids['.rce'].sets - rowSets[i]),
    cards: fleet.children.map((c) => c.kids['.rcc'].innerHTML),
    on: $('es-on').innerHTML, off: $('es-off').innerHTML, txt: $('es-txt').innerHTML,
    alarm: $('estop').classList.contains('es-alarm'),
    esMulti: $('estop').classList.contains('es-multi'),
    logTarget: (s.estop.log || []).map((l) => f.estopLogTarget(s, l)),
    dlgAll: f.estopOffDialogText(s, null),
    dlgR2: s.robots.r2 ? f.estopOffDialogText(s, 'r2') : null,
  };
}
console.log(JSON.stringify(out));
"""


def _state(robots, per_robot, confirmation, log=()):
    """화면 함수가 읽는 만큼만 채운 /api/state. robots는 {ID: 정지 사유 문구}."""
    sending = [rid for rid, p in per_robot.items() if p['sending']]
    return {
        'robot_order': list(robots),
        'robots': {rid: {'name': rid.upper(), 'inputs': {'stop_reason': {
            'status': 'ok', 'value': {'label': label}}}} for rid, label in robots.items()},
        'shared': {'mission': {'status': 'never', 'value': None}},
        'estop': {'sending': bool(sending), 'on_since': 100.0 if sending else None,
                  'last_on': 101.0 if sending else None, 'last_off': None, 'repeat_sec': 1.0,
                  'last_latency_ms': None, 'log': list(log), 'confirmation': confirmation,
                  'robots': list(robots), 'per_robot': per_robot, 'sending_robots': sending},
    }


def _pr(sending, confirmation):
    return {'sending': sending, 'on_since': 100.0 if sending else None,
            'last_on': 101.0 if sending else None, 'last_off': None, 'confirmation': confirmation}


LOG = [{'kind': 'on', 'label': '비상 정지 켬 (로봇에 직접)', 'operator': '갑', 'wall': 1.0,
        'latency_ms': 0.1, 'robot': 'r2', 'robots': ['r2']},
       {'kind': 'off', 'label': '비상 정지 해제 (로봇에 직접)', 'operator': '갑', 'wall': 2.0,
        'latency_ms': 0.1, 'robot': None, 'robots': ['r1', 'r2']}]
ONE_LOG = [dict(LOG[0], robot=None, robots=['r1'])]
TWO = {'r1': '없음', 'r2': '없음'}
STATES = {
    'one_idle': _state({'r1': '없음'}, {'r1': _pr(False, 'none')}, 'none', ONE_LOG),
    'one_on': _state({'r1': '비상 정지'}, {'r1': _pr(True, 'confirmed')}, 'confirmed'),
    'two_idle': _state(TWO, {'r1': _pr(False, 'none'), 'r2': _pr(False, 'none')}, 'none', LOG),
    'two_r2': _state({'r1': '없음', 'r2': '비상 정지'},
                     {'r1': _pr(False, 'none'), 'r2': _pr(True, 'confirmed')}, 'confirmed'),
    'two_r2_waiting': _state(TWO, {'r1': _pr(False, 'none'), 'r2': _pr(True, 'waiting')},
                             'waiting'),
    'two_r2_unconfirmed': _state(TWO, {'r1': _pr(False, 'none'), 'r2': _pr(True, 'unconfirmed')},
                                 'unconfirmed'),
    'two_r1_other': _state({'r1': '비상 정지', 'r2': '없음'},
                           {'r1': _pr(False, 'other'), 'r2': _pr(False, 'none')}, 'other'),
    'two_all': _state({'r1': '비상 정지', 'r2': '비상 정지'},
                      {'r1': _pr(True, 'confirmed'), 'r2': _pr(True, 'confirmed')}, 'confirmed'),
    # 로봇별 값을 주지 않는 서버(이전 판)라면 2대여도 로봇별 줄을 그리지 않는다
    'two_old_server': _state(TWO, {'r1': _pr(False, 'none'), 'r2': _pr(False, 'none')}, 'none'),
}
for _key in ('per_robot', 'sending_robots'):
    del STATES['two_old_server']['estop'][_key]


@pytest.fixture(scope='module')
def page():
    done = subprocess.run(['node', '-e', JS, str(HTML), json.dumps(STATES)],
                          capture_output=True, text=True)
    assert done.returncode == 0, done.stderr
    return json.loads(done.stdout)


@needs_node
def test_single_robot_screen_has_no_per_robot_controls(page):
    """R7: 로봇 1대면 로봇별 버튼·줄이 없고 위쪽 버튼 글자와 기록 문구가 전과 같다."""
    for key in ('one_idle', 'one_on'):
        got = page[key]
        assert got['multi'] is False and got['rows'] == [] and got['esMulti'] is False
        assert 'data-estop' not in got['fleet'] and 'data-rcw' not in got['fleet']
        assert got['fleet'] == '<button class="rc" data-select="r1"></button>'   # 카드만
        assert (got['on'], got['off']) == ('비상 정지 켬', '비상 정지 해제')
    assert page['one_idle']['logTarget'] == ['']
    assert page['one_idle']['txt'].startswith('<b>관제가 보낸 것 없음</b><br>로봇 정지 사유: 없음')
    # 켠 상태 문구도 전과 같다 (로봇 이름을 붙이지 않는다)
    assert '<b>관제가 켬을 보내는 중 · 마지막 T101</b>' in page['one_on']['txt']
    assert '로봇 비상 정지 확인</span> · 비상 정지' in page['one_on']['txt']
    dlg = page['one_idle']['dlgAll']
    assert dlg['title'] == '비상 정지 해제 (로봇에 직접)' and dlg['ok'] == '비상 정지 해제'
    assert '대상' not in dlg['body']


@needs_node
def test_two_robot_screen_has_named_stop_and_release_per_robot(page):
    """R7: 2대면 카드마다 그 로봇 이름이 붙은 「정지」·「해제」가 있고 위쪽 버튼은 「전체」다."""
    got = page['two_idle']
    assert got['multi'] is True and len(got['rows']) == 2 and got['esMulti'] is True
    for rid, row in zip(('r1', 'r2'), got['rows']):
        name = rid.upper()
        assert f'data-estop="{rid}" data-on="1"' in row and f'>{name} 정지</button>' in row
        assert f'data-estop="{rid}" data-on="0"' in row and f'>{name} 해제</button>' in row
        assert f'aria-label="{name} 비상 정지 켬 (이 로봇만)"' in row
    assert got['cards'] == ['<button class="rc" data-select="r1"></button>',
                            '<button class="rc" data-select="r2"></button>']
    assert '전체' in got['on'] and '비상 정지 켬' in got['on']
    assert '전체' in got['off'] and '비상 정지 해제' in got['off']
    # 다시 그려도 누르는 중인 버튼이 바뀌지 않게 같은 내용이면 줄을 갈아 끼우지 않는다
    assert got['rowSetsAgain'] == [0, 0]
    assert got['logTarget'] == [' · 대상 R2', ' · 대상 전체(2대)']


@needs_node
def test_old_server_without_per_robot_values_shows_no_per_robot_controls(page):
    """로봇별 값이 없는 상태에서는 2대여도 로봇별 버튼을 그리지 않는다 (보낼 수 없는 버튼을 두지 않는다)."""
    got = page['two_old_server']
    assert got['multi'] is False and 'data-estop' not in got['fleet']
    assert got['on'] == '비상 정지 켬'


@needs_node
def test_partial_on_is_named_in_top_line_and_rows(page):
    """R8: r2만 켠 상태가 위쪽 줄에 「R2에만」으로 보이고, 줄마다 보낸 것·로봇이 알린 것을 나눠 적는다."""
    got = page['two_r2']
    assert '<b>R2에만 켬을 보내는 중' in got['txt'] and 'R2 로봇 비상 정지 확인' in got['txt']
    assert got['alarm'] is False
    r1, r2 = got['rows']
    assert '<b>관제</b> 보낸 것 없음' in r1 and '<b>로봇</b> 없음' in r1 and 're-alarm' not in r1
    assert '<b>관제</b> 켬을 보내는 중' in r2 and '<b>로봇</b> 비상 정지' in r2 and '확인됨' in r2
    assert '확인 대기' in page['two_r2_waiting']['rows'][1]
    assert 'R2 로봇 확인 대기' in page['two_r2_waiting']['txt']
    assert '<b>전체(2대)에 켬을 보내는 중' in page['two_all']['txt']
    assert 'R1·R2 로봇 비상 정지 확인' in page['two_all']['txt']


@needs_node
def test_warning_names_the_robot(page):
    """R8: 한 대라도 미확인·밖에서 켬이면 경고 표시가 켜지고 어느 로봇인지 적힌다."""
    un = page['two_r2_unconfirmed']
    assert un['alarm'] is True and '⚠ R2 로봇 확인 안 됨' in un['txt']
    assert 're-alarm' in un['rows'][1] and '확인 안 됨' in un['rows'][1]
    assert 're-alarm' not in un['rows'][0]
    other = page['two_r1_other']
    assert other['alarm'] is True and 'R1 비상 정지 중 (관제가 켠 것 아님)' in other['txt']
    assert '<b>관제가 보낸 것 없음</b>' in other['txt']
    assert 're-alarm' in other['rows'][0] and '관제가 켠 것 아님' in other['rows'][0]
    assert '<b>관제</b> 보낸 것 없음' in other['rows'][0]


@needs_node
def test_release_dialog_names_target_and_warns_about_other_sources(page):
    """R9: 로봇별 해제 창에 대상 로봇 이름과 「다른 곳에서 켠 비상 정지도 풀릴 수 있다」 안내가 있다."""
    warn = '켠 비상 정지도 이 해제로 풀릴 수 있습니다'
    one = page['two_r2']['dlgR2']
    assert one['title'].startswith('R2 비상 정지 해제') and one['ok'] == 'R2 비상 정지 해제'
    assert '대상: R2 한 대' in one['body'] and warn in one['body'] and 'R2' in one['note']
    assert '다른 로봇에는 아무것도 보내지 않습니다' in one['body']
    # 일부만 켠 상태의 전체 해제: 관제가 켜지 않은 로봇에도 해제가 나간다고 적는다
    part = page['two_r2']['dlgAll']
    assert part['title'].startswith('전체 비상 정지 해제') and '대상: 전체 (R1·R2)' in part['body']
    assert '관제가 켜지 않은 R1에도 해제를 보냅니다' in part['body'] and warn in part['body']
    # 모두 켰거나 모두 껐으면 그 문장은 없다
    for key in ('two_all', 'two_idle'):
        assert '관제가 켜지 않은' not in page[key]['dlgAll']['body']
        assert warn in page[key]['dlgAll']['body']


@needs_node
def test_request_body_carries_robot_only_for_one_robot(page):
    """R1: 전체 요청에는 robot을 넣지 않고(전과 같은 본문), 로봇별 요청에만 넣는다."""
    assert page['body'] == [{'on': True, 'operator': '갑'}, {'on': True, 'operator': '갑'},
                            {'on': False, 'operator': '갑', 'robot': 'r2'}]


def test_per_robot_release_goes_through_dialog_and_stop_is_sent_directly():
    """R9: 로봇별 「해제」는 확인 창을 열고, 「정지」는 바로 보낸다. 창의 확인만 해제를 보낸다."""
    src = HTML.read_text(encoding='utf-8')
    assert ("if (es.dataset.on === '1') sendEstop(true, es.dataset.estop); "
            'else openEstopOffDialog(es.dataset.estop);') in src
    assert ("if (d && d.kind === 'estop_off') "
            '{ closeDialog(); sendEstop(false, d.robot); return; }') in src
    # 해제를 보내는 곳은 확인 창의 확인 버튼 하나뿐이다
    assert src.count('sendEstop(false') == 1
    assert "$('es-off').onclick = () => openEstopOffDialog(null);" in src
    assert "$('dlg-cancel').onclick = closeDialog;" in src


# --- 숫자 카드 줄 자리 (작업 31 보완) ---------------------------------------

@needs_node
def test_kpi_room_grows_only_when_cards_do_not_fit():
    """숫자 카드 줄이 기본 자리보다 커질 때만 큰 화면이 그만큼 비우고, 들어가면 기본값을 그대로 쓴다."""
    import re
    src = HTML.read_text(encoding='utf-8')
    pad = int(re.search(r'const KPI_PAD = (\d+);', src).group(1))
    start = src.index('function kpiRoom(')
    body = src[start:src.index('\n}\n', start) + 3]
    js = (f'const KPI_PAD = {pad};{body}'
          'console.log(JSON.stringify([kpiRoom(57, 72), kpiRoom(65, 84), kpiRoom(57.0, 72),'
          ' kpiRoom(83, 72), kpiRoom(82.4, 72), kpiRoom(109, 84)]));')
    done = subprocess.run(['node', '-e', js], capture_output=True, text=True)
    assert done.returncode == 0, done.stderr
    # 한 줄 카드(1280에서 57px·기본 72px, 1920에서 65px·84px)는 기본 자리에 들어간다 → 바꾸지 않음
    # 두 줄 카드(83px)는 카드 높이 + 아래 여백 12px + 틈 3px만큼 비운다 (잰 값: 단절 때 83px)
    assert json.loads(done.stdout) == [None, None, None, 83 + 15, 83 + 15, 109 + 15]
    assert pad == 15
    # 숫자 카드를 그릴 때마다, 창 크기가 바뀔 때마다 다시 맞춘다
    assert src.count('fitKpis();') == 1 and "window.addEventListener('resize', fitKpis);" in src


def test_per_robot_rows_share_grid_rows_with_cards():
    """로봇별 줄은 카드와 같은 격자 행을 나눠 써서 줄끼리 윗변이 맞는다 (보완, 낮음 2번)."""
    src = HTML.read_text(encoding='utf-8')
    assert '.rcw { display:grid; grid-row:span 2; grid-template-rows:subgrid;' in src
