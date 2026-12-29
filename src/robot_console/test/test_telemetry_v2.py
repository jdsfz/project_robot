"""
중계 새 판(CTM2) 수신기 시험 (작업 33 R1~R11).

기대값 출처: _workspace/33_instruction_ctm2_receiver.md의 요구 표 (머리 `!4sBBI`, 종류 0·1~5·6·7·8·9와 로봇
번호 조합, 무수신 3 s 재접속, 비상 정지 종류 9 = 1바이트 값 + 대상 ASCII, 보낼 수 없으면 503).
가짜 중계는 fake_relay_v2.FakeRelayV2 (임무 서버 코드를 가져오지 않음). 임무 쪽 telemetry_wire와의 대조만
그 모듈을 가져오고, 없으면 사유와 함께 건너뛴다.
"""
from http.client import HTTPConnection
import json
import os
import pathlib
import subprocess
import threading
import time

from fake_relay_v2 import FakeRelayV2, packet
import pytest
from robot_console import estop as estop_logic
from robot_console import telemetry_link as tl
from test_console_launch import _console_params, _declared, _default, _yaml_values
from test_estop_per_robot import _pr, _state, HTML, JS, needs_node

DOMAIN = '78'       # 이 파일만 쓰는 격리 도메인 (저장소의 다른 시험·금지 번호와 겹치지 않게)
ROOT = pathlib.Path(__file__).resolve().parents[1]
TWO = ['-p', 'robots:=[r1, r2]', '-p', 'robot_names:=[R1, R2]',
       '-p', 'robot_prefixes:=[/r1, /r2]']


def wait_for(cond, timeout=6.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.02)
    return False


# ------------------------------------------------------------------ 전문 형식 (R2, ROS 없이)
def test_header_v2_accepts_every_kind_with_its_robot_numbers():
    """종류 0은 로봇 0·본문 0, 1~5는 로봇 1·2, 6·7·8은 로봇 0이고 길이는 1..4194304다."""
    assert tl.HEADER_V2.format == '!4sBBI' and tl.HEADER_V2.size == 10
    assert tl.MAX_PAYLOAD == 4194304
    assert tl.parse_header_v2(tl.HEADER_V2.pack(b'CTM2', 0, 0, 0)) == (0, 0, 0)
    for kind in range(1, 6):
        for robot in (1, 2):
            raw = tl.HEADER_V2.pack(b'CTM2', kind, robot, 7)
            assert tl.parse_header_v2(raw) == (kind, robot, 7)
    for kind in (6, 7, 8):
        for length in (1, 4194304):
            raw = tl.HEADER_V2.pack(b'CTM2', kind, 0, length)
            assert tl.parse_header_v2(raw) == (kind, 0, length)


@pytest.mark.parametrize('kind,robot,length,text', [
    (0, 0, 1, '길이'),            # 연결 확인에 본문
    (0, 1, 0, '로봇 번호'),       # 연결 확인에 로봇
    (1, 0, 5, '로봇 번호'),       # 로봇별 종류에 공통 번호
    (5, 3, 5, '로봇 번호'),       # 모르는 로봇 번호
    (3, 255, 5, '로봇 번호'),
    (6, 1, 5, '로봇 번호'),       # 공통 종류에 로봇 번호
    (7, 2, 5, '로봇 번호'),
    (8, 1, 5, '로봇 번호'),
    (1, 1, 0, '길이'),
    (6, 0, 0, '길이'),
    (2, 1, 4194305, '길이'),
    (9, 0, 1, '모르는 종류'),     # 비상 정지는 보내기만 한다
    (10, 0, 1, '모르는 종류'),
    (255, 0, 1, '모르는 종류'),
])
def test_header_v2_rejects_wrong_combinations(kind, robot, length, text):
    """종류·로봇 번호·길이 조합이 틀리면 형식 오류다."""
    with pytest.raises(tl.FormatError, match=text):
        tl.parse_header_v2(tl.HEADER_V2.pack(b'CTM2', kind, robot, length))


def test_version_mismatch_is_named_in_both_directions():
    """판이 다른 표식은 두 판 모두 「지원하지 않는 전문 판」이고 엉뚱한 표식은 표식 오류다."""
    with pytest.raises(tl.VersionError, match='지원하지 않는 전문 판'):
        tl.parse_header_v2(tl.HEADER_V2.pack(b'CTM1', 1, 1, 5))
    with pytest.raises(tl.VersionError, match='지원하지 않는 전문 판'):
        tl.parse_header(tl.HEADER.pack(b'CTM2', 1, 5))
    with pytest.raises(tl.FormatError, match='표식') as info:
        tl.parse_header_v2(tl.HEADER_V2.pack(b'XXXX', 1, 1, 5))
    assert not isinstance(info.value, tl.VersionError)


def test_check_version_accepts_only_integers_one_and_two():
    """판은 정수 1·2만 받는다 (bool·문자열·다른 수는 거부)."""
    assert tl.check_version(1) == 1 and tl.check_version(2) == 2
    for bad in (0, 3, -1, '2', 2.0, True, None):
        with pytest.raises(ValueError):
            tl.check_version(bad)


def test_estop_packet_is_one_byte_value_plus_ascii_target():
    """비상 정지는 종류 9·로봇 0이고 본문은 1바이트(1 켬, 0 해제) + 대상 ASCII다."""
    assert tl.encode_estop(True, '') == b'CTM2\x09\x00\x00\x00\x00\x01\x01'
    assert tl.encode_estop(False, 'r2') == b'CTM2\x09\x00\x00\x00\x00\x03\x00r2'
    assert tl.encode_estop(True, 'r1') == b'CTM2\x09\x00\x00\x00\x00\x03\x01r1'
    for on, target in ((1, 'r1'), ('on', 'r1'), (None, ''), (True, 'r3'), (True, None),
                       (True, 'R1'), (False, ' r1')):
        with pytest.raises(ValueError):
            tl.encode_estop(on, target)


def test_wire_matches_the_mission_side_encoder():
    """임무 쪽 telemetry_wire가 만든 패킷과 바이트가 같고, 그 패킷을 관제 읽기가 그대로 읽는다."""
    wire = pytest.importorskip(
        'robot_mission.telemetry_wire',
        reason='robot_mission.telemetry_wire를 가져올 수 없음 (overlay에 robot_mission이 없음)')
    if not hasattr(wire, 'encode_v2'):
        pytest.skip('robot_mission.telemetry_wire에 encode_v2가 없음 (CTM2 이전 판)')
    assert wire.HEADER_V2.format == tl.HEADER_V2.format and wire.MAGIC_V2 == tl.MAGIC_V2
    assert wire.MAX_PAYLOAD == tl.MAX_PAYLOAD
    assert wire.KIND_NAMES_V2 == tl.KIND_NAMES_V2 and wire.KIND_ESTOP == tl.KIND_ESTOP
    assert {code: rid for rid, code in wire.ROBOT_CODES.items()} == tl.ROBOT_IDS
    assert tuple(wire.ESTOP_TARGETS) == tuple(tl.ESTOP_TARGETS)
    cases = [(0, b'', 0)] + [(kind, b'\x01\x02\x03', robot)
                             for kind in range(1, 6) for robot in (1, 2)]
    cases += [(kind, b'x' * 9, 0) for kind in (6, 7, 8)]
    for kind, payload, robot in cases:
        raw = wire.encode_v2(kind, payload, robot)
        assert raw == tl.encode_packet_v2(kind, payload, robot) == packet(kind, payload, robot)
        assert tl.parse_header_v2(raw[:10]) == (kind, robot, len(payload))
    for on in (True, False):
        for target in ('', 'r1', 'r2'):
            assert tl.encode_estop(on, target) == wire.encode_estop(on, target)


# ------------------------------------------------------------------ 연결 관리 (ROS 없이)
class Recorder:
    def __init__(self):
        self.got = []
        self.logs = []

    def handler(self, kind, payload, robot):
        if payload == b'drop':
            raise tl.Dropped('시험이 버림')
        if payload == b'bad':
            raise ValueError('깨진 CDR')
        self.got.append((kind, payload, robot))

    def log(self, level, text):
        self.logs.append((level, text))


def make_link(port, rec, version=2, **kw):
    kw.setdefault('silence_sec', 30.0)
    link = tl.TelemetryLink('127.0.0.1', port, rec.handler, rec.log, reconnect_sec=0.05,
                            max_reconnect_sec=0.1, connect_timeout=0.3, version=version, **kw)
    link.start()
    return link


def test_v2_link_is_not_ok_until_the_first_valid_header():
    """접속만 된 것은 「정상」이 아니고 보낼 수도 없다. 첫 올바른 패킷 뒤에 정상이 된다."""
    relay, rec = FakeRelayV2(), Recorder()
    link = make_link(relay.port, rec)
    try:
        assert relay.wait_client()
        time.sleep(0.2)
        view = link.view()
        assert view['version'] == 2 and view['ready'] is False
        assert view['status'] != tl.STATUS_OK and link.current()[1] is False
        assert '확인 전' in link.send_estop([(True, 'r1')])
        assert relay.heartbeat()
        assert wait_for(lambda: link.view()['status'] == tl.STATUS_OK)
        assert link.view()['ready'] is True and link.current() == (1, True)
        assert link.send_estop([(True, 'r1')]) is None
        assert wait_for(lambda: relay.received() == [(True, 'r1')])
    finally:
        link.close(2.0)
        relay.stop()


def test_heartbeat_updates_receive_time_but_is_not_given_to_the_handler():
    """종류 0은 수신 시각과 수만 바꾸고 처리기에는 넘기지 않는다. 다른 종류는 로봇 번호와 함께 넘긴다."""
    relay, rec = FakeRelayV2(), Recorder()
    link = make_link(relay.port, rec)
    try:
        assert relay.wait_client() and relay.heartbeat()
        assert wait_for(lambda: link.view()['packets']['heartbeat'] == 1)
        assert link.view()['last_received'] is not None and rec.got == []
        assert relay.send(5, b'\x02', 2) and relay.send(6, b'map', 0)
        assert wait_for(lambda: len(rec.got) == 2)
        assert rec.got == [(5, b'\x02', 2), (6, b'map', 0)]
        packets = link.view()['packets']
        assert packets['stop_reason'] == 1 and packets['map'] == 1 and packets['image'] == 0
    finally:
        link.close(2.0)
        relay.stop()


def test_dropped_packets_are_counted_apart_from_decode_errors():
    """처리기가 버린 패킷은 사유별로 세고 처리 실패(decode_errors)와 섞지 않는다. 연결은 그대로다."""
    relay, rec = FakeRelayV2(), Recorder()
    link = make_link(relay.port, rec)
    try:
        assert relay.wait_client()
        for payload in (b'drop', b'drop', b'bad', b'ok'):
            assert relay.send(3, payload, 1)
        assert wait_for(lambda: rec.got)
        view = link.view()
        assert view['dropped'] == 2 and view['dropped_by'] == {'시험이 버림': 2}
        assert view['decode_errors'] == 1 and view['format_errors'] == 0
        assert view['connects'] == 1 and view['status'] == tl.STATUS_OK
    finally:
        link.close(2.0)
        relay.stop()


@pytest.mark.parametrize('version,raw', [
    (2, tl.encode_packet(5, b'\x00')),                   # 2판 수신기에 1판 서버
    (1, tl.encode_packet_v2(5, b'\x00', 1)),             # 1판 수신기에 2판 서버
])
def test_other_version_is_kept_as_version_mismatch(version, raw):
    """판이 다른 서버에 붙으면 정상이 되지 않고 「지원하지 않는 전문 판」이 화면 데이터에 남는다."""
    relay, rec = FakeRelayV2(), Recorder()
    link = make_link(relay.port, rec, version=version)
    try:
        assert relay.wait_client() and relay.send_raw(raw)
        assert wait_for(lambda: link.view()['version_mismatch'])
        view = link.view()
        assert '지원하지 않는 전문 판' in view['version_mismatch']
        assert view['format_errors'] >= 1 and rec.got == []
        assert view['version'] == version
    finally:
        link.close(2.0)
        relay.stop()


def test_wrong_combination_from_server_drops_the_connection():
    """조합이 틀린 머리는 형식 오류로 세고 연결을 끊어 다시 접속한다 (뒤 바이트를 믿지 않음)."""
    relay, rec = FakeRelayV2(), Recorder()
    link = make_link(relay.port, rec)
    try:
        assert relay.wait_client() and relay.send_raw(packet(6, b'x', 1))
        assert wait_for(lambda: link.view()['format_errors'] == 1)
        assert relay.wait_client(after=1) and rec.got == []
    finally:
        link.close(2.0)
        relay.stop()


def test_three_seconds_without_any_packet_reconnects():
    """기본 3 s 동안 어떤 패킷도 없으면 연결을 끊고 다시 접속한다 (연결 확인이 오는 동안은 유지)."""
    assert tl.SILENCE_SEC == 3.0
    relay, rec = FakeRelayV2(heartbeat_sec=0.2), Recorder()
    link = make_link(relay.port, rec, silence_sec=tl.SILENCE_SEC)
    try:
        assert wait_for(lambda: link.view()['status'] == tl.STATUS_OK)
        time.sleep(1.0)
        relay.quiet()
        t0 = time.monotonic()
        assert relay.wait_client(timeout=6.0, after=1)
        waited = time.monotonic() - t0
        assert 2.5 <= waited <= 4.5, waited
        assert link.view()['disconnects'] == 1
    finally:
        link.close(2.0)
        relay.stop()


def test_send_estop_reports_failure_and_never_queues():
    """끊긴 동안의 송신은 사유를 돌려주고 쌓이지 않는다 (다시 접속한 뒤 저절로 나가지 않음)."""
    relay, rec = FakeRelayV2(heartbeat_sec=0.1), Recorder()
    port = relay.port
    link = make_link(port, rec)
    try:
        assert wait_for(lambda: link.current()[1])
        relay.stop()
        assert wait_for(lambda: not link.current()[1])
        assert link.send_estop([(False, 'r1')]) == '중계 끊김'
        assert link.send_estop([(True, 'r1'), (True, 'r2')]) == '중계 끊김'
        view = link.view()
        assert view['estop_send_failures'] == 3 and view['estop_sent'] == 0
        assert view['last_estop'] is None
        assert view['last_estop_failure']['reason'] == '중계 끊김'
        assert view['last_estop_failure']['targets'] == ['r1', 'r2']
        relay = FakeRelayV2(port, heartbeat_sec=0.1)
        assert wait_for(lambda: link.current()[1])
        time.sleep(0.5)
        assert relay.received() == []
        assert link.send_estop([(True, 'r2')]) is None
        assert wait_for(lambda: relay.received() == [(True, 'r2')])
        last = link.view()['last_estop']
        assert last['on'] is True and last['targets'] == ['r2'] and 0 <= last['age_s'] < 2
    finally:
        link.close(2.0)
        relay.stop()


def test_first_version_link_refuses_to_send_estop_and_keeps_old_view_keys():
    """1판 연결은 비상 정지를 보내지 않고, 화면 데이터에는 판 표시만 더해진다."""
    relay, rec = FakeRelayV2(), Recorder()
    link = tl.TelemetryLink('127.0.0.1', relay.port, lambda kind, payload: None, rec.log,
                            reconnect_sec=0.05, max_reconnect_sec=0.1, connect_timeout=0.3)
    try:
        with pytest.raises(ValueError):
            link.send_estop([(True, 'r1')])
        view = link.view()
        # 작업 23의 키는 그대로이고 더해진 것은 판·판 불일치뿐이다
        assert set(view) == {
            'mode', 'host', 'port', 'status', 'since', 'idle_s', 'last_received', 'packets',
            'format_errors', 'decode_errors', 'connects', 'disconnects', 'last_error',
            'version', 'version_mismatch'}
        assert view['version'] == 1
        assert set(view['packets']) == {'image', 'observations', 'odom', 'robot_status',
                                        'stop_reason'}
    finally:
        link.close(2.0)
        relay.stop()


# ------------------------------------------------------------------ 순수 로직: 실패한 요청 (R7)
def test_failed_on_is_remembered_and_due_at_once_but_failed_off_changes_nothing():
    """실패한 켬은 켬 상태로 남아 곧바로 다시 보낼 차례가 되고, 실패한 해제는 상태를 바꾸지 않는다."""
    fleet = estop_logic.EstopFleet(['r1', 'r2'], 1.0, estop_logic.KIND_LABELS_RELAY)
    fleet.turn_on(10.0, 1000.0, '갑', 'r2', failed='중계 끊김')
    assert fleet.units['r2'].on and not fleet.units['r1'].on
    assert fleet.units['r2'].last_on_wall is None            # 보낸 적은 없다
    assert fleet.due_robots(10.0) == ['r2']
    assert fleet.log[-1]['failed'] == '중계 끊김'
    assert fleet.log[-1]['label'] == '비상 정지 켬 (중계 경유)'
    fleet.off_failed(1001.0, '갑', 'r2', '중계 끊김')
    assert fleet.units['r2'].on and fleet.units['r2'].last_off_wall is None
    assert fleet.log[-1]['kind'] == 'off' and fleet.log[-1]['failed'] == '중계 끊김'
    fleet.turn_on(11.0, 1002.0, '갑', 'r1')
    assert 'failed' not in fleet.log[-1] and fleet.due_robots(11.5) == ['r2']


def test_log_labels_follow_the_path():
    """기록 문구는 경로에 맞다: 직접 경로는 그대로 「로봇에 직접」, 중계 경유는 「중계 경유」."""
    direct = estop_logic.EstopFleet(['r1'], 1.0)
    direct.turn_on(1.0, 100.0, '갑')
    direct.turn_off(2.0, 101.0, '갑')
    assert [e['label'] for e in direct.log] == [
        '비상 정지 켬 (로봇에 직접)', '비상 정지 해제 (로봇에 직접)']
    relay = estop_logic.EstopFleet(['r1'], 1.0, estop_logic.KIND_LABELS_RELAY)
    relay.turn_on(1.0, 100.0, '갑')
    relay.turn_off(2.0, 101.0, '갑')
    assert [e['label'] for e in relay.log] == [
        '비상 정지 켬 (중계 경유)', '비상 정지 해제 (중계 경유)']


# ------------------------------------------------------------------ 실제 노드
def _init(args):
    os.environ['ROS_DOMAIN_ID'] = DOMAIN
    import rclpy
    rclpy.init(args=['--ros-args', '-p', 'http_port:=0'] + list(args))


def _v2_args(port):
    return ['-p', 'input_link:=telemetry', '-p', 'telemetry_version:=2',
            '-p', f'telemetry_port:={port}']


class Rig:
    """2판 관제 노드를 띄우고 타이머(비상 정지 반복)가 돌게 실행기를 스레드로 돌린다."""

    def __init__(self, relay, extra=()):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from robot_console.console_node import ConsoleNode
        _init(_v2_args(relay.port) + list(extra))
        try:
            self.node = ConsoleNode()
        except Exception:
            rclpy.try_shutdown()
            raise
        self.port = self.node.server.server_address[1]
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._spin, daemon=True)
        self._thread.start()

    def _spin(self):
        while not self._stop.is_set():
            self.ex.spin_once(timeout_sec=0.02)

    def ready(self):
        return wait_for(lambda: self.node.relay.current()[1])

    def state(self):
        return self.node.state()

    def get(self, path):
        conn = HTTPConnection('127.0.0.1', self.port, timeout=5)
        conn.request('GET', path)
        r = conn.getresponse()
        out = (r.status, dict(r.getheaders()), r.read())
        conn.close()
        return out

    def estop(self, on, robot=None):
        body = {'on': on, 'operator': '시험'}
        if robot is not None:
            body['robot'] = robot
        conn = HTTPConnection('127.0.0.1', self.port, timeout=5)
        conn.request('POST', '/api/estop', json.dumps(body).encode(),
                     {'Content-Type': 'application/json'})
        r = conn.getresponse()
        out = (r.status, json.loads(r.read() or b'null'))
        conn.close()
        return out

    def close(self):
        import rclpy
        self._stop.set()
        self._thread.join(2.0)
        assert self.node.relay.close(2.0)
        self.node.link.close(2.0)
        self.node.server.shutdown()
        self.node.server.server_close()
        self.node.destroy_node()
        rclpy.try_shutdown()


def cdr(msg):
    from rclpy.serialization import serialize_message
    return serialize_message(msg)


def stop_reason(code):
    from std_msgs.msg import UInt8
    msg = UInt8()
    msg.data = code
    return cdr(msg)


def odom(x):
    from nav_msgs.msg import Odometry
    msg = Odometry()
    msg.header.frame_id = 'odom'
    msg.pose.pose.position.x = x
    msg.pose.pose.orientation.w = 1.0
    return cdr(msg)


def status(battery):
    from project_robot_interfaces.msg import RobotStatus
    msg = RobotStatus()
    msg.session = 'sess'
    msg.battery_percent = battery
    return cdr(msg)


def jpeg(width=8, height=6):
    import cv2
    import numpy as np
    from sensor_msgs.msg import CompressedImage
    ok, buf = cv2.imencode('.jpg', np.zeros((height, width, 3), np.uint8))
    assert ok
    msg = CompressedImage()
    msg.header.stamp.sec = 7
    msg.format, msg.data = 'jpeg', buf.tobytes()
    return cdr(msg)


def observations(sec):
    from project_robot_interfaces.msg import TargetObservationArray
    msg = TargetObservationArray()
    msg.header.stamp.sec = sec
    return cdr(msg)


def grid():
    from nav_msgs.msg import OccupancyGrid
    msg = OccupancyGrid()
    msg.header.frame_id = 'map'
    msg.info.width, msg.info.height, msg.info.resolution = 3, 2, 0.05
    msg.info.origin.orientation.w = 1.0
    msg.data = [0, 100, -1, 0, 0, 0]
    return cdr(msg)


# ---- R1: 파라미터
@pytest.mark.parametrize('args', [
    ['-p', 'input_link:=telemetry', '-p', 'telemetry_version:=3'],
    ['-p', 'input_link:=telemetry', '-p', 'telemetry_version:=0'],
    ['-p', 'input_link:=telemetry', '-p', 'telemetry_version:=two'],
    ['-p', 'input_link:=telemetry', '-p', 'telemetry_version:=2.0'],
    ['-p', 'input_link:=telemetry', '-p', 'telemetry_version:=true'],
    ['-p', 'telemetry_version:=3'],                       # ros 경로여도 틀린 값은 거부
    ['-p', 'input_link:=ros', '-p', 'telemetry_version:=2'],
    ['-p', 'telemetry_version:=2'],                       # 기본 입력 경로(ros)와 2의 조합
])
def test_bad_version_or_combination_refuses_to_start(args):
    """판이 1·2가 아니거나 input_link=ros에 2를 주면 시작하지 않는다."""
    import rclpy
    from robot_console.console_node import ConsoleNode
    _init(args)
    try:
        with pytest.raises(ValueError, match='telemetry_version'):
            ConsoleNode()
    finally:
        rclpy.try_shutdown()


@pytest.mark.parametrize('robots', [
    ['-p', 'robots:=[r2]', '-p', 'robot_names:=[R2]', '-p', 'robot_prefixes:=[""]'],
    ['-p', 'robots:=[r2, r1]', '-p', 'robot_names:=[R2, R1]',
     '-p', 'robot_prefixes:=[/r2, /r1]'],
    ['-p', 'robots:=[r1, r3]', '-p', 'robot_names:=[R1, R3]',
     '-p', 'robot_prefixes:=[/r1, /r3]'],
])
def test_v2_accepts_only_r1_or_r1_r2(robots):
    """2판의 로봇 구성은 [r1] 또는 [r1, r2]뿐이다 (머리의 로봇 번호가 1·2뿐)."""
    import rclpy
    from robot_console.console_node import ConsoleNode
    _init(_v2_args(1) + robots)
    try:
        with pytest.raises(ValueError, match=r'\[r1\] 또는 \[r1, r2\]'):
            ConsoleNode()
    finally:
        rclpy.try_shutdown()


def test_yaml_default_is_version_one_and_launch_declares_the_four_arguments():
    """기본값은 1판이고, launch 인자 넷은 준 때만 노드에 넘어간다."""
    assert _yaml_values()['telemetry_version'] == 1
    declared = _declared()
    for name in ('input_link', 'telemetry_version', 'telemetry_host', 'telemetry_port'):
        assert name in declared and _default(declared[name]) == ''
    _, values = _console_params({})
    for name in ('input_link', 'telemetry_version', 'telemetry_host', 'telemetry_port'):
        assert name not in values
    _, values = _console_params({'input_link': 'telemetry', 'telemetry_version': '2',
                                 'telemetry_host': '127.0.0.1', 'telemetry_port': '18799'})
    assert values['input_link'] == 'telemetry' and values['telemetry_host'] == '127.0.0.1'
    # 숫자 인자는 정수로 넘어간다 (문자열이면 노드가 거부한다)
    assert values['telemetry_version'] == 2 and type(values['telemetry_version']) is int
    assert values['telemetry_port'] == 18799 and type(values['telemetry_port']) is int


def test_first_version_node_is_unchanged():
    """판을 주지 않으면 1판이다: 지도 구독과 비상 정지 발행자가 그대로 있고 경로 표시는 직접이다."""
    from robot_console.console_node import ConsoleNode
    import rclpy
    relay = FakeRelayV2()
    _init(['-p', 'input_link:=telemetry', '-p', f'telemetry_port:={relay.port}'])
    node = ConsoleNode()
    try:
        assert node.relay.version == 1 and node.relay_v2 is False
        assert '/map' in [s.topic_name for s in node.subscriptions]
        assert list(node.estop_pubs) == ['r1']
        state = node.state()
        assert state['estop']['path'] == 'ros' and state['input_link']['version'] == 1
        assert 'observations_by_robot' not in state
        assert 'relay_stale' not in state['robots']['r1']['inputs']['stop_reason']
    finally:
        assert node.relay.close(2.0)
        node.server.shutdown()
        node.server.server_close()
        node.destroy_node()
        rclpy.try_shutdown()
        relay.stop()


# ---- R3: 구독 없음, 지도·CCTV
def test_v2_node_has_no_subscriptions_and_no_estop_publisher():
    """2판 노드는 ROS 구독이 0개이고 /safety/estop 발행자가 없다 (지도·CCTV를 켜도)."""
    relay = FakeRelayV2(heartbeat_sec=0.1)
    rig = Rig(relay, TWO + ['-p', 'cctv_topic:=/cctv/image_raw',
                            '-p', 'cctv_observations_topic:=/cctv/observations'])
    try:
        node = rig.node
        assert [s.topic_name for s in node.subscriptions] == []
        assert node.estop_pubs == {}
        topics = [p.topic_name for p in node.publishers]
        assert not [t for t in topics if 'estop' in t]
        assert topics == ['/parameter_events']               # rclpy가 늘 만드는 것만
        # 지도 발행자 수를 ROS에서 세지 않는다 (틀린 「발행자 없음」 경고를 내지 않게)
        time.sleep(1.3)
        assert node.map_publishers is None
    finally:
        rig.close()
        relay.stop()


def test_map_cctv_and_cctv_observations_arrive_through_the_relay():
    """종류 6·7·8이 지도·CCTV 영상·CCTV 관측 칸과 그림 API에 반영된다."""
    relay = FakeRelayV2(heartbeat_sec=0.1)
    rig = Rig(relay, ['-p', 'cctv_topic:=/cctv/image_raw',
                      '-p', 'cctv_observations_topic:=/cctv/observations'])
    try:
        assert rig.ready()
        shared = rig.state()['shared']
        assert shared['map']['status'] == 'never' and shared['cctv']['status'] == 'never'
        assert rig.get('/api/map.png')[0] == 404 and rig.get('/api/cctv.jpg')[0] == 404
        assert relay.send(6, grid()) and relay.send(7, jpeg(8, 6))
        assert relay.send(8, observations(11))
        assert wait_for(lambda: rig.state()['shared']['cctv_observations']['status'] == 'ok')
        state = rig.state()
        shared = state['shared']
        assert shared['map']['status'] == 'ok'
        assert shared['map']['value']['width'] == 3 and shared['map']['value']['height'] == 2
        assert shared['cctv']['status'] == 'ok'
        assert shared['map']['via_relay'] and shared['cctv']['via_relay']
        assert shared['cctv_observations']['via_relay']
        assert state['cctv']['enabled'] and state['cctv']['transport'] == 'compressed'
        code, headers, body = rig.get('/api/map.png')
        assert code == 200 and body.startswith(b'\x89PNG')
        code, headers, body = rig.get('/api/cctv.jpg')
        assert code == 200 and body.startswith(b'\xff\xd8')
        counts = state['input_link']['packets']
        assert counts['map'] == 1 and counts['cctv_image'] == 1
        assert counts['cctv_observations'] == 1 and state['input_link']['dropped'] == 0
    finally:
        rig.close()
        relay.stop()


def test_cctv_packets_are_dropped_and_counted_when_cctv_is_off():
    """CCTV를 설정으로 켜지 않았으면 종류 7·8은 버리고 세며 CCTV 칸은 꺼짐 그대로다."""
    relay = FakeRelayV2(heartbeat_sec=0.1)
    rig = Rig(relay)
    try:
        assert rig.ready()
        assert relay.send(7, jpeg()) and relay.send(8, observations(1))
        assert wait_for(lambda: rig.state()['input_link']['dropped'] == 2)
        state = rig.state()
        assert state['cctv']['enabled'] is False
        assert state['shared']['cctv']['status'] == 'never'
        assert state['shared']['cctv_observations']['status'] == 'never'
        assert rig.get('/api/cctv.jpg')[0] != 200
        assert len(state['input_link']['dropped_by']) == 2
        assert state['input_link']['decode_errors'] == 0
    finally:
        rig.close()
        relay.stop()


# ---- R4: 로봇 구분
def test_two_robots_get_their_own_values():
    """로봇 번호 1·2의 종류 1~5가 r1·r2 칸에 따로 들어간다."""
    relay = FakeRelayV2(heartbeat_sec=0.1)
    rig = Rig(relay, TWO)
    try:
        assert rig.ready()
        for robot, x, battery, code in ((1, 1.25, 80.0, 0), (2, -3.5, 41.0, 2)):
            assert relay.send(1, jpeg(8 * robot, 6), robot)
            assert relay.send(2, observations(robot), robot)
            assert relay.send(3, odom(x), robot)
            assert relay.send(4, status(battery), robot)
            assert relay.send(5, stop_reason(code), robot)
        assert wait_for(
            lambda: rig.state()['robots']['r2']['inputs']['stop_reason']['status'] == 'ok')
        state = rig.state()
        r1, r2 = state['robots']['r1']['inputs'], state['robots']['r2']['inputs']
        assert r1['odom']['value']['x'] == 1.25 and r2['odom']['value']['x'] == -3.5
        assert r1['battery']['value']['percent'] == 80.0
        assert r2['battery']['value']['percent'] == 41.0
        assert r1['stop_reason']['value']['code'] == 0
        assert r2['stop_reason']['value']['code'] == 2
        assert r1['camera']['status'] == 'ok' and r2['camera']['status'] == 'ok'
        assert rig.get('/api/camera.jpg?robot=r1')[0] == 200
        assert rig.get('/api/camera.jpg?robot=r2')[0] == 200
        # 관측은 화면 칸이 공통 하나라 첫 로봇 것만 넣고, 로봇별 값은 따로 둔다
        by_robot = state['observations_by_robot']
        assert by_robot['r1']['status'] == 'ok' and by_robot['r2']['status'] == 'ok'
        assert by_robot['r1']['value']['stamp'] != by_robot['r2']['value']['stamp']
        assert state['shared']['observations']['value'] == by_robot['r1']['value']
        assert state['input_link']['dropped'] == 0
    finally:
        rig.close()
        relay.stop()


def test_packets_for_a_robot_not_in_the_config_are_dropped():
    """설정에 없는 로봇 번호의 패킷은 버리고 세며 다른 로봇 칸에 넣지 않는다."""
    relay = FakeRelayV2(heartbeat_sec=0.1)
    rig = Rig(relay)                                         # r1만
    try:
        assert rig.ready()
        assert relay.send(3, odom(9.0), 2) and relay.send(5, stop_reason(2), 2)
        assert relay.send(2, observations(5), 2)
        assert wait_for(lambda: rig.state()['input_link']['dropped'] == 3)
        state = rig.state()
        assert list(state['robots']) == ['r1']
        inputs = state['robots']['r1']['inputs']
        assert inputs['odom']['status'] == 'never'
        assert inputs['stop_reason']['status'] == 'never'
        assert state['shared']['observations']['status'] == 'never'
        assert state['input_link']['dropped_by'] == {'설정에 없는 로봇 r2': 3}
        assert state['input_link']['status'] == 'ok'
    finally:
        rig.close()
        relay.stop()


# ---- R5: 연결 확인
def test_heartbeat_only_keeps_link_ok_and_inputs_not_yet_received():
    """연결 확인만 오면 중계는 정상이고 입력은 「수신 전」이다. 그것도 멈추면 끊고 다시 접속한다."""
    relay = FakeRelayV2(heartbeat_sec=0.1)
    rig = Rig(relay, ['-p', 'telemetry_silence_sec:=0.6'])
    try:
        assert rig.ready()
        time.sleep(1.5)                                      # 무수신 기한의 두 배 넘게
        state = rig.state()
        link = state['input_link']
        assert link['status'] == 'ok' and link['connects'] == 1 and link['disconnects'] == 0
        assert link['packets']['heartbeat'] >= 10
        assert sum(n for name, n in link['packets'].items() if name != 'heartbeat') == 0
        for name, inp in state['robots']['r1']['inputs'].items():
            assert inp['status'] == 'never', name
        assert state['shared']['observations']['status'] == 'never'
        assert state['shared']['map']['status'] == 'never'
        relay.quiet()
        t0 = time.monotonic()
        assert wait_for(lambda: rig.state()['input_link']['status'] != 'ok', 3.0)
        assert 0.3 <= time.monotonic() - t0 <= 1.5
        assert relay.wait_client(after=1)                    # 끊고 다시 접속했다
        relay.resume()
        assert wait_for(lambda: rig.state()['input_link']['status'] == 'ok')
        assert rig.state()['input_link']['connects'] >= 2
    finally:
        rig.close()
        relay.stop()


# ---- R6: 비상 정지 송신
def _gaps(relay, target):
    times = [t for t, on, who, _ in relay.estops if on and who == target]
    return [round(b - a, 2) for a, b in zip(times, times[1:])]


def test_all_on_repeats_every_second_and_off_is_sent_once():
    """전체 켬은 즉시 1번 + 1 s마다, 해제는 1번이고 그 뒤에는 아무것도 나가지 않는다 (로봇 1대)."""
    relay = FakeRelayV2(heartbeat_sec=0.1)
    rig = Rig(relay)
    try:
        assert rig.ready()
        time.sleep(0.4)
        assert relay.received() == []                        # 누르기 전에는 보내지 않는다
        t0 = time.monotonic()
        code, out = rig.estop(True)
        assert code == 200 and out['robots'] == ['r1']
        assert wait_for(lambda: relay.received() == [(True, 'r1')], 0.5)
        assert relay.estops[0][0] - t0 < 0.3                 # 즉시
        assert wait_for(lambda: len(relay.received()) == 3, 3.0)
        assert relay.received() == [(True, 'r1')] * 3
        for gap in _gaps(relay, 'r1'):
            assert 0.8 <= gap <= 1.3, gap
        code, out = rig.estop(False)
        assert code == 200
        assert wait_for(lambda: relay.received()[-1] == (False, 'r1'), 0.5)
        count = len(relay.received())
        time.sleep(1.5)
        assert len(relay.received()) == count                # 해제 뒤 반복 없음, 해제도 1번
        assert relay.received().count((False, 'r1')) == 1
        assert relay.other == []
        link = rig.state()['input_link']
        assert link['estop_sent'] == count and link['estop_send_failures'] == 0
        assert link['last_estop']['on'] is False and link['last_estop']['targets'] == ['r1']
    finally:
        rig.close()
        relay.stop()


def test_targets_follow_the_per_robot_rules_with_two_robots():
    """전체 켬·r2만 해제·전체 해제·r2만 켬·해제에서 받은 종류 9가 로봇별 규칙과 같다."""
    relay = FakeRelayV2(heartbeat_sec=0.1)
    rig = Rig(relay, TWO)
    try:
        assert rig.ready()
        assert rig.estop(True)[0] == 200                     # 전체 켬
        assert wait_for(lambda: len(relay.received()) >= 2, 0.5)
        assert relay.received()[:2] == [(True, 'r1'), (True, 'r2')]
        assert rig.estop(False, 'r2')[0] == 200              # 전체 켬 중 r2만 해제
        assert wait_for(lambda: (False, 'r2') in relay.received(), 0.5)
        mark = len(relay.received())
        assert relay.received()[mark - 1] == (False, 'r2')
        time.sleep(2.3)
        after = relay.received()[mark:]
        assert after and set(after) == {(True, 'r1')}        # r1 켬만 이어지고 r2는 다시 켜지 않는다
        state = rig.state()['estop']
        assert state['sending_robots'] == ['r1']
        assert rig.estop(False)[0] == 200                    # 전체 해제: 켜지 않은 r2에도 1번
        assert wait_for(lambda: relay.received()[-2:] == [(False, 'r1'), (False, 'r2')], 0.5)
        mark = len(relay.received())
        time.sleep(1.4)
        assert relay.received()[mark:] == []
        assert rig.estop(True, 'r2')[0] == 200               # r2만 켬
        assert wait_for(lambda: len(relay.received()) >= mark + 2, 2.0)
        assert set(relay.received()[mark:]) == {(True, 'r2')}
        assert rig.estop(False, 'r2')[0] == 200              # r2만 해제
        assert wait_for(lambda: relay.received()[-1] == (False, 'r2'), 0.5)
        mark = len(relay.received())
        time.sleep(1.4)
        assert relay.received()[mark:] == []
        # 대상은 늘 로봇 ID다 (전문의 「전체」 빈 값을 쓰지 않는다)
        assert {target for _, target in relay.received()} == {'r1', 'r2'}
        assert rig.estop(True, 'r3')[0] == 400 and len(relay.received()) == mark
        log = rig.state()['estop']['log']
        assert log[0]['label'] == '비상 정지 해제 (중계 경유)' and 'failed' not in log[0]
    finally:
        rig.close()
        relay.stop()


# ---- R7: 보낼 수 없을 때
BLOCKED = '정지 요청을 보낼 수 없음(중계 끊김)'


def test_on_while_disconnected_is_503_and_resumes_after_reconnect():
    """끊긴 동안 켬은 503과 사유다. 관제는 켬을 기억하고, 다시 접속되면 보낸 뒤 1 s마다 잇는다."""
    relay = FakeRelayV2(heartbeat_sec=0.1)
    port = relay.port
    rig = Rig(relay)
    try:
        assert rig.ready()
        relay.stop()
        assert wait_for(lambda: not rig.node.relay.current()[1])
        code, out = rig.estop(True)
        assert code == 503 and out['error'].startswith(BLOCKED)
        state = rig.state()
        est = state['estop']
        assert est['path'] == 'relay' and est['can_send'] is False
        assert est['sending'] is True and est['last_on'] is None    # 기억하지만 보낸 적은 없다
        assert est['log'][0]['kind'] == 'on' and est['log'][0]['failed'] == '중계 끊김'
        assert state['input_link']['estop_send_failures'] == 1
        assert state['input_link']['last_estop'] is None
        relay = FakeRelayV2(port, heartbeat_sec=0.1)
        assert wait_for(lambda: rig.node.relay.current()[1], 8.0)
        t0 = time.monotonic()
        assert wait_for(lambda: relay.received() == [(True, 'r1')], 0.6)   # 다음 틱에 바로
        assert wait_for(lambda: len(relay.received()) == 3, 3.0)
        assert relay.received() == [(True, 'r1')] * 3 and time.monotonic() - t0 < 3.0
        for gap in _gaps(relay, 'r1'):
            assert 0.8 <= gap <= 1.3, gap
        est = rig.state()['estop']
        assert est['can_send'] is True and est['last_on'] is not None
    finally:
        rig.close()
        relay.stop()


def test_off_while_disconnected_is_503_and_is_never_sent_later():
    """끊긴 동안 해제는 503이고 상태를 바꾸지 않으며, 다시 접속된 뒤에도 저절로 나가지 않는다."""
    relay = FakeRelayV2(heartbeat_sec=0.1)
    port = relay.port
    rig = Rig(relay, TWO)
    try:
        assert rig.ready()
        assert rig.estop(True, 'r1')[0] == 200
        assert wait_for(lambda: relay.received() == [(True, 'r1')], 0.5)
        relay.stop()
        assert wait_for(lambda: not rig.node.relay.current()[1])
        for robot in ('r1', 'r2', None):
            code, out = rig.estop(False, robot)
            assert code == 503 and out['error'].startswith(BLOCKED)
            assert '나중에 보내지도 않습니다' in out['error']
        est = rig.state()['estop']
        assert est['sending_robots'] == ['r1'] and est['last_off'] is None
        assert [e['kind'] for e in est['log'][:3]] == ['off', 'off', 'off']
        assert all(e['failed'] == '중계 끊김' for e in est['log'][:3])
        relay = FakeRelayV2(port, heartbeat_sec=0.1)
        assert wait_for(lambda: rig.node.relay.current()[1], 8.0)
        time.sleep(2.4)
        got = relay.received()
        assert got and set(got) == {(True, 'r1')}            # 켬 반복만 이어지고 해제는 없다
        assert rig.state()['estop']['sending_robots'] == ['r1']
        assert rig.estop(False, 'r1')[0] == 200              # 다시 누르면 그때 한 번 나간다
        assert wait_for(lambda: relay.received()[-1] == (False, 'r1'), 0.5)
    finally:
        rig.close()
        relay.stop()


def test_nothing_is_sent_after_reconnect_when_only_a_failed_off_was_asked():
    """켠 적 없이 실패한 해제만 있었으면 다시 접속된 뒤 아무것도 나가지 않는다."""
    relay = FakeRelayV2(heartbeat_sec=0.1)
    port = relay.port
    rig = Rig(relay)
    try:
        assert rig.ready()
        relay.stop()
        assert wait_for(lambda: not rig.node.relay.current()[1])
        assert rig.estop(False)[0] == 503
        relay = FakeRelayV2(port, heartbeat_sec=0.1)
        assert wait_for(lambda: rig.node.relay.current()[1], 8.0)
        time.sleep(1.6)
        assert relay.received() == [] and relay.other == []
        assert rig.state()['estop']['sending'] is False
    finally:
        rig.close()
        relay.stop()


def test_connected_but_nothing_received_yet_cannot_send():
    """접속은 됐지만 이 연결에서 아무것도 받지 못했으면 보낼 수 없다고 답한다 (받아 주기만 하는 통로 대비)."""
    relay = FakeRelayV2()                                    # 연결 확인을 보내지 않는다
    rig = Rig(relay)
    try:
        assert relay.wait_client()
        time.sleep(0.3)
        assert rig.state()['estop']['can_send'] is False
        assert rig.state()['input_link']['status'] != 'ok'
        code, out = rig.estop(True)
        assert code == 503 and '정지 요청을 보낼 수 없음' in out['error']
        assert '확인 전' in out['error']
        time.sleep(0.5)
        assert relay.received() == []
        assert relay.heartbeat()                             # 첫 패킷이 오면 기억한 켬이 나간다
        assert wait_for(lambda: relay.received()[:1] == [(True, 'r1')], 1.0)
    finally:
        rig.close()
        relay.stop()


# ---- R8: 확인 판정
def test_old_stop_reason_does_not_confirm_after_reconnect():
    """끊긴 뒤와 다시 접속한 직후에는 옛 정지 사유로 「확인」을 보이지 않고, 새 종류 5 뒤에 돌아온다."""
    relay = FakeRelayV2(heartbeat_sec=0.1)
    rig = Rig(relay)
    try:
        assert rig.ready()
        assert relay.send(5, stop_reason(2), 1)
        assert rig.estop(True)[0] == 200
        assert wait_for(lambda: rig.state()['estop']['confirmation'] == 'confirmed')
        est = rig.state()['estop']
        assert est['per_robot']['r1']['reason_current'] is True
        assert est['reason_stale_robots'] == []
        relay.drop()
        assert wait_for(lambda: rig.state()['estop']['confirmation'] != 'confirmed', 1.0)
        assert relay.wait_client(after=1, timeout=8.0) and rig.ready()
        # 다시 접속했고 연결 확인만 왔다: 옛 값(비상 정지)이 남아 있어도 「확인」이 아니다
        for _ in range(5):
            state = rig.state()
            inp = state['robots']['r1']['inputs']['stop_reason']
            assert state['input_link']['status'] == 'ok'
            assert state['estop']['confirmation'] == 'unconfirmed'
            assert state['estop']['per_robot']['r1']['confirmation'] == 'unconfirmed'
            assert state['estop']['per_robot']['r1']['reason_current'] is False
            assert state['estop']['reason_stale_robots'] == ['r1']
            assert inp['status'] == 'stale' and inp['relay_stale'] is True
            assert inp['value']['code'] == 2                 # 값은 지우지 않고 오래됨으로만
            time.sleep(0.1)
        assert relay.send(5, stop_reason(2), 1)
        assert wait_for(lambda: rig.state()['estop']['confirmation'] == 'confirmed')
        state = rig.state()
        inp = state['robots']['r1']['inputs']['stop_reason']
        assert inp['status'] == 'ok' and 'relay_stale' not in inp
        assert state['estop']['per_robot']['r1']['reason_current'] is True
    finally:
        rig.close()
        relay.stop()


def test_never_received_stays_not_received_and_other_source_is_not_shown_from_old_value():
    """받은 적 없는 로봇은 「수신 전」 그대로이고, 옛 값으로 「다른 곳에서 켬」도 보이지 않는다."""
    relay = FakeRelayV2(heartbeat_sec=0.1)
    rig = Rig(relay, TWO)
    try:
        assert rig.ready()
        assert relay.send(5, stop_reason(2), 1)              # r1만, 관제가 켠 것은 아님
        assert wait_for(
            lambda: rig.state()['estop']['per_robot']['r1']['confirmation'] == 'other')
        state = rig.state()
        assert state['robots']['r2']['inputs']['stop_reason']['status'] == 'never'
        assert state['estop']['per_robot']['r2']['confirmation'] == 'none'
        assert state['estop']['reason_stale_robots'] == ['r2']
        relay.drop()
        assert relay.wait_client(after=1, timeout=8.0) and rig.ready()
        state = rig.state()
        r1 = state['robots']['r1']['inputs']['stop_reason']
        r2 = state['robots']['r2']['inputs']['stop_reason']
        assert r1['status'] == 'stale' and r1['relay_stale'] is True
        assert r2['status'] == 'never'
        assert state['estop']['per_robot']['r1']['confirmation'] == 'none'
        assert state['estop']['confirmation'] == 'none'
        assert state['estop']['reason_stale_robots'] == ['r1', 'r2']
    finally:
        rig.close()
        relay.stop()


# ---- R10: /api/state 키
V1_LINK_KEYS = {'mode', 'host', 'port', 'status', 'since', 'idle_s', 'last_received', 'packets',
                'format_errors', 'decode_errors', 'connects', 'disconnects', 'last_error'}
ESTOP_KEYS = {'sending', 'on_since', 'last_on', 'last_off', 'repeat_sec', 'last_latency_ms',
              'confirmation', 'per_robot', 'sending_robots', 'log'}


def test_state_only_adds_keys():
    """/api/state는 기존 키를 그대로 두고 판·종류별 수·버린 수·마지막 비상 정지·실패 수를 더한다."""
    relay = FakeRelayV2(heartbeat_sec=0.1)
    rig = Rig(relay)
    try:
        assert rig.ready()
        code, _, body = rig.get('/api/state')
        state = json.loads(body)
        link = state['input_link']
        assert code == 200 and V1_LINK_KEYS <= set(link)
        assert link['mode'] == 'telemetry' and link['version'] == 2
        assert set(link['packets']) == {
            'heartbeat', 'image', 'observations', 'odom', 'robot_status', 'stop_reason',
            'map', 'cctv_image', 'cctv_observations'}
        assert link['dropped'] == 0 and link['dropped_by'] == {}
        assert link['estop_sent'] == 0 and link['estop_send_failures'] == 0
        assert link['last_estop'] is None and link['last_estop_failure'] is None
        assert link['version_mismatch'] is None and link['ready'] is True
        assert ESTOP_KEYS <= set(state['estop'])
        assert state['estop']['path'] == 'relay' and state['estop']['can_send'] is True
        assert rig.estop(True)[0] == 200
        last = json.loads(rig.get('/api/state')[2])['input_link']['last_estop']
        assert last['on'] is True and last['targets'] == ['r1']
        assert 0 <= last['age_s'] < 2 and last['wall'] > 0
        # ROS 직접 경로와 같은 이름의 값은 뜻이 같다: 로봇 칸의 입력 이름이 그대로다
        assert set(state['robots']['r1']['inputs']) >= {
            'camera', 'odom', 'robot_status', 'battery', 'stop_reason'}
    finally:
        rig.close()
        relay.stop()


# ------------------------------------------------------------------ 화면 문구 (R7·R8·R9)
def _relay_state(can_send, stale=False):
    s = _state({'r1': '없음', 'r2': '없음'},
               {'r1': _pr(True, 'unconfirmed'), 'r2': _pr(False, 'none')}, 'unconfirmed',
               [{'kind': 'on', 'label': '비상 정지 켬 (중계 경유)', 'operator': '갑', 'wall': 1.0,
                 'latency_ms': None, 'robot': None, 'robots': ['r1', 'r2']}])
    s['estop'].update(path='relay', can_send=can_send)
    if stale:
        s['robots']['r1']['inputs']['stop_reason'].update(status='stale', relay_stale=True)
    return s


@pytest.fixture(scope='module')
def page():
    states = {
        'direct': _state({'r1': '없음', 'r2': '없음'},
                         {'r1': _pr(False, 'none'), 'r2': _pr(False, 'none')}, 'none'),
        'relay': _relay_state(True),
        'relay_down': _relay_state(False, stale=True),
    }
    one = _state({'r1': '없음'}, {'r1': _pr(False, 'none')}, 'none')
    one['estop'].update(path='relay', can_send=True)
    states['relay_one'] = one
    done = subprocess.run(['node', '-e', JS, str(HTML), json.dumps(states)],
                          capture_output=True, text=True)
    assert done.returncode == 0, done.stderr
    return json.loads(done.stdout)


@needs_node
def test_page_path_text_follows_the_path(page):
    """직접 경로의 문구는 그대로이고, 중계 경유에서는 「로봇에 직접」이라고 하지 않는다."""
    assert '임무 서버를 거치지 않고 로봇 안전 감시에 바로 보냄' in page['direct']['txt']
    assert '중계' not in page['direct']['txt']
    assert '에 직접)' in page['direct']['dlgAll']['title']
    for key in ('relay', 'relay_down', 'relay_one'):
        shown = json.dumps([page[key]['txt'], page[key]['dlgAll'], page[key]['dlgR2']],
                           ensure_ascii=False)
        assert '로봇에 직접' not in shown and '바로 보냄' not in shown, key
    assert '중계를 거쳐 로봇 안전 감시에 보냄' in page['relay']['txt']
    assert '보낼 수 없음' not in page['relay']['txt']


@needs_node
def test_page_says_it_cannot_send_while_the_relay_is_down(page):
    """보낼 수 없을 때 화면에 「정지 요청을 보낼 수 없음(중계 끊김)」이 보인다."""
    assert '정지 요청을 보낼 수 없음(중계 끊김)' in page['relay_down']['txt']


@needs_node
def test_page_does_not_read_old_reason_as_not_stopped(page):
    """새 정지 사유를 받지 못한 로봇은 「없음」만 보이지 않고 지금 정지 여부를 모른다고 적는다."""
    row = page['relay_down']['rows'][0]
    assert '지금 정지 여부 모름' in row and '새 값을 받지 못함' in row
    assert '지금 정지 여부 모름' not in page['relay']['rows'][0]
    assert '지금 정지 여부 모름' not in page['relay_down']['rows'][1]


@needs_node
def test_release_dialog_warns_about_late_arrival_on_the_relay_path(page):
    """중계 경유의 해제 확인 창은 늦게 닿을 수 있음과 로봇 주변 확인을 적는다 (전체·한 대·1대 구성)."""
    for dialog in (page['relay']['dlgAll'], page['relay']['dlgR2'],
                   page['relay_one']['dlgAll']):
        assert '중계 경유' in dialog['title']
        assert '늦게 닿을 수 있습니다' in dialog['body'] and '로봇 주변' in dialog['body']
        assert '중계를 거쳐' in dialog['note']
        # 직접 경로의 안내(다시 출발하지 않음, 다른 곳에서 켠 정지)도 그대로 남는다
        assert '이전 목표로 다시 출발하지 않습니다' in dialog['body']
    assert 'R2 한 대' in page['relay']['dlgR2']['body']
    assert '늦게 닿을' not in page['direct']['dlgAll']['body']


def test_page_marks_failed_requests_in_the_log():
    """기록의 보내지 못한 요청에는 「보내지 못함」 표시가 붙는다."""
    text = HTML.read_text('utf-8')
    assert 'l.failed' in text and '보내지 못함' in text
    assert '비상 정지 기록 (중계 경유)' in text
    assert '비상 정지 기록 (로봇에 직접, 임무 서버를 거치지 않음)' in text
