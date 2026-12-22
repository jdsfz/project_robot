"""
중계(텔레메트리) 입력 경로 시험 (작업 23, D-C3): 가짜 중계 서버(실제 소켓)로 파라미터·구독·값·끊김·다시 접속을 본다.

임무 서버 패키지(robot_mission)를 가져오지 않는다. 전문은 이 시험이 TELEMETRY.md의 형식대로 직접 만든다.
"""
import os
import socket
import threading
import time

import pytest

from robot_console import telemetry_link as tl

DOMAIN = '95'


# ------------------------------------------------------------------ 가짜 중계 서버
class FakeRelay:
    """한 번에 한 손님만 받아 시험이 정한 바이트를 보내는 TCP 서버."""

    def __init__(self, port=0):
        self.sock = socket.socket()
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(('127.0.0.1', port))
        self.sock.listen(4)
        self.sock.settimeout(0.05)
        self.port = self.sock.getsockname()[1]
        self.client = None
        self.accepted = 0
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._thread = threading.Thread(target=self._accept, daemon=True)
        self._thread.start()

    def _accept(self):
        while not self._stop.is_set():
            try:
                client, _ = self.sock.accept()
            except (socket.timeout, OSError):
                continue
            with self._lock:
                if self.client is not None:
                    self.client.close()
                self.client = client
                self.accepted += 1

    def wait_client(self, timeout=4.0, after=0):
        """
        손님을 받아 적을 때까지 기다린다.

        링크가 「연결됨」이 된 것과 수락 스레드가 손님을 적은 것은 다른 시점이다. 보내기 전에 이것을 부른다.
        after를 주면 받은 손님 수가 그보다 많아질 때까지 기다린다 (재접속한 새 손님인지 확인).
        """
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self._lock:
                if self.client is not None and self.accepted > after:
                    return True
            time.sleep(0.01)
        return False

    def send_raw(self, data):
        with self._lock:
            client = self.client
        if client is None:
            return False
        try:
            client.sendall(data)
        except OSError:
            return False
        return True

    def send(self, kind, payload):
        return self.send_raw(tl.encode_packet(kind, payload))

    def drop(self):
        """지금 손님 연결을 닫는다."""
        with self._lock:
            client, self.client = self.client, None
        if client is not None:
            try:
                client.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            client.close()

    def stop(self):
        self._stop.set()
        self.drop()
        self.sock.close()
        self._thread.join(2.0)


def wait_for(cond, timeout=4.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.02)
    return False


# ------------------------------------------------------------------ 전문 (ROS 없이)
def test_parse_header_accepts_the_five_kinds_and_limits():
    for kind in range(1, 6):
        assert tl.parse_header(tl.HEADER.pack(b'CTM1', kind, 10)) == (kind, 10)
    assert tl.parse_header(tl.HEADER.pack(b'CTM1', 1, tl.MAX_PAYLOAD)) == (1, tl.MAX_PAYLOAD)


@pytest.mark.parametrize('raw,text', [
    (tl.HEADER.pack(b'XXXX', 1, 10), '표식'),
    (tl.HEADER.pack(b'CTM1', 0, 10), '모르는 종류'),
    (tl.HEADER.pack(b'CTM1', 6, 10), '모르는 종류'),
    (tl.HEADER.pack(b'CTM1', 1, 0), '길이'),
    (tl.HEADER.pack(b'CTM1', 1, tl.MAX_PAYLOAD + 1), '길이'),
])
def test_parse_header_rejects_format_errors(raw, text):
    with pytest.raises(tl.FormatError, match=text):
        tl.parse_header(raw)


def test_ctm2_is_an_unsupported_version():
    with pytest.raises(tl.FormatError, match='지원하지 않는 전문 판'):
        tl.parse_header(tl.HEADER.pack(b'CTM2', 1, 10))


def test_check_port_and_host():
    assert tl.check_port(18766) == 18766 and tl.check_host(' 127.0.0.1 ') == '127.0.0.1'
    for bad in (0, 65536, -1, '18766', 1.5, True, None):
        with pytest.raises(ValueError):
            tl.check_port(bad)
    for bad in ('', '  ', 5, None):
        with pytest.raises(ValueError):
            tl.check_host(bad)


# ------------------------------------------------------------------ 연결 관리 (ROS 없이)
class Recorder:
    def __init__(self, fail_on=()):
        self.got = []
        self.fail_on = fail_on
        self.logs = []

    def handler(self, kind, payload):
        if kind in self.fail_on:
            raise ValueError('깨진 CDR')
        self.got.append((kind, payload))

    def log(self, level, text):
        self.logs.append((level, text))


def make_link(port, rec, **kw):
    kw.setdefault('silence_sec', 30.0)       # 시험이 따로 정하지 않으면 silent가 끼어들지 않게 길게
    link = tl.TelemetryLink('127.0.0.1', port, rec.handler, rec.log, reconnect_sec=0.05,
                            max_reconnect_sec=0.1, connect_timeout=0.3, **kw)
    link.start()
    return link


def test_status_connecting_then_ok_then_lost_then_ok_again():
    relay = FakeRelay()
    port = relay.port
    rec = Recorder()
    link = make_link(port, rec)
    try:
        assert wait_for(lambda: link.view()['status'] == tl.STATUS_OK)
        view = link.view()
        assert view['mode'] == 'telemetry' and view['connects'] == 1
        assert relay.wait_client()                               # 손님을 적은 뒤에 보낸다
        assert relay.send(tl.KIND_STOP_REASON, b'\x00') and wait_for(lambda: rec.got)
        assert link.view()['packets']['stop_reason'] == 1
        assert link.view()['last_received'] is not None
        relay.drop()
        assert wait_for(lambda: link.view()['status'] == tl.STATUS_LOST)
        assert link.view()['disconnects'] == 1 and link.view()['last_error']
        assert relay.wait_client(after=1)                        # 새 손님
        assert wait_for(lambda: link.view()['status'] == tl.STATUS_OK)
        assert link.view()['connects'] == 2                      # 다시 접속
    finally:
        assert link.close(2.0)
        relay.stop()


def test_never_connected_stays_connecting_not_lost():
    probe = socket.socket()
    probe.bind(('127.0.0.1', 0))
    port = probe.getsockname()[1]
    probe.close()                                                # 아무도 듣지 않는 포트
    rec = Recorder()
    link = make_link(port, rec)
    try:
        assert wait_for(lambda: link.view()['last_error'])
        view = link.view()
        assert view['status'] == tl.STATUS_CONNECTING and view['connects'] == 0
        assert view['last_received'] is None
        time.sleep(0.4)                                          # 계속 실패해도 같은 오류는 한 번만 로그
        assert len([x for x in rec.logs if '연결 실패' in x[1]]) == 1
    finally:
        assert link.close(2.0)


@pytest.mark.parametrize('bad,text', [
    (tl.HEADER.pack(b'ABCD', 1, 4) + b'xxxx', '표식'),
    (tl.HEADER.pack(b'CTM1', 9, 4) + b'xxxx', '모르는 종류'),
    (tl.HEADER.pack(b'CTM1', 1, 0), '길이'),
    (tl.HEADER.pack(b'CTM1', 1, tl.MAX_PAYLOAD + 1), '길이'),
    (tl.HEADER.pack(b'CTM2', 1, 4) + b'xxxx', '지원하지 않는 전문 판'),
])
def test_format_error_closes_connection_counts_and_reconnects(bad, text):
    relay = FakeRelay()
    rec = Recorder()
    link = make_link(relay.port, rec)
    try:
        assert wait_for(lambda: link.view()['status'] == tl.STATUS_OK)
        assert relay.wait_client()
        relay.send_raw(bad)
        assert wait_for(lambda: link.view()['format_errors'] == 1)
        assert wait_for(lambda: text in (link.view()['last_error'] or ''))
        assert wait_for(lambda: link.view()['connects'] == 2)    # 닫고 다시 접속
        assert relay.wait_client(after=1)                        # 닫힌 옛 손님이 아니라 새 손님에게 보낸다
        assert relay.send(tl.KIND_STOP_REASON, b'\x01') and wait_for(lambda: rec.got)
    finally:
        assert link.close(2.0)
        relay.stop()


def test_decode_failure_drops_only_that_packet_and_logs_once():
    relay = FakeRelay()
    rec = Recorder(fail_on=(tl.KIND_ODOM,))
    link = make_link(relay.port, rec)
    try:
        assert wait_for(lambda: link.view()['status'] == tl.STATUS_OK) and relay.wait_client()
        for _ in range(3):
            relay.send(tl.KIND_ODOM, b'garbage')
        relay.send(tl.KIND_STOP_REASON, b'\x02')
        assert wait_for(lambda: rec.got and link.view()['decode_errors'] == 3)
        view = link.view()
        assert view['connects'] == 1 and view['status'] == tl.STATUS_OK     # 연결은 그대로
        assert view['packets']['odom'] == 0 and view['packets']['stop_reason'] == 1
        assert '깨진 CDR' in view['last_error']
        assert len([x for x in rec.logs if '처리 실패' in x[1]]) == 1        # 같은 오류는 반복해 찍지 않음
    finally:
        assert link.close(2.0)
        relay.stop()


def test_open_but_silent_connection_becomes_silent_then_ok_again():
    """연결은 열려 있는데 아무것도 안 오면 silent (「중계 정상」으로 보이지 않음). 다시 오면 ok."""
    relay = FakeRelay()
    rec = Recorder()
    link = make_link(relay.port, rec, silence_sec=0.3, reconnect_after_sec=30.0)
    try:
        assert wait_for(lambda: link.view()['status'] == tl.STATUS_OK) and relay.wait_client()
        assert wait_for(lambda: link.view()['status'] == tl.STATUS_SILENT)
        view = link.view()
        assert view['connects'] == 1 and view['disconnects'] == 0     # 연결은 그대로 열려 있음
        assert view['idle_s'] >= 0.3 and view['since'] is not None
        relay.send(tl.KIND_STOP_REASON, b'\x01')
        assert wait_for(lambda: link.view()['status'] == tl.STATUS_OK)  # 다시 보내면 ok
    finally:
        assert link.close(2.0)
        relay.stop()


def test_connection_silent_for_too_long_is_closed_and_reopened():
    relay = FakeRelay()
    rec = Recorder()
    link = make_link(relay.port, rec, silence_sec=0.2, reconnect_after_sec=0.8)
    try:
        assert wait_for(lambda: link.view()['connects'] == 1)
        assert wait_for(lambda: link.view()['connects'] >= 2, 5.0)    # 멈춘 연결을 직접 닫고 다시 접속
        assert wait_for(lambda: '수신 없음' in (link.view()['last_error'] or ''))
    finally:
        assert link.close(2.0)
        relay.stop()


def test_partial_packet_stall_does_not_hang_forever():
    """패킷 도중에 멈춰도 읽기 제한 시간 뒤 닫고 다시 접속한다 (여기서는 제한을 짧게 줄여 확인)."""
    relay = FakeRelay()
    rec = Recorder()
    old = tl.PACKET_TIMEOUT_SEC
    tl.PACKET_TIMEOUT_SEC = 0.4
    link = make_link(relay.port, rec)
    try:
        assert wait_for(lambda: link.view()['connects'] == 1) and relay.wait_client()
        relay.send_raw(tl.HEADER.pack(b'CTM1', 5, 10) + b'ab')       # 본문 10바이트 중 2바이트만
        assert wait_for(lambda: link.view()['connects'] >= 2, 5.0)
    finally:
        tl.PACKET_TIMEOUT_SEC = old
        assert link.close(2.0)
        relay.stop()


def test_check_silence():
    assert tl.check_silence(3) == 3.0 and tl.check_silence(0.5) == 0.5
    for bad in (0, -1, float('inf'), float('nan'), '3', None, True):
        with pytest.raises(ValueError):
            tl.check_silence(bad)


def test_close_ends_thread_even_while_waiting_for_data_or_connecting():
    relay = FakeRelay()
    rec = Recorder()
    link = make_link(relay.port, rec)
    assert wait_for(lambda: link.view()['status'] == tl.STATUS_OK)
    t0 = time.monotonic()
    assert link.close(2.0) and not link.alive() and time.monotonic() - t0 < 1.5
    relay.stop()
    rec2 = Recorder()
    never = make_link(1, rec2)                                   # 접속이 계속 실패하는 중
    time.sleep(0.15)
    assert never.close(2.0) and not never.alive()


# ------------------------------------------------------------------ 실제 노드
def _start(args):
    os.environ['ROS_DOMAIN_ID'] = DOMAIN
    import rclpy
    rclpy.init(args=['--ros-args', '-p', 'http_port:=0'] + args)


def _stop(node=None):
    import rclpy
    if node is not None:
        if node.relay is not None:
            assert node.relay.close(2.0)
        node.server.shutdown()
        node.server.server_close()
        node.destroy_node()
    rclpy.try_shutdown()


class NodeRig:
    def __init__(self, args):
        from robot_console.console_node import ConsoleNode
        _start(args)
        self.node = ConsoleNode()

    def close(self):
        _stop(self.node)

    def topics(self):
        return sorted(s.topic_name for s in self.node.subscriptions)


@pytest.mark.parametrize('args', [
    ['-p', 'input_link:=Telemetry'], ['-p', 'input_link:=tcp'],
    ['-p', 'input_link:=telemetry', '-p', 'telemetry_port:=0'],
    ['-p', 'input_link:=telemetry', '-p', 'telemetry_port:=65536'],
    ['-p', 'input_link:=telemetry', '-p', 'telemetry_port:=abc'],
    ['-p', 'telemetry_host:=""'],
    ['-p', 'input_link:=telemetry', '-p', 'telemetry_silence_sec:=0.0'],
    ['-p', 'input_link:=telemetry', '-p', 'telemetry_silence_sec:=-1.0'],
])
def test_bad_parameters_refuse_to_start(args):
    from rclpy.exceptions import InvalidParameterTypeException
    from robot_console.console_node import ConsoleNode
    _start(args)
    try:
        # 숫자가 아닌 값은 ROS가 파라미터 형식으로 먼저 거부한다 (어느 쪽이든 시작하지 않음)
        with pytest.raises((ValueError, InvalidParameterTypeException)):
            ConsoleNode()
    finally:
        _stop()


@pytest.mark.parametrize('robots', [
    ['-p', 'robots:=[r1,r2]', '-p', 'robot_names:=[R1,R2]', '-p', 'robot_prefixes:=["","/r2"]'],
    ['-p', 'robots:=[r2]', '-p', 'robot_names:=[R2]', '-p', 'robot_prefixes:=[""]'],
    ['-p', 'robots:=[r1]', '-p', 'robot_names:=[R1]', '-p', 'robot_prefixes:=[/r1]'],
])
def test_telemetry_requires_one_robot_r1_without_prefix(robots):
    from robot_console.console_node import ConsoleNode
    _start(['-p', 'input_link:=telemetry'] + robots)
    try:
        with pytest.raises(ValueError, match='r1 하나'):
            ConsoleNode()
    finally:
        _stop()


def test_default_is_ros_and_keeps_the_five_subscriptions():
    rig = NodeRig([])
    try:
        node = rig.node
        assert node.input_link == 'ros' and node.relay is None
        assert node.state()['input_link'] == {'mode': 'ros'}
        topics = rig.topics()
        for t in ('/camera/image_raw', '/perception/observations', '/odom', '/robot/status',
                  '/safety/stop_reason', '/map'):
            assert t in topics
        inputs = node.state()['robots']['r1']['inputs']['odom']
        assert 'via_relay' not in inputs                         # ros일 때 화면은 지금과 같다
    finally:
        rig.close()


def test_telemetry_makes_no_input_subscriptions_but_keeps_map_cctv_estop():
    relay = FakeRelay()
    rig = NodeRig(['-p', 'input_link:=telemetry', '-p', f'telemetry_port:={relay.port}',
                   '-p', 'cctv_topic:=/cctv/image_raw'])
    try:
        topics = rig.topics()
        for gone in ('/camera/image_raw', '/camera/image_raw/compressed',
                     '/perception/observations', '/odom', '/robot/status', '/safety/stop_reason'):
            assert gone not in topics
        assert '/map' in topics and '/cctv/image_raw' in topics
        assert list(rig.node.estop_pubs) == ['r1']               # 비상 정지 발행은 그대로
    finally:
        rig.close()
        relay.stop()


def _messages():
    import cv2
    import numpy as np
    from nav_msgs.msg import Odometry
    from project_robot_interfaces.msg import RobotStatus, TargetObservationArray
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import UInt8
    ok, buf = cv2.imencode('.jpg', np.zeros((6, 8, 3), np.uint8))
    assert ok
    image = CompressedImage()
    image.header.stamp.sec, image.header.stamp.nanosec = 7, 500_000_000
    image.format, image.data = 'jpeg', buf.tobytes()
    obs = TargetObservationArray()
    obs.header.stamp.sec = 8
    odom = Odometry()
    odom.header.stamp.sec = 9
    odom.header.frame_id = 'odom'
    odom.pose.pose.position.x = 1.25
    odom.pose.pose.orientation.w = 1.0
    odom.twist.twist.linear.x = 0.5
    status = RobotStatus()
    status.session = 'sess-1'
    status.battery_percent = 80.0
    stop = UInt8()
    stop.data = 2
    return image, obs, odom, status, stop


def _values(node):
    state = node.state()
    inputs = state['robots']['r1']['inputs']
    names = ('camera', 'odom', 'robot_status', 'battery', 'stop_reason')
    out = {n: inputs[n]['value'] for n in names}
    out['observations'] = state['shared']['observations']['value']
    return out


def test_five_kinds_give_the_same_state_values_as_the_ros_callbacks():
    from rclpy.serialization import serialize_message
    image, obs, odom, status, stop = _messages()
    # ROS 경로: 같은 메시지로 콜백을 직접 부른다
    ros = NodeRig([])
    try:
        ros.node.on_compressed('r1', image)
        ros.node.on_observations(obs)
        ros.node.on_odom('r1', odom)
        ros.node.on_robot_status('r1', status)
        ros.node.on_stop_reason('r1', stop)
        expected = _values(ros.node)
    finally:
        ros.close()
    relay = FakeRelay()
    rig = NodeRig(['-p', 'input_link:=telemetry', '-p', f'telemetry_port:={relay.port}',
                   '-p', 'camera_transport:=raw'])           # 영상은 camera_transport와 관계없이 압축
    try:
        assert relay.wait_client()
        for kind, msg in ((1, image), (2, obs), (3, odom), (4, status), (5, stop)):
            assert relay.send(kind, serialize_message(msg))
        assert wait_for(lambda: rig.node.relay.view()['packets']['stop_reason'] == 1)
        got = _values(rig.node)
        assert got == expected
        assert got['camera']['transport'] == 'compressed'
        view = rig.node.state()['input_link']
        assert view['status'] == 'ok' and view['packets'] == {
            'image': 1, 'observations': 1, 'odom': 1, 'robot_status': 1, 'stop_reason': 1}
        item = rig.node.state()['robots']['r1']['inputs']['odom']
        assert item['via_relay'] is True and item['relay_down'] is False
        assert rig.node.camera_jpeg('r1').startswith(b'\xff\xd8')     # 영상 저장소에도 들어감
    finally:
        rig.close()
        relay.stop()


def test_relay_loss_makes_inputs_stale_without_direct_subscription_then_recovers():
    from rclpy.serialization import serialize_message
    image, obs, odom, status, stop = _messages()
    relay = FakeRelay()
    rig = NodeRig(['-p', 'input_link:=telemetry', '-p', f'telemetry_port:={relay.port}',
                   '-p', 'timeouts.odom:=0.3', '-p', 'timeouts.stop_reason:=0.3'])
    try:
        assert relay.wait_client()
        before = rig.topics()
        relay.send(3, serialize_message(odom))
        relay.send(5, serialize_message(stop))
        assert wait_for(lambda: rig.node.relay.view()['packets']['odom'] == 1)
        assert rig.node.state()['robots']['r1']['inputs']['odom']['status'] == 'ok'
        relay.drop()
        assert wait_for(lambda: rig.node.state()['input_link']['status'] == 'lost')
        time.sleep(0.5)
        state = rig.node.state()
        odom_item = state['robots']['r1']['inputs']['odom']
        assert odom_item['status'] == 'stale' and odom_item['relay_down'] is True
        assert state['input_link']['status'] == 'lost' and state['input_link']['since']
        assert rig.topics() == before                                    # 직접 구독으로 우회하지 않음
        assert not any(t in rig.topics() for t in ('/odom', '/safety/stop_reason'))
        # 중계가 살아 있는데 값만 안 오는 경우: 같은 입력이 단절이어도 relay_down은 거짓
        assert relay.wait_client(5.0, after=1)                           # 새 손님
        assert wait_for(lambda: rig.node.state()['input_link']['status'] == 'ok', 5.0)
        time.sleep(0.5)
        later = rig.node.state()['robots']['r1']['inputs']['odom']
        assert later['status'] == 'stale' and later['relay_down'] is False
        relay.send(3, serialize_message(odom))                           # 다시 받으면 회복
        assert wait_for(lambda: rig.node.state()['robots']['r1']['inputs']['odom']['status']
                        == 'ok')
    finally:
        rig.close()
        relay.stop()


def test_node_marks_open_but_silent_relay_as_relay_problem():
    """연결이 열린 채 중계가 멈추면 입력은 「중계 끊김」이 아닌 「중계에서 값 없음」 쪽으로 구분된다 (D1)."""
    from rclpy.serialization import serialize_message
    image, obs, odom, status, stop = _messages()
    relay = FakeRelay()
    rig = NodeRig(['-p', 'input_link:=telemetry', '-p', f'telemetry_port:={relay.port}',
                   '-p', 'telemetry_silence_sec:=0.4', '-p', 'timeouts.odom:=0.3'])
    try:
        assert relay.wait_client()
        relay.send(3, serialize_message(odom))
        assert wait_for(lambda: rig.node.relay.view()['packets']['odom'] == 1)
        assert rig.node.state()['input_link']['status'] == 'ok'
        assert rig.node.state()['robots']['r1']['inputs']['odom']['relay_down'] is False
        assert wait_for(lambda: rig.node.state()['input_link']['status'] == 'silent')
        state = rig.node.state()
        item = state['robots']['r1']['inputs']['odom']
        assert state['input_link']['connects'] == 1 and state['input_link']['disconnects'] == 0
        assert item['status'] == 'stale' and item['relay_down'] is True    # 「중계는 정상」으로 안 보임
        relay.send(3, serialize_message(odom))                             # 다시 오면 회복
        assert wait_for(lambda: rig.node.state()['input_link']['status'] == 'ok')
    finally:
        rig.close()
        relay.stop()


def test_node_counts_bad_packets_and_rejects_ctm2():
    relay = FakeRelay()
    rig = NodeRig(['-p', 'input_link:=telemetry', '-p', f'telemetry_port:={relay.port}'])
    try:
        assert relay.wait_client()
        relay.send(3, b'not a cdr message')                              # 역직렬화 실패
        assert wait_for(lambda: rig.node.state()['input_link']['decode_errors'] == 1)
        assert rig.node.state()['input_link']['status'] == 'ok'
        relay.send_raw(tl.HEADER.pack(b'CTM2', 1, 4) + b'xxxx')          # 지원하지 않는 판
        assert wait_for(lambda: rig.node.state()['input_link']['format_errors'] == 1)
        assert wait_for(lambda: '지원하지 않는 전문 판' in (
            rig.node.state()['input_link']['last_error'] or ''))
    finally:
        rig.close()
        relay.stop()


def test_node_shutdown_ends_the_receive_thread():
    relay = FakeRelay()
    rig = NodeRig(['-p', 'input_link:=telemetry', '-p', f'telemetry_port:={relay.port}'])
    link = rig.node.relay
    assert relay.wait_client() and link.alive()
    t0 = time.monotonic()
    rig.close()
    assert not link.alive() and time.monotonic() - t0 < 3.0
    relay.stop()


def test_page_shows_relay_state_without_part_names():
    from pathlib import Path
    import re
    page = (Path(__file__).resolve().parents[1] / 'web' / 'index.html').read_text('utf-8')
    for needle in ('중계 경유', '중계 끊김', '중계 연결 중', 'relayWhy', 'relayLine', '중계에서 값 없음',
                   '수신 없음'):
        assert needle in page
    part = re.compile(r'(?<![A-Za-z0-9_\-.#$/])[ABCD](?![A-Za-z0-9_\-])')
    assert not [x for x in ('중계 경유 연결됨', '입력 경로') if part.search(x)]
