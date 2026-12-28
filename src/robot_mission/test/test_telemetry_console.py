"""
C 텔레메트리 D 어댑터(telemetry_console) 시험. C 임의, 다른 파트 미합의.

ROS Jazzy와 robot_console(D)이 설치된 환경에서 돈다. 실제 로봇·Gazebo 없이, 가짜 C 텔레메트리
서버(127.0.0.1 임의 포트)로 패킷을 보낸다. ROS는 이 PC 안(LOCALHOST)의 따로 정한 도메인에서만 돈다:
비상 정지 값을 실제로 내는 시험이 있어 밖의 로봇·다른 실행에 닿지 않게 한다.
"""

from contextlib import contextmanager
from http.client import HTTPConnection
import json
import os
import socket
import threading
import time

import cv2
from nav_msgs.msg import Odometry
import numpy as np
from project_robot_interfaces.msg import (
    PpeState, RobotStatus, TargetObservation, TargetObservationArray)
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.serialization import serialize_message
from robot_console import console_node as d_node
from robot_mission import telemetry_console as tc
from robot_mission import telemetry_wire as wire
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Bool, UInt8

# 시험 전용 ROS 도메인 (C 임의, 다른 파트 미합의). 저장소 코드에 고정 번호로 적힌 도메인과 겹치지 않는
# 번호만 골랐다 (고정 번호: 시연 48·49·77, 다른 시험 83~86·88·90·93~100). 번호를 실행 때 고르는 시험·시연
# (예: mission_smoke 20~101 무작위)과는 겹칠 수 있다. 같은 PC에서 이 번호를 쓰는 실행과 동시에 돌리지 않는다.
DOMAINS = (87, 89, 91, 92)
DOMAIN = DOMAINS[os.getpid() % len(DOMAINS)]


@pytest.fixture(autouse=True)
def isolated_ros(monkeypatch):
    """rclpy.init 전에: 이 PC 밖으로 나가지 않는 시험 전용 도메인."""
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('ROS_DOMAIN_ID', str(DOMAIN))
    monkeypatch.delenv('ROS_STATIC_PEERS', raising=False)


def wait_until(fn, timeout=5.0, step=0.02):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        value = fn()
        if value:
            return value
        time.sleep(step)
    return fn()


def free_port():
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


def port_open(port):
    try:
        socket.create_connection(('127.0.0.1', port), 0.3).close()
        return True
    except OSError:
        return False


class FakeServer:
    """C telemetry_server 대신: 손님 하나씩 받아 둔다."""

    def __init__(self):
        self.sock = socket.socket()
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(('127.0.0.1', 0))
        self.sock.listen(4)
        self.port = self.sock.getsockname()[1]
        self.clients = []
        self._cond = threading.Condition()
        self._stop = False
        self._thread = threading.Thread(target=self._accept, daemon=True)
        self._thread.start()

    def _accept(self):
        while not self._stop:
            try:
                conn, _ = self.sock.accept()
            except OSError:
                return
            with self._cond:
                self.clients.append(conn)
                self._cond.notify_all()

    def wait_clients(self, n, timeout=5.0):
        with self._cond:
            return self._cond.wait_for(lambda: len(self.clients) >= n, timeout)

    def send_raw(self, data):
        self.clients[-1].sendall(data)

    def send(self, kind, msg):
        self.send_raw(wire.encode_packet(kind, serialize_message(msg)))

    def drop_client(self):
        c = self.clients[-1]
        c.shutdown(socket.SHUT_RDWR)
        c.close()

    def stop(self):
        self._stop = True
        self.sock.close()
        for c in self.clients:
            try:
                c.close()
            except OSError:
                pass


@pytest.fixture
def server():
    s = FakeServer()
    yield s
    s.stop()


# ---- 순수 함수 ----

def test_port_from_env():
    assert tc.telemetry_port({}) == 18766
    assert tc.telemetry_port({'C_TELEMETRY_PORT': ' '}) == 18766
    assert tc.telemetry_port({'C_TELEMETRY_PORT': '19001'}) == 19001
    for bad in ('abc', '0', '70000'):
        with pytest.raises(ValueError):
            tc.telemetry_port({'C_TELEMETRY_PORT': bad})


def observations_msg():
    msg = TargetObservationArray()
    msg.header.stamp.sec = 12
    msg.camera_id = 'raspbot_cam_0'
    msg.session_id = 's1'
    msg.source_status = TargetObservationArray.SOURCE_CAMERA_OK
    for i, (x, y, w, h) in enumerate(((10, 20, 30, 40), (100, 50, 64, 128)), 1):
        o = TargetObservation()
        o.observation_id = f's1-t{i}-{i}'
        o.track_id = i
        o.track_state = TargetObservation.TRACK_TRACKED
        o.helmet.state = PpeState.NOT_WORN
        o.bbox.x_offset, o.bbox.y_offset, o.bbox.width, o.bbox.height = x, y, w, h
        msg.observations.append(o)
    return msg


def test_observations_value_adds_bbox_and_id():
    value = tc.observations_value(observations_msg())
    assert value['source_status'] == 'CAMERA_OK'
    obs = value['observations']
    assert [o['observation_id'] for o in obs] == ['s1-t1-1', 's1-t2-2']
    assert obs[1]['bbox'] == {'x': 100, 'y': 50, 'width': 64, 'height': 128}
    # D summarize_observations 키는 그대로 있다
    assert obs[0]['helmet'] == 'NOT_WORN' and obs[0]['track_id'] == 1


# ---- 수신기 (ROS 노드 없이) ----

def make_receiver(port, got, fail_kind=None):
    def on_packet(kind, payload):
        if kind == fail_kind:
            raise RuntimeError('처리 실패')
        got.append((kind, payload))
    return tc.TelemetryReceiver('127.0.0.1', port, on_packet, wire.recv_packet,
                                reconnect_sec=0.05, max_reconnect_sec=0.1)


def test_receiver_reconnects_and_survives_bad_input(server):
    got = []
    r = make_receiver(server.port, got, fail_kind=wire.KIND_STOP_REASON)
    r.start()
    try:
        assert server.wait_clients(1)
        assert wait_until(lambda: r.view()['connected'])
        server.send_raw(wire.encode_packet(wire.KIND_ODOM, b'abc'))
        assert wait_until(lambda: got == [(wire.KIND_ODOM, b'abc')])
        # 처리 중 예외: 그 패킷만 버리고 연결 유지
        server.send_raw(wire.encode_packet(wire.KIND_STOP_REASON, b'x'))
        assert wait_until(lambda: r.view()['dropped'] == 1)
        server.send_raw(wire.encode_packet(wire.KIND_ODOM, b'def'))
        assert wait_until(lambda: len(got) == 2)
        assert r.view()['connects'] == 1
        # 상대가 끊음 → 다시 연결
        server.drop_client()
        assert server.wait_clients(2)
        assert wait_until(lambda: r.view()['connects'] == 2 and r.view()['connected'])
        # 틀 깨짐(magic) → 끊고 다시 연결
        server.send_raw(b'XXXX' + b'\x01\x00\x00\x00\x01z')
        assert server.wait_clients(3)
        v = wait_until(lambda: r.view()['connects'] == 3 and r.view())
        assert v['disconnects'] == 2
        assert v['packets']['odom'] == 2 and v['source'] == 'c_tcp'
    finally:
        assert r.close(2.0)
    assert not r.alive()


def test_receiver_without_server_keeps_retrying_and_closes_fast():
    got = []
    r = make_receiver(free_port(), got)
    r.start()
    assert wait_until(lambda: (r.view()['last_error'] or '').startswith('연결 실패'))
    assert not r.view()['connected']
    t0 = time.monotonic()
    assert r.close(2.0)
    assert time.monotonic() - t0 < 1.0


# ---- 노드 (ROS) ----

def ros_args(**params):
    base = {'camera_transport': 'compressed', 'mission_link': 'tcp',
            'mission_tcp_port': str(free_port()), 'http_port': str(free_port()),
            'mission_tcp_reconnect_sec': '0.2'}
    base.update(params)
    args = ['telemetry_console', '--ros-args']
    for k, v in base.items():
        args += ['-p', f'{k}:={v}']
    return args, int(base['http_port'])


@contextmanager
def ros(**params):
    args, http_port = ros_args(**params)
    rclpy.init(args=args)
    try:
        yield http_port
    finally:
        rclpy.try_shutdown()


def jpeg_bytes():
    ok, buf = cv2.imencode('.jpg', np.full((48, 64, 3), 90, np.uint8))
    assert ok
    return buf.tobytes()


def test_node_feeds_all_inputs_from_tcp_only(server):
    with ros(use_sim_time='true') as http_port:
        node = tc.TelemetryConsoleNode(port=server.port)
        try:
            # 직접 구독: /clock(use_sim_time)만. A·B 입력 토픽 구독은 없다.
            topics = {s.topic_name for s in node.subscriptions}
            assert '/clock' in topics
            assert not topics & {'/perception/observations', '/camera/image_raw',
                                 '/camera/image_raw/compressed', '/odom', '/robot/status',
                                 '/safety/stop_reason'}
            # 비상 정지 직접 발행은 D 그대로
            assert '/safety/estop' in {p.topic_name for p in node.publishers}
            assert port_open(http_port)

            assert server.wait_clients(1)
            assert wait_until(lambda: node.state()['telemetry']['connected'])
            jpg = jpeg_bytes()
            img = CompressedImage(format='jpeg', data=jpg)
            img.header.stamp.sec = 7
            odom = Odometry()
            odom.pose.pose.position.x = 1.5
            odom.pose.pose.orientation.w = 1.0
            status = RobotStatus(session='sess1', pose_valid=True, battery_percent=80.0)
            server.send(wire.KIND_IMAGE, img)
            server.send(wire.KIND_OBSERVATIONS, observations_msg())
            server.send(wire.KIND_ODOM, odom)
            server.send(wire.KIND_ROBOT_STATUS, status)
            server.send(wire.KIND_STOP_REASON, UInt8(data=0))

            def all_ok():
                s = node.state()
                inputs = s['robots']['r1']['inputs']
                names = ('camera', 'odom', 'robot_status', 'stop_reason', 'battery')
                return (s['shared']['observations']['status'] == 'ok'
                        and all(inputs[n]['status'] == 'ok' for n in names) and s)
            s = wait_until(all_ok)
            assert s, node.state()
            obs = s['shared']['observations']['value']['observations']
            assert obs[0]['bbox'] == {'x': 10, 'y': 20, 'width': 30, 'height': 40}
            assert obs[1]['observation_id'] == 's1-t2-2'
            inputs = s['robots']['r1']['inputs']
            assert inputs['camera']['value']['transport'] == 'compressed'
            assert inputs['odom']['value']['x'] == 1.5
            assert inputs['robot_status']['value']['session'] == 'sess1'
            tm = s['telemetry']
            assert tm['source'] == 'c_tcp' and tm['port'] == server.port
            assert all(tm['packets'][n] == 1 for n in tc.KIND_NAMES.values())
            # 압축 JPEG은 D 경로 그대로 화면 영상이 된다
            assert node.camera_jpeg('r1') == jpg
            # 비상 정지: D가 직접 낸다 (C 텔레메트리와 무관)
            assert node.set_estop(True, 'tester')['on'] is True
            node.set_estop(False, 'tester')

            # 연결이 끊겨도 직접 구독으로 우회하지 않는다
            server.drop_client()
            assert wait_until(lambda: not node.state()['telemetry']['connected']
                              or node.state()['telemetry']['connects'] >= 2)
            assert server.wait_clients(2)
            assert wait_until(lambda: node.state()['telemetry']['connects'] == 2)
            assert {s.topic_name for s in node.subscriptions} == topics
        finally:
            node.close(2.0)
        assert not node.telemetry.alive()
        assert not port_open(http_port)
        node.close()   # 두 번 불러도 된다


@pytest.mark.parametrize('params, text', [
    ({'camera_transport': 'raw'}, 'camera_transport'),
    ({'mission_link': 'mock'}, 'mission_link'),
    ({'robots': '[r1,r2]', 'robot_names': '[R1,R2]', 'robot_prefixes': "['','/r2']"}, '로봇'),
    ({'robot_prefixes': "['/r1']"}, '로봇'),
])
def test_node_rejects_unsupported_config(server, params, text):
    with ros(**params) as http_port:
        with pytest.raises(ValueError, match=text):
            tc.TelemetryConsoleNode(port=server.port)
        # 웹 서버와 텔레메트리 연결을 띄우기 전에 거부한다
        assert not port_open(http_port)
        time.sleep(0.2)
        assert server.clients == []


# ---- CCTV만 D 직접 구독 (D-C3 #7) ----

ROBOT_INPUTS = {'/perception/observations', '/camera/image_raw', '/camera/image_raw/compressed',
                '/odom', '/robot/status', '/safety/stop_reason'}


@pytest.mark.parametrize('transport, topic', [
    ('raw', '/cctv/image_raw'), ('compressed', '/cctv/image_raw/compressed')])
def test_configured_cctv_is_the_only_direct_input(server, transport, topic):
    with ros(cctv_topic=topic, cctv_transport=transport):
        node = tc.TelemetryConsoleNode(port=server.port)
        sender = rclpy.create_node('fake_cctv')
        try:
            topics = {s.topic_name for s in node.subscriptions}
            assert topic in topics and not topics & ROBOT_INPUTS
            assert set(node._tm_handlers) == set(tc.KIND_TYPES)     # 5개는 그대로 텔레메트리
            assert node.state()['telemetry']['cctv_direct'] == topic
            if transport == 'raw':
                msg = Image(height=2, width=2, encoding='rgb8', step=6, data=bytes(12))
            else:
                msg = CompressedImage(format='jpeg', data=jpeg_bytes())
            pub = sender.create_publisher(type(msg), topic, 1)

            def received():
                pub.publish(msg)
                rclpy.spin_once(node, timeout_sec=0.05)
                return node.state()['shared']['cctv']['status'] == 'ok'
            assert wait_until(received)
            assert node.cctv_jpeg()
            # CCTV로 들어온 영상은 로봇 카메라 입력이 되지 않는다
            s = node.state()
            assert s['robots']['r1']['inputs']['camera']['status'] == 'never'
            assert s['telemetry']['packets']['camera'] == 0
            # D의 QoS 재구독 경로도 같은 토픽으로만 다시 붙는다
            node.cctv_fallback = True
            node._cctv_fallback_tick()
            assert {x.topic_name for x in node.subscriptions} == topics
        finally:
            sender.destroy_node()
            node.close(2.0)


def test_cctv_is_off_by_default(server):
    with ros():
        node = tc.TelemetryConsoleNode(port=server.port)
        try:
            assert node.state()['telemetry']['cctv_direct'] == ''
            assert not any('cctv' in s.topic_name for s in node.subscriptions)
        finally:
            node.close(2.0)


@pytest.mark.parametrize('topic', [
    '/camera/image_raw', 'camera/image_raw', '/camera/image_raw/compressed', '/cctv', '/cctvx/a',
    '/r1/cctv/image_raw', '/perception/observations', '/cctv/bad name'])
def test_cctv_setting_cannot_open_other_topics(server, topic):
    with ros(cctv_topic=f"'{topic}'") as http_port:
        with pytest.raises(ValueError, match='cctv_topic'):
            tc.TelemetryConsoleNode(port=server.port)
        assert not port_open(http_port)
        assert server.clients == []


def test_cctv_remapped_to_the_robot_camera_is_rejected(server):
    args, _ = ros_args(cctv_topic='/cctv/image_raw')
    rclpy.init(args=args + ['-r', '/cctv/image_raw:=/camera/image_raw'])
    try:
        with pytest.raises(ValueError, match='cctv_topic'):
            tc.TelemetryConsoleNode(port=server.port)
    finally:
        rclpy.try_shutdown()


def test_cctv_setting_does_not_open_other_guarded_subscriptions(server):
    with ros(cctv_topic='/cctv/image_raw'):
        node = tc.TelemetryConsoleNode(port=server.port)
        try:
            for kind, topic, cb in (
                    (Image, '/cctv/other', node.on_cctv_image),
                    (Image, '/camera/image_raw', node.on_cctv_image),
                    (Image, '/cctv/image_raw', lambda m: None),
                    (CompressedImage, '/cctv/image_raw', node.on_cctv_compressed),
                    (Odometry, '/cctv/image_raw', node.on_cctv_image)):
                with pytest.raises(ValueError, match='직접 구독'):
                    node.create_subscription(kind, topic, cb, 1)
        finally:
            node.close(2.0)


def test_main_rejects_bad_port_env(monkeypatch):
    monkeypatch.setenv('C_TELEMETRY_PORT', 'abc')
    args, _ = ros_args()
    assert tc.main(args) == 2
    assert not rclpy.ok()


# ---- D #137(1980b2e) 로봇별 비상 정지와의 호환 ----
# 어댑터는 r1 하나·접두어 없음만 받는다. 그래서 D의 「전체」와 「r1」은 같은 /safety/estop 하나로 나가고,
# 다른 대상은 D가 거부한다. 로봇별 정지가 뜻을 갖는 2대 구성은 D가 직접 구독하는 경로(맨 아래)에만 있다.

ESTOP, NO_STOP = 2, 0       # A safety_monitor의 REASON_ESTOP, REASON_NONE
ESTOP_TOPICS = {'bare': '/safety/estop', 'r1': '/r1/safety/estop', 'r2': '/r2/safety/estop'}
TWO_ROBOTS = {'robots': '[r1,r2]', 'robot_names': '[R1,R2]', 'robot_prefixes': '[/r1,/r2]'}
NOTHING = {'bare': [], 'r1': [], 'r2': []}


class FakeA:
    """
    A safety_monitor 자리 (로봇·모터 없음): 비상 정지 토픽 셋을 듣고 받은 값을 적는다.

    robots를 주면 그 로봇의 /{로봇}/safety/stop_reason을 A처럼 20 Hz로 낸다. 마지막으로 받은 값이
    True면 비상 정지(2), 아니면 0.
    """

    def __init__(self, robots=()):
        self.node = rclpy.create_node('fake_a')
        self.got = {key: [] for key in ESTOP_TOPICS}
        self.on = {rid: False for rid in robots}
        for key, topic in ESTOP_TOPICS.items():
            self.node.create_subscription(Bool, topic, lambda m, key=key: self._heard(key, m), 10)
        self.reasons = {rid: self.node.create_publisher(UInt8, f'/{rid}/safety/stop_reason', 10)
                        for rid in robots}
        if robots:
            self.node.create_timer(0.05, self._tick)

    def _heard(self, key, msg):
        self.got[key].append(msg.data)
        if key in self.on:
            self.on[key] = msg.data

    def _tick(self):
        for rid, pub in self.reasons.items():
            pub.publish(UInt8(data=ESTOP if self.on[rid] else NO_STOP))

    def clear(self):
        for values in self.got.values():
            values.clear()


@contextmanager
def spinning(*nodes):
    """노드를 뒤 스레드에서 돌린다 (D의 1 s 반복 타이머와 가짜 A 수신)."""
    ex = SingleThreadedExecutor()
    for n in nodes:
        ex.add_node(n)
    stop = threading.Event()

    def run():
        while not stop.is_set():
            ex.spin_once(timeout_sec=0.02)
    thread = threading.Thread(target=run, daemon=True)
    thread.start()
    try:
        yield
    finally:
        stop.set()
        thread.join(2.0)
        for n in nodes:
            ex.remove_node(n)
        ex.shutdown()


def matched(node):
    """D의 비상 정지 발행자마다 가짜 A가 붙었는지 (붙기 전에 낸 값은 사라진다)."""
    return all(p.get_subscription_count() == 1 for p in node.estop_pubs.values())


def post_estop(port, **body):
    """D 웹 API POST /api/estop. (상태 코드, 응답 JSON)."""
    conn = HTTPConnection('127.0.0.1', port, timeout=3)
    try:
        conn.request('POST', '/api/estop', json.dumps(body).encode(),
                     {'Content-Type': 'application/json'})
        resp = conn.getresponse()
        return resp.status, json.loads(resp.read() or b'{}')
    finally:
        conn.close()


def estop_topics(node):
    return sorted(p.topic_name for p in node.publishers if p.msg_type is Bool)


def test_estop_all_and_r1_are_the_same_single_topic(server):
    with ros() as http_port:
        node = tc.TelemetryConsoleNode(port=server.port)
        a = FakeA()
        try:
            assert list(node.estop_pubs) == ['r1'] and estop_topics(node) == ['/safety/estop']
            with spinning(node, a.node):
                assert wait_until(lambda: matched(node))
                time.sleep(0.3)
                assert a.got == NOTHING        # 시작 때는 아무것도 내지 않는다
                # #137 전의 호출 모양(대상 없음) = 전체
                r = node.set_estop(True, 'tester')
                assert (r['on'], r['robot'], r['robots']) == (True, None, ['r1'])
                assert wait_until(lambda: a.got['bare'] == [True])
                assert wait_until(lambda: a.got['bare'] == [True, True], 3.0)   # 1 s마다 반복
                # 'r1'만 해제 = 같은 토픽에 False 한 번, 반복이 멈춘다
                status, body = post_estop(http_port, on=False, robot='r1', operator='tester')
                assert status == 200 and (body['robot'], body['robots']) == ('r1', ['r1'])
                assert wait_until(lambda: a.got['bare'][-1] is False)
                time.sleep(1.2)
                assert a.got['bare'][-1] is False and a.got['bare'].count(False) == 1
                # 'r1'만 켬 → 전체 해제 (웹 API, robot 없음과 null 모두 전체)
                a.clear()
                assert post_estop(http_port, on=True, robot='r1')[1]['robots'] == ['r1']
                assert wait_until(lambda: a.got['bare'] == [True])
                status, body = post_estop(http_port, on=False, robot=None)
                assert status == 200 and (body['robot'], body['robots']) == (None, ['r1'])
                assert wait_until(lambda: a.got['bare'] == [True, False])
                assert a.got['r1'] == [] and a.got['r2'] == []     # 접두어 붙은 토픽에는 내지 않는다
        finally:
            a.node.destroy_node()
            node.close(2.0)


def test_estop_for_any_other_target_is_refused_and_sends_nothing(server):
    with ros() as http_port:
        node = tc.TelemetryConsoleNode(port=server.port)
        a = FakeA()
        try:
            with spinning(node, a.node):
                assert wait_until(lambda: matched(node))
                for robot in ('r2', 'R1', '', 'all', 1, ['r1'], True):
                    for on in (True, False):
                        with pytest.raises(ValueError):
                            node.set_estop(on, 'tester', robot=robot)
                        status, body = post_estop(http_port, on=on, robot=robot)
                        assert status == 400, (robot, body)
                time.sleep(0.3)
                assert a.got == NOTHING
                e = node.state()['estop']
                assert (e['sending'], e['log'], e['last_on'], e['last_off']) == (
                    False, [], None, None)
                # 거부한 뒤에도 정상 요청은 그대로 나간다
                assert post_estop(http_port, on=False)[0] == 200
                assert wait_until(lambda: a.got == {'bare': [False], 'r1': [], 'r2': []})
        finally:
            a.node.destroy_node()
            node.close(2.0)


def test_estop_confirmation_comes_from_c_telemetry(server):
    """A 확인은 C 텔레메트리로 온 정지 사유(종류 5)로 판정하고, 로봇별 값에는 r1만 있다."""
    with ros():
        node = tc.TelemetryConsoleNode(port=server.port)
        try:
            assert server.wait_clients(1)
            assert wait_until(lambda: node.state()['telemetry']['connected'])

            def estop_after(code):
                server.send(wire.KIND_STOP_REASON, UInt8(data=code))

                def seen():
                    s = node.state()
                    inp = s['robots']['r1']['inputs']['stop_reason']
                    return inp['status'] == 'ok' and inp['value']['code'] == code and s['estop']
                e = wait_until(seen)
                assert e, node.state()
                assert e['robots'] == ['r1'] and list(e['per_robot']) == ['r1']
                assert e['confirmation'] == e['per_robot']['r1']['confirmation']
                return e
            e = estop_after(NO_STOP)
            assert (e['confirmation'], e['sending'], e['sending_robots']) == ('none', False, [])
            assert estop_after(ESTOP)['confirmation'] == 'other'    # D가 켠 것이 아닌데 A가 비상 정지
            node.set_estop(True, 'tester', robot='r1')
            e = estop_after(ESTOP)
            assert (e['confirmation'], e['sending'], e['sending_robots']) == (
                'confirmed', True, ['r1'])
            assert (e['log'][0]['robot'], e['log'][0]['robots']) == ('r1', ['r1'])
            node.set_estop(False, 'tester')
            e = estop_after(NO_STOP)
            assert (e['confirmation'], e['sending'], e['sending_robots']) == ('none', False, [])
            assert (e['log'][0]['robot'], e['log'][0]['robots']) == (None, ['r1'])
        finally:
            node.close(2.0)


@pytest.mark.parametrize('params', [
    TWO_ROBOTS,                                                         # D의 2대 구성
    {'robots': '[r2]', 'robot_names': '[R2]'},                          # 한 대지만 r1이 아님
    {'robots': '[r2]', 'robot_names': '[R2]', 'robot_prefixes': '[/r2]'},
    {'robots': 'r1'},                                                   # 목록이 아님 (D가 거부)
])
def test_any_other_robot_setup_never_reaches_an_estop_topic(server, params):
    with ros(**params) as http_port:
        a = FakeA()
        try:
            with pytest.raises(ValueError):
                tc.TelemetryConsoleNode(port=server.port)
            assert not port_open(http_port)          # 웹(= /api/estop)이 뜨지 않았다
            with spinning(a.node):
                time.sleep(0.2)
            assert a.got == NOTHING
            assert [a.node.count_publishers(t) for t in ESTOP_TOPICS.values()] == [0, 0, 0]
            assert server.clients == []
        finally:
            a.node.destroy_node()


# ---- D가 A를 직접 구독하는 경로 (C 어댑터 없이, 로봇 2대) ----
# C 어댑터가 거부하는 2대 구성은 D ConsoleNode 단독(input_link=ros)으로만 돈다. 그 경로의 로봇별 정지가
# 그 로봇의 {접두어}/safety/estop에만, 전체는 모든 로봇에 나가는지 가짜 A로 본다 (C는 이 경로에 없다).

@contextmanager
def two_robot_console():
    """D ConsoleNode(로봇 2대, 직접 구독, 임무 연결 mock)와 가짜 A. (node, a, http_port)를 준다."""
    args, http_port = ros_args(mission_link='mock', **TWO_ROBOTS)
    rclpy.init(args=args)
    node = a = None
    try:
        node = d_node.ConsoleNode()
        a = FakeA(robots=('r1', 'r2'))
        with spinning(node, a.node):
            assert wait_until(lambda: matched(node))
            yield node, a, http_port
    finally:
        if a is not None:
            a.node.destroy_node()
        if node is not None:
            node.link.close(2.0)
            node.server.shutdown()
            node.server.server_close()
            node.destroy_node()
        rclpy.try_shutdown()


def test_d_direct_two_robots_stop_and_release_one_or_all():
    with two_robot_console() as (node, a, port):
        assert estop_topics(node) == ['/r1/safety/estop', '/r2/safety/estop']

        def confirmed():
            return {rid: v['confirmation']
                    for rid, v in node.state()['estop']['per_robot'].items()}

        def stop_reasons():
            return {rid: (r['inputs']['stop_reason']['value'] or {}).get('code')
                    for rid, r in node.state()['robots'].items()}
        assert wait_until(lambda: stop_reasons() == {'r1': NO_STOP, 'r2': NO_STOP})
        assert a.got == NOTHING and confirmed() == {'r1': 'none', 'r2': 'none'}

        # r2만 정지: r2 토픽에만 True(1 s 반복 포함), r1은 그대로 달린다
        status, body = post_estop(port, on=True, robot='r2', operator='tester')
        assert status == 200 and (body['robot'], body['robots']) == ('r2', ['r2'])
        assert wait_until(lambda: confirmed() == {'r1': 'none', 'r2': 'confirmed'})
        assert wait_until(lambda: a.got['r2'] == [True, True], 3.0)
        assert a.got['r1'] == [] and a.got['bare'] == []
        assert stop_reasons() == {'r1': NO_STOP, 'r2': ESTOP}
        e = node.state()['estop']
        assert (e['sending_robots'], e['confirmation']) == (['r2'], 'confirmed')

        # r2만 해제: r2에 False 한 번. r1에는 여전히 아무것도 없다
        assert post_estop(port, on=False, robot='r2')[1]['robots'] == ['r2']
        assert wait_until(lambda: stop_reasons() == {'r1': NO_STOP, 'r2': NO_STOP})
        assert a.got == {'bare': [], 'r1': [], 'r2': [True, True, False]}
        assert confirmed() == {'r1': 'none', 'r2': 'none'}

        # 전체 정지: 두 로봇 모두 True, 모두 반복
        a.clear()
        assert post_estop(port, on=True)[1]['robots'] == ['r1', 'r2']
        assert wait_until(lambda: confirmed() == {'r1': 'confirmed', 'r2': 'confirmed'})
        assert wait_until(lambda: a.got['r1'][:2] == [True, True]
                          and a.got['r2'][:2] == [True, True], 3.0)
        assert node.state()['estop']['sending_robots'] == ['r1', 'r2']

        # 전체 정지 중 r2만 해제: r1은 계속 정지하고 반복한다. r2는 반복이 멈춘다
        assert post_estop(port, on=False, robot='r2')[0] == 200
        assert wait_until(lambda: stop_reasons() == {'r1': ESTOP, 'r2': NO_STOP})
        assert confirmed() == {'r1': 'confirmed', 'r2': 'none'}
        sent = len(a.got['r1'])
        assert wait_until(lambda: len(a.got['r1']) >= sent + 2, 3.0)     # r1 반복 두 번이 지나도록
        assert False not in a.got['r1']
        assert a.got['r2'][-1] is False and a.got['r2'].count(False) == 1

        # 전체 해제: 모든 로봇에 False 한 번씩 (이미 꺼진 r2에도), 반복이 멈춘다
        a.clear()
        assert post_estop(port, on=False)[1]['robots'] == ['r1', 'r2']
        assert wait_until(lambda: stop_reasons() == {'r1': NO_STOP, 'r2': NO_STOP})
        time.sleep(1.2)
        assert [a.got[k][-1:] for k in ('r1', 'r2')] == [[False], [False]]
        assert [a.got[k].count(False) for k in ('r1', 'r2')] == [1, 1]
        assert confirmed() == {'r1': 'none', 'r2': 'none'}

        # 모르는 로봇: 400, 어느 토픽에도 내지 않는다
        before = {k: list(v) for k, v in a.got.items()}
        assert post_estop(port, on=True, robot='r3')[0] == 400
        time.sleep(0.3)
        assert a.got == before and a.got['bare'] == []
