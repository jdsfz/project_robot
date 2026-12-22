"""
C 텔레메트리 D 어댑터(telemetry_console) 시험. C 임의, 다른 파트 미합의.

ROS Jazzy와 robot_console(D)이 설치된 환경에서 돈다. 실제 로봇·Gazebo 없이, 가짜 C 텔레메트리
서버(127.0.0.1 임의 포트)로 패킷을 보낸다.
"""

from contextlib import contextmanager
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
from rclpy.serialization import serialize_message
from robot_mission import telemetry_console as tc
from robot_mission import telemetry_wire as wire
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import UInt8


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
