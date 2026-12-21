"""C telemetry_wire·telemetry_server 단위 시험 (ROS 노드 spin·실제 그리기 없음, 가짜 Overlay)."""
import socket
import struct
import threading
import time

import pytest

from robot_mission import telemetry_server as ts
from robot_mission import telemetry_wire as wire


def _pair():
    a, b = socket.socketpair()
    a.settimeout(2.0)
    b.settimeout(2.0)
    return a, b


def _wait(pred, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return True
        time.sleep(0.01)
    return pred()


# ---- wire ----

def test_header_contract():
    assert wire.HEADER.format == '!4sBI'
    assert wire.HEADER.size == 9
    assert wire.MAGIC == b'CTM1'
    assert wire.MAX_PAYLOAD == 4194304
    assert wire.KINDS == (1, 2, 3, 4, 5)


def test_roundtrip_each_kind():
    a, b = _pair()
    for kind in wire.KINDS:
        a.sendall(wire.encode_packet(kind, bytes([kind]) * 3))
    for kind in wire.KINDS:
        assert wire.recv_packet(b) == (kind, bytes([kind]) * 3)
    a.close()
    with pytest.raises(EOFError):
        wire.recv_packet(b)
    b.close()


def test_recv_handles_split_writes():
    a, b = _pair()
    pkt = wire.encode_packet(2, b'x' * 70000)
    t = threading.Thread(target=lambda: [a.sendall(pkt[i:i + 7]) for i in range(0, len(pkt), 7)])
    t.start()
    assert wire.recv_packet(b) == (2, b'x' * 70000)
    t.join()
    a.close()
    b.close()


@pytest.mark.parametrize('raw', [
    struct.pack('!4sBI', b'XXXX', 1, 1) + b'a',       # 표식
    struct.pack('!4sBI', b'CTM1', 0, 1) + b'a',       # 종류 0
    struct.pack('!4sBI', b'CTM1', 6, 1) + b'a',       # 종류 6
    struct.pack('!4sBI', b'CTM1', 1, 0),              # 길이 0
    struct.pack('!4sBI', b'CTM1', 1, wire.MAX_PAYLOAD + 1),
])
def test_recv_rejects_bad_header(raw):
    a, b = _pair()
    a.sendall(raw)
    with pytest.raises(ValueError):
        wire.recv_packet(b)
    a.close()
    b.close()


def test_recv_eof_mid_packet():
    a, b = _pair()
    a.sendall(wire.encode_packet(3, b'abcdef')[:-2])
    a.close()
    with pytest.raises(EOFError):
        wire.recv_packet(b)
    b.close()


def test_encode_rejects_bad():
    with pytest.raises(ValueError):
        wire.encode_packet(1, b'')
    with pytest.raises(ValueError):
        wire.encode_packet(9, b'a')
    with pytest.raises(ValueError):
        wire.encode_packet(True, b'a')
    with pytest.raises(ValueError):
        wire.encode_packet(1, bytes(wire.MAX_PAYLOAD + 1))
    assert len(wire.encode_packet(1, bytes(wire.MAX_PAYLOAD))) == 9 + wire.MAX_PAYLOAD


def test_port_from_env():
    assert wire.port_from_env({}) == 18766
    assert wire.port_from_env({'C_TELEMETRY_PORT': ' '}) == 18766
    assert wire.port_from_env({'C_TELEMETRY_PORT': '19000'}) == 19000
    for bad in ('0', '65536', 'abc', '-1'):
        with pytest.raises(ValueError):
            wire.port_from_env({'C_TELEMETRY_PORT': bad})


def test_msg_types_serialize_roundtrip():
    from rclpy.serialization import deserialize_message, serialize_message
    for kind in wire.KINDS:
        cls = wire.msg_type(kind)
        assert deserialize_message(serialize_message(cls()), cls) == cls()
    with pytest.raises(ValueError):
        wire.msg_type(0)


# ---- hub ----

@pytest.fixture
def hub():
    logs = []
    h = ts.TelemetryHub(port=0, send_timeout=0.5, log=logs.append)
    h.logs = logs
    yield h
    h.close()


def _connect(h):
    s = socket.create_connection(('127.0.0.1', h.port), timeout=2.0)
    assert _wait(lambda: h.accepted > 0)
    return s


def test_hub_binds_loopback_only(hub):
    assert hub._listener.getsockname()[0] == '127.0.0.1'


def test_hub_no_replay_only_after_connect(hub):
    hub.publish(4, b'status-before')        # 접속 전 값은 다시 보내지 않음
    hub.publish(5, b'\x01')
    s = _connect(hub)
    assert _wait(lambda: hub.client_count() == 1)
    s.settimeout(0.3)
    with pytest.raises(socket.timeout):
        s.recv(1)
    s.settimeout(2.0)
    hub.publish(3, b'odom')
    assert wire.recv_packet(s) == (3, b'odom')
    s.close()


def test_client_latest_wins_per_kind():
    a, b = _pair()
    closed = []
    c = ts._Client(a, 'pair', closed.append, send_timeout=1.0)
    for i in range(5):                      # 송신 스레드 시작 전 같은 종류를 여러 번 넣음
        c.offer(4, wire.encode_packet(4, f'status-{i}'.encode()))
    c.offer(3, wire.encode_packet(3, b'odom'))
    c.thread.start()
    got = [wire.recv_packet(b), wire.recv_packet(b)]
    assert got == [(4, b'status-4'), (3, b'odom')]   # 종류별 마지막 값만, SEND_ORDER 순
    assert c.replaced[4] == 4
    c.close()
    assert closed == [c]
    b.close()


def test_hub_rejects_oversize_without_raising(hub):
    assert hub.publish(1, bytes(wire.MAX_PAYLOAD + 1)) is False
    assert hub.too_large == 1


def test_slow_client_never_blocks_publish(hub):
    s = _connect(hub)          # 읽지 않는 손님
    assert _wait(lambda: hub.client_count() == 1)
    big = bytes(3_000_000)
    t0 = time.monotonic()
    for _ in range(40):
        hub.publish(1, big)
        hub.publish(3, b'o')
    assert time.monotonic() - t0 < 1.0      # 콜백은 소켓을 기다리지 않음
    # 보내기가 send_timeout(0.5 s)을 넘겨 막히면 그 손님만 정리된다
    assert _wait(lambda: hub.client_count() == 0, timeout=5.0)
    assert any('closed' in line for line in hub.logs)
    s.close()


def test_reconnect_cleans_up_and_max_clients():
    h = ts.TelemetryHub(port=0, max_clients=2, send_timeout=0.5)
    try:
        a = socket.create_connection(('127.0.0.1', h.port), timeout=2.0)
        b = socket.create_connection(('127.0.0.1', h.port), timeout=2.0)
        assert _wait(lambda: h.client_count() == 2)
        c = socket.create_connection(('127.0.0.1', h.port), timeout=2.0)
        assert _wait(lambda: h.refused == 1)
        c.settimeout(2.0)
        assert c.recv(1) == b''                 # 넘친 손님은 바로 닫힘
        a.close()                               # 보낼 것이 없어도 끊긴 손님은 정리됨
        assert _wait(lambda: h.client_count() == 1, timeout=3.0)
        d = socket.create_connection(('127.0.0.1', h.port), timeout=2.0)
        assert _wait(lambda: h.client_count() == 2)
        h.publish(5, b'\x02')
        assert wire.recv_packet(d) == (5, b'\x02')
        assert wire.recv_packet(b) == (5, b'\x02')
        for s in (b, c, d):
            s.close()
    finally:
        h.close()
    assert h.client_count() == 0


# ---- render worker ----

class FakeOverlay:
    def __init__(self, delay=0.0):
        self.delay = delay
        self.calls = []
        self.thread_ids = set()

    def observe(self, msg):
        self.thread_ids.add(threading.get_ident())
        self.calls.append(('observe', msg))

    def render(self, image_msg):
        self.thread_ids.add(threading.get_ident())
        self.calls.append(('render', image_msg))
        time.sleep(self.delay)
        if image_msg == 'boom':
            raise RuntimeError('bad image')
        return b'\xff\xd8' + str(image_msg).encode(), 2


def test_render_worker_latest_only_and_order():
    overlay = FakeOverlay(delay=0.2)
    out = []
    w = ts.RenderWorker(overlay, lambda img, jpeg, n: out.append((img, jpeg, n)))
    try:
        w.observe('o1')
        w.submit('i1')
        assert _wait(lambda: overlay.calls and overlay.calls[-1] == ('render', 'i1'))
        for i in range(2, 6):           # 그리는 동안 들어온 영상은 마지막 것만 남음
            w.submit(f'i{i}')
        w.observe('o2')
        assert _wait(lambda: len(out) == 2)
        time.sleep(0.3)
        assert [o[0] for o in out] == ['i1', 'i5']
        assert out[1] == ('i5', b'\xff\xd8i5', 2)
        assert w.skipped == 3 and w.rendered == 2 and w.drawn_total == 4
        names = [c for c in overlay.calls]
        assert names.index(('observe', 'o2')) < names.index(('render', 'i5'))
        assert len(overlay.thread_ids) == 1 and threading.get_ident() not in overlay.thread_ids
    finally:
        w.close()


def test_render_worker_survives_failure_and_bounds_observations():
    overlay = FakeOverlay()
    out = []
    w = ts.RenderWorker(overlay, lambda *a: out.append(a), pending_observations=3)
    try:
        w.submit('boom')
        assert _wait(lambda: w.failed == 1)
        w.submit('ok')
        assert _wait(lambda: len(out) == 1)
    finally:
        w.close()
    w2 = ts.RenderWorker(FakeOverlay(), lambda *a: None, pending_observations=3)
    w2.close()                                   # 작업자 멈춘 뒤 쌓기
    for i in range(10):
        w2.observe(i)
    assert w2.observations_dropped == 7 and w2._observations == [7, 8, 9]


def test_compressed_keeps_original_header():
    from rclpy.serialization import deserialize_message, serialize_message
    from sensor_msgs.msg import CompressedImage, Image
    img = Image()
    img.header.frame_id = 'camera_optical_frame'
    img.header.stamp.sec, img.header.stamp.nanosec = 42, 800000000
    out = ts.compressed_from(img, b'\xff\xd8jpeg')
    back = deserialize_message(serialize_message(out), CompressedImage)
    assert back.header == img.header and back.format == 'jpeg'
    assert bytes(back.data) == b'\xff\xd8jpeg'


# ---- node (spin 없이 콜백 직접 호출) ----

def test_node_subscriptions_and_callbacks():
    import rclpy
    from rclpy.qos import HistoryPolicy, ReliabilityPolicy
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CompressedImage, Image
    from std_msgs.msg import UInt8

    class Hub:
        port = 0
        too_large = 0
        published = {k: 0 for k in wire.KINDS}

        def __init__(self):
            self.items = []

        def publish(self, kind, payload):
            self.items.append((kind, payload))
            return True

        def client_count(self):
            return 0

    rclpy.init()
    hub = Hub()
    node = None
    try:
        node = ts.make_node(hub, FakeOverlayImage())
        subs = {s.topic_name: s for s in node.subscriptions}
        assert set(subs) == {'/perception/observations', '/camera/image_raw', '/odom',
                             '/robot/status', '/safety/stop_reason'}
        cam = subs['/camera/image_raw'].qos_profile
        assert (cam.reliability, cam.history, cam.depth) == (
            ReliabilityPolicy.RELIABLE, HistoryPolicy.KEEP_LAST, 1)
        obs = subs['/perception/observations'].qos_profile
        assert (obs.reliability, obs.depth) == (ReliabilityPolicy.RELIABLE, 10)

        subs['/safety/stop_reason'].callback(UInt8(data=3))
        assert hub.items[-1][0] == 5
        assert deserialize_message(hub.items[-1][1], UInt8).data == 3   # CDR 채움 바이트는 비교 안 함
        img = Image()
        img.header.frame_id = 'cam'
        img.header.stamp.sec = 7
        subs['/camera/image_raw'].callback(img)
        assert _wait(lambda: any(k == 1 for k, _ in hub.items))
        payload = [p for k, p in hub.items if k == 1][0]
        back = deserialize_message(payload, CompressedImage)
        assert back.header == img.header and bytes(back.data) == b'\xff\xd8x'
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


class FakeOverlayImage:
    def observe(self, msg):
        pass

    def render(self, image_msg):
        return b'\xff\xd8x', 0
