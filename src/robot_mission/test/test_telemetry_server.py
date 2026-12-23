"""C telemetry_wire·telemetry_server 단위 시험 (ROS 노드 spin 없음, 그리기 없음, 가짜 JPEG 인코더)."""
import contextlib
import socket
import struct
import threading
import time
from types import SimpleNamespace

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


# ---- frame worker (그리기 없음, 15 fps 격자) ----

class FakeEncoder:
    def __init__(self, delay=0.0):
        self.delay = delay
        self.calls = []
        self.thread_ids = set()

    def encode(self, image_msg):
        self.thread_ids.add(threading.get_ident())
        self.calls.append(image_msg)
        time.sleep(self.delay)
        if image_msg == 'boom':
            raise RuntimeError('bad image')
        return b'\xff\xd8' + str(image_msg).encode()


class Img:
    """header만 있는 가짜 영상."""

    def __init__(self, sec, nsec=0, frame='cam'):
        self.header = SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nsec), frame_id=frame)

    def __repr__(self):
        return f'Img({self.header.stamp.sec}.{self.header.stamp.nanosec})'


def test_pacer_grid_no_drift_and_no_burst():
    p = ts.Pacer(15)
    period = 1 / 15
    assert p.wait_time(0.0) == 0.0
    p.mark(0.0)
    # 보낸 시각이 늦어도(인코딩 10 ms) 예정은 격자를 따른다: 누적 지연 없음
    t = 0.0
    for k in range(1, 151):
        t = k * period + 0.010
        assert p.wait_time(t) == 0.0
        p.mark(t)
    assert abs(p.next_due - 151 * period) < 1e-9 and p.resyncs == 0
    # 한 주기 넘게 늦으면 몰아 보내지 않고 지금부터 다시
    late = p.next_due + 0.5
    p.mark(late)
    assert p.resyncs == 1 and abs(p.wait_time(late) - period) < 1e-9
    with pytest.raises(ValueError):
        ts.Pacer(0)


def _simulate(arrivals, rate=15.0, encode=0.0):
    """FrameWorker와 같은 규칙을 가상 시계로: 보낸 (시각, 도착 번호) 목록."""
    p = ts.Pacer(rate)
    sent, pending, t, i = [], None, 0.0, 0
    events = sorted(arrivals)
    while i < len(events) or pending is not None:
        if pending is None:
            t = max(t, events[i])
            pending = i
            i += 1
            continue
        due = t + p.wait_time(t)
        while i < len(events) and events[i] <= due:   # 기다리는 동안 온 것이 이김
            pending = i
            i += 1
        t = due
        p.mark(t)
        sent.append((t, pending))
        pending = None
        t += encode
    return sent


@pytest.mark.parametrize('jitter', [0.0, 0.010, 0.025])
def test_jittered_15hz_input_is_not_halved(jitter):
    import random
    rng = random.Random(7)
    period = 1 / 15
    arrivals = [k * period + rng.uniform(-jitter, jitter) for k in range(300)]
    sent = _simulate(arrivals, encode=0.008)
    assert len(sent) >= 297                       # 거의 모두 (절반 아님)
    assert len({n for _, n in sent}) == len(sent)  # 같은 영상 두 번 없음
    _assert_cap([t for t, _ in sent])


def _assert_cap(times, rate=15, slack=1):
    """어느 1초 창에도 rate+slack장 이하 (격자 기준 한도. 늦게 보낸 다음 장의 간격은 짧을 수 있음)."""
    j = 0
    for i, t in enumerate(times):
        while times[j] <= t - 1.0:
            j += 1
        assert i - j + 1 <= rate + slack, (t, i - j + 1)


def test_fast_input_capped_at_15fps_without_drift():
    arrivals = [k / 60 for k in range(600)]       # 60 Hz 10초
    sent = _simulate(arrivals, encode=0.012)
    assert 148 <= len(sent) <= 151
    assert sent[-1][1] >= 595                     # 최신 영상을 보냄


def test_frame_worker_latest_only_dedup_and_thread():
    enc = FakeEncoder(delay=0.15)
    out = []
    w = ts.FrameWorker(enc, lambda img, jpeg: out.append((img, jpeg)), rate_hz=15)
    try:
        a = Img(1)
        w.submit(a)
        assert _wait(lambda: enc.calls == [a])
        w.submit(Img(1))                          # 같은 stamp·frame_id: 버림
        for k in range(2, 6):                     # 압축하는 동안 온 것은 마지막만
            w.submit(Img(k))
        assert _wait(lambda: len(out) == 2)
        time.sleep(0.3)
        assert [o[0].header.stamp.sec for o in out] == [1, 5]
        assert out[1][1] == b'\xff\xd8Img(5.0)'
        assert w.duplicates == 1 and w.skipped == 3 and w.encoded == 2
        assert len(enc.thread_ids) == 1 and threading.get_ident() not in enc.thread_ids
        w.submit(Img(5))                          # 이미 보낸 영상: 다시 안 보냄
        time.sleep(0.2)
        assert len(out) == 2 and w.duplicates == 2
    finally:
        w.close()


def test_frame_worker_zero_stamp_not_deduped_and_survives_failure():
    out = []
    w = ts.FrameWorker(FakeEncoder(), lambda *a: out.append(a), rate_hz=50)
    try:
        w.submit('boom')
        assert _wait(lambda: w.failed == 1)
        w.submit(Img(0))
        assert _wait(lambda: len(out) == 1)
        w.submit(Img(0))                          # stamp 0은 같은 영상으로 보지 않음
        assert _wait(lambda: len(out) == 2)
    finally:
        w.close()


def test_frame_worker_real_time_jittered_15hz():
    import random
    rng = random.Random(3)
    out = []
    w = ts.FrameWorker(FakeEncoder(delay=0.005), lambda *a: out.append(time.monotonic()),
                       rate_hz=15)
    try:
        t0 = time.monotonic()
        for k in range(45):                       # 3초, ±15 ms 흔들림
            target = t0 + k / 15 + rng.uniform(-0.015, 0.015)
            time.sleep(max(0.0, target - time.monotonic()))
            w.submit(Img(k + 1))
        assert _wait(lambda: len(out) >= 43, timeout=2.0), len(out)
        _assert_cap(out)
        assert 13.0 <= w.fps() <= 15.5
    finally:
        w.close()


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
        node = ts.make_node(hub, FakeEncoderImage())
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
        from project_robot_interfaces.msg import TargetObservationArray
        from rclpy.serialization import serialize_message
        arr = TargetObservationArray()
        arr.header.frame_id = 'raspbot_cam_0'
        subs['/perception/observations'].callback(arr)
        assert hub.items[-1] == (2, serialize_message(arr))   # B 관측 원문 그대로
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


class FakeEncoderImage:
    def encode(self, image_msg):
        return b'\xff\xd8x'


def test_server_has_no_overlay_dependency():
    import inspect
    src = inspect.getsource(ts)
    assert 'telemetry_overlay' not in src and 'Overlay' not in src
    assert 'from robot_mission.telemetry_image import JpegEncoder' in src
    assert 'JpegEncoder(jpeg_quality=JPEG_QUALITY)' in src and ts.JPEG_QUALITY == 80
    assert ts.TARGET_FPS == 15.0


# ---- camera_transport=compressed (실물 Pi 용. C 임의, 다른 파트 미합의) ----
# 아래 JPEG 는 시작·끝 표시만 맞춘 시험용 바이트다. 실제 카메라 영상이 아니다.

JPEG_A = b'\xff\xd8\xff\xe0frame-a\xff\xd9'
JPEG_B = b'\xff\xd8\xff\xe0frame-b\xff\xd9'
ROS_JPEG_FORMAT = 'rgb8; jpeg compressed bgr8'     # image_transport 가 붙이는 꼴


@pytest.mark.parametrize('fmt,data,ok', [
    ('jpeg', JPEG_A, True), (ROS_JPEG_FORMAT, JPEG_A, True), ('JPEG', JPEG_A, True),
    ('jpeg', JPEG_A + b'\x00\x00', True),                 # 뒤에 붙은 0 채움
    ('jpeg', b'', False), ('jpeg', b'\xff\xd8', False), ('jpeg', JPEG_A[:-2], False),
    ('jpeg', b'\x89PNG' + JPEG_A[4:], False), ('jpeg', b'not a jpeg', False),
    ('png', JPEG_A, False), ('', JPEG_A, False), ('16UC1; compressedDepth png', JPEG_A, False),
])
def test_jpeg_problem(fmt, data, ok):
    assert (ts.jpeg_problem(SimpleNamespace(format=fmt, data=data)) is None) is ok


class RecordingHub:
    port = 0
    too_large = 0

    def __init__(self):
        self.items = []
        self.published = {k: 0 for k in wire.KINDS}

    def publish(self, kind, payload):
        self.items.append((kind, payload))
        return True

    def client_count(self):
        return 0

    def images(self):
        from rclpy.serialization import deserialize_message
        from sensor_msgs.msg import CompressedImage
        return [deserialize_message(p, CompressedImage)
                for k, p in self.items if k == wire.KIND_IMAGE]


@contextlib.contextmanager
def _ros_node(transport=None, encoder=None):
    import rclpy
    rclpy.init(args=None if transport is None else
               ['--ros-args', '-p', f'camera_transport:={transport}'])
    hub, node = RecordingHub(), None
    try:
        node = ts.make_node(hub, encoder)
        yield hub, node
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


def _frame(sec, data, fmt='jpeg'):
    from sensor_msgs.msg import CompressedImage
    msg = CompressedImage()
    msg.header.frame_id = 'camera_optical_frame'
    msg.header.stamp.sec = sec
    msg.format = fmt
    msg.data = data
    return msg


def _no_encoder():
    raise AssertionError('compressed 모드는 JPEG 인코더(cv2·numpy)를 만들지 않아야 한다')


def test_compressed_mode_passes_jpeg_through_and_recovers(monkeypatch):
    from rclpy.qos import HistoryPolicy, ReliabilityPolicy
    monkeypatch.setattr(ts, 'default_encoder', _no_encoder)
    with _ros_node('compressed') as (hub, node):
        subs = {s.topic_name: s for s in node.subscriptions}
        # 압축 토픽만 구독한다 (비압축 /camera/image_raw 는 없다)
        assert set(subs) == {'/perception/observations', '/camera/image_raw/compressed',
                             '/odom', '/robot/status', '/safety/stop_reason'}
        cam = subs['/camera/image_raw/compressed'].qos_profile
        assert (cam.reliability, cam.history, cam.depth) == (
            ReliabilityPolicy.BEST_EFFORT, HistoryPolicy.KEEP_LAST, 1)
        receive = subs['/camera/image_raw/compressed'].callback

        first = _frame(7, JPEG_A, ROS_JPEG_FORMAT)
        receive(first)
        assert _wait(lambda: len(hub.images()) == 1)
        out = hub.images()[0]
        assert bytes(out.data) == JPEG_A            # 다시 압축하지 않은 같은 바이트
        assert out.header == first.header and out.format == 'jpeg'

        receive(_frame(7, JPEG_A, ROS_JPEG_FORMAT))  # 같은 영상은 다시 보내지 않는다
        assert node.worker.duplicates == 1

        for broken in (_frame(8, b''), _frame(9, JPEG_B, 'png'), _frame(10, JPEG_B[:-2]),
                       _frame(11, b'not a jpeg')):
            receive(broken)
        assert node.rejected == 4 and node.worker.received == 2 and node.worker.failed == 0

        receive(_frame(12, JPEG_B))                  # 깨진 영상 뒤의 다음 영상은 나간다
        assert _wait(lambda: len(hub.images()) == 2)
        assert bytes(hub.images()[1].data) == JPEG_B
        assert len(hub.images()) == 2 and node.worker.encoded == 2


def test_compressed_mode_receives_from_best_effort_publisher(monkeypatch):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CompressedImage
    monkeypatch.setattr(ts, 'default_encoder', _no_encoder)
    with _ros_node('compressed') as (hub, node):
        camera = rclpy.create_node('test_pi_camera')
        executor = SingleThreadedExecutor()
        try:
            publisher = camera.create_publisher(
                CompressedImage, '/camera/image_raw/compressed',
                QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                           history=HistoryPolicy.KEEP_LAST, depth=1))
            executor.add_node(node)
            executor.add_node(camera)

            def publish_until(msg, done, timeout=10.0):
                end = time.monotonic() + timeout
                while not done() and time.monotonic() < end:
                    publisher.publish(msg)
                    executor.spin_once(timeout_sec=0.05)
                return done()

            assert publish_until(_frame(1, JPEG_A), lambda: len(hub.images()) == 1)
            # 같은 영상을 더 받아도 한 번만 나간다
            assert publish_until(_frame(1, JPEG_A), lambda: node.worker.duplicates >= 3)
            assert publish_until(_frame(2, JPEG_B[:-2]), lambda: node.rejected >= 1)
            assert publish_until(_frame(3, JPEG_B), lambda: len(hub.images()) == 2)
            assert [bytes(m.data) for m in hub.images()] == [JPEG_A, JPEG_B]
            assert [m.header.stamp.sec for m in hub.images()] == [1, 3]
        finally:
            executor.shutdown()
            camera.destroy_node()


def test_raw_default_builds_the_encoder_once(monkeypatch):
    built = []
    monkeypatch.setattr(ts, 'default_encoder',
                        lambda: built.append(1) or FakeEncoderImage())
    with _ros_node() as (hub, node):
        assert node.camera_transport == 'raw' and built == [1]
        assert '/camera/image_raw' in {s.topic_name for s in node.subscriptions}
    with _ros_node('raw', FakeEncoderImage()) as (hub, node):
        assert node.camera_transport == 'raw' and built == [1]   # 넘겨준 인코더를 쓴다


@pytest.mark.parametrize('value', ['h264', 'RAW', 'Compressed', "''"])
def test_unknown_camera_transport_is_refused(value):
    with pytest.raises(ValueError, match='camera_transport'):
        with _ros_node(value, FakeEncoderImage()):
            pass


def test_non_text_camera_transport_is_refused():
    with pytest.raises(Exception) as caught:
        with _ros_node('1', FakeEncoderImage()):
            pass
    assert 'camera_transport' in str(caught.value)


def _free_port():
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


@pytest.mark.parametrize('transport,ready', [('compressed', True), ('raw', False),
                                             ('h264', False)])
def test_main_prints_ready_line_only_for_a_compressed_node(monkeypatch, capsys, transport, ready):
    """pi_monitor.launch.py 가 기다리는 'PI_TELEMETRY_READY <port>' 줄. raw 에서는 내지 않는다."""
    import rclpy
    port = _free_port()
    monkeypatch.setenv('C_TELEMETRY_PORT', str(port))

    def stop(node):
        raise KeyboardInterrupt

    monkeypatch.setattr(rclpy, 'spin', stop)
    monkeypatch.setattr(ts, 'default_encoder', FakeEncoderImage)
    args = ['--ros-args', '-p', f'camera_transport:={transport}']
    if transport in ts.CAMERA_TRANSPORTS:
        ts.main(args)
    else:
        with pytest.raises(ValueError, match='camera_transport'):
            ts.main(args)
    lines = capsys.readouterr().out.splitlines()
    assert (f'PI_TELEMETRY_READY {port}' in lines) is ready
    with socket.socket() as s:          # 끝난 뒤에는 포트를 놓는다
        s.bind(('127.0.0.1', port))
