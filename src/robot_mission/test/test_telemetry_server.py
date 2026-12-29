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


# ---- CTM2 hub (D-C4·D-C5). 모두 같은 PC 의 loopback·가짜 콜백, ROS 발행 없음 ----

MAP1, MAP2 = b'map-one' * 100, b'map-two' * 100


@pytest.fixture
def hubs():
    """CTM2 hub 를 만드는 함수. h.calls 에 on_estop 호출, h.logs 에 로그가 쌓인다."""
    made = []

    def make(robots=('r1', 'r2'), heartbeat_idle=0.3, callback=True, **kw):
        logs, calls = [], []
        kw.setdefault('send_timeout', 1.0)
        h = ts.TelemetryHub(port=0, log=logs.append, version=2, robots=robots,
                            heartbeat_idle=heartbeat_idle,
                            on_estop=(lambda on, target: calls.append((on, target)))
                            if callback else None, **kw)
        h.logs, h.calls = logs, calls
        made.append(h)
        return h

    yield make
    for h in made:
        h.close()


def _join(h, n=1):
    """손님 하나를 붙이고 hub 가 받아들일 때까지 기다린다."""
    s = socket.create_connection(('127.0.0.1', h.port), timeout=2.0)
    assert _wait(lambda: h.client_count() >= n)
    return s


def _value(s):
    """Heartbeat 를 건너뛴 다음 패킷."""
    while True:
        got = wire.recv_v2(s)
        if got[0] != wire.KIND_HEARTBEAT:
            return got


def _quiet(h, sec=0.4):
    """얼마 동안(sec) on_estop 호출이 더 없었는지."""
    before = list(h.calls)
    time.sleep(sec)
    return h.calls == before


def test_default_hub_is_still_ctm1():
    logs, calls = [], []
    h = ts.TelemetryHub(port=0, send_timeout=0.5, log=logs.append, heartbeat_idle=0.1)
    try:
        assert (h.version, h.robots, h.on_estop) == (1, ('r1',), None)
        h.on_estop = lambda on, target: calls.append((on, target))
        s = _join(h)
        s.sendall(wire.encode_estop(True, ''))      # CTM1 은 손님이 보낸 것을 쓰지 않는다
        s.settimeout(0.5)
        with pytest.raises(socket.timeout):         # heartbeat 도 보내지 않는다
            s.recv(1)
        assert calls == [] and h.client_count() == 1
        s.settimeout(2.0)
        h.publish(4, b'status', robot=1)            # r1 로 적어도 CTM1 패킷 그대로
        assert wire.recv_packet(s) == (4, b'status')
        assert h.publish(4, b'status', robot=2) is False    # CTM1 에는 r2 가 없다
        assert h.publish(wire.KIND_MAP, b'map') is False    # CTM2 종류도 없다
        s.close()
    finally:
        h.close()


@pytest.mark.parametrize('version,robots', [
    (3, ('r1',)), (0, ('r1',)), ('2', ('r1',)), (True, ('r1',)),
    (2, ()), (2, ('r2', 'r2')), (2, ('r3',)), (2, ('r1', '')),
    (1, ('r1', 'r2')), (1, ('r2',)),
])
def test_hub_refuses_a_wrong_version_or_robot_list(version, robots):
    with pytest.raises(ValueError):
        ts.TelemetryHub(port=0, version=version, robots=robots)
    with pytest.raises(ValueError):
        ts.check_setup(version, robots)


def test_setup_accepts_the_agreed_combinations():
    assert ts.check_setup(1, ['r1']) == ('r1',)
    assert ts.check_setup(2, ('r1',)) == ('r1',)
    assert ts.check_setup(2, ('r1', 'r2')) == ('r1', 'r2')
    assert ts.HEARTBEAT_IDLE_SEC == 1.0             # D-C4 #2


@pytest.mark.parametrize('host', ['0.0.0.0', '', 'localhost', '192.168.0.10', '100.64.0.1',
                                  '::1', '::', None])
def test_hub_opens_only_on_ipv4_loopback(host):
    assert ts.loopback_host(host) is False
    with pytest.raises(ValueError, match='loopback'):
        ts.TelemetryHub(host=host, port=0)


def test_hub_refuses_a_peer_that_is_not_loopback(hubs, monkeypatch):
    h = hubs()
    assert ts.loopback_host('127.0.0.1') and ts.loopback_host('127.0.0.2')
    assert h._listener.getsockname()[0] == '127.0.0.1'
    monkeypatch.setattr(ts, 'loopback_host', lambda host: False)    # 상대가 밖에서 온 것처럼
    s = socket.create_connection(('127.0.0.1', h.port), timeout=2.0)
    assert _wait(lambda: h.refused == 1)
    assert s.recv(1) == b''
    assert h.client_count() == 0 and any('not loopback' in line for line in h.logs)
    s.close()


def test_heartbeat_after_one_idle_second_by_default(hubs):
    h = hubs(heartbeat_idle=ts.HEARTBEAT_IDLE_SEC)
    t0 = time.monotonic()
    s = _join(h)
    assert wire.recv_v2(s) == (wire.KIND_HEARTBEAT, b'', 0)
    first = time.monotonic() - t0
    assert wire.recv_v2(s) == (wire.KIND_HEARTBEAT, b'', 0)
    second = time.monotonic() - t0 - first
    assert 0.9 <= first <= 1.5 and 0.9 <= second <= 1.5
    s.close()


def test_heartbeat_only_while_nothing_else_is_sent(hubs):
    h = hubs(heartbeat_idle=0.4)
    s = _join(h)
    end = time.monotonic() + 1.4                    # 값이 계속 나가는 동안 (0.1 s 마다)
    n = 0
    while time.monotonic() < end:
        n += 1
        h.publish(wire.KIND_ODOM, b'odom-%d' % n, robot=1)
        assert wire.recv_v2(s) == (wire.KIND_ODOM, b'odom-%d' % n, 1)   # heartbeat 가 끼지 않음
        time.sleep(0.1)
    client = next(iter(h._clients))
    assert client.sent[wire.KIND_HEARTBEAT] == 0
    t0 = time.monotonic()                           # 값이 멎으면 유휴 시간 뒤에 온다
    assert wire.recv_v2(s) == (wire.KIND_HEARTBEAT, b'', 0)
    assert 0.2 <= time.monotonic() - t0 <= 0.9
    s.close()


def test_heartbeat_is_timed_per_client(hubs):
    h = hubs(heartbeat_idle=0.6)
    a = _join(h)
    ta = time.monotonic()
    time.sleep(0.3)
    b = _join(h, 2)
    tb = time.monotonic()
    assert wire.recv_v2(a)[0] == wire.KIND_HEARTBEAT
    da = time.monotonic() - ta
    assert wire.recv_v2(b)[0] == wire.KIND_HEARTBEAT
    db = time.monotonic() - tb
    assert 0.5 <= da <= 1.0 and 0.5 <= db <= 1.0    # 저마다 자기 접속 뒤 0.6 s (b 는 a 보다 0.3 s 뒤)
    a.close()
    b.close()


def test_latest_map_goes_to_a_new_client_at_once_and_then_only_when_changed(hubs):
    h = hubs(heartbeat_idle=5.0)
    assert h.publish(wire.KIND_ROBOT_STATUS, b'status-before', robot=1)   # 다른 값은 캐시하지 않음
    assert h.publish(wire.KIND_MAP, MAP1)
    a = _join(h)
    t0 = time.monotonic()
    assert wire.recv_v2(a) == (wire.KIND_MAP, MAP1, 0)      # 접속하자마자, 지도만
    assert time.monotonic() - t0 < 0.5
    assert h.publish(wire.KIND_MAP, MAP1) is True           # 같은 지도: 받되 다시 보내지 않음
    assert h.publish(wire.KIND_MAP, bytearray(MAP1)) is True
    assert h.map_unchanged == 2 and h.published[wire.KIND_MAP] == 1
    assert h.publish(wire.KIND_MAP, MAP2)
    assert wire.recv_v2(a) == (wire.KIND_MAP, MAP2, 0)      # 바뀐 지도만 (MAP1 재전송이 끼지 않음)
    b = _join(h, 2)
    assert wire.recv_v2(b) == (wire.KIND_MAP, MAP2, 0)      # 다시 접속한 손님은 최신 것 하나
    h.publish(wire.KIND_ODOM, b'odom', robot=2)
    assert wire.recv_v2(a) == (wire.KIND_ODOM, b'odom', 2)
    assert wire.recv_v2(b) == (wire.KIND_ODOM, b'odom', 2)  # 지도는 한 번씩만 갔다
    assert h.map_replayed == 2
    a.close()
    b.close()


def test_no_map_is_sent_before_one_was_received(hubs):
    h = hubs(heartbeat_idle=0.2)
    s = _join(h)
    assert wire.recv_v2(s) == (wire.KIND_HEARTBEAT, b'', 0)
    assert h.map_replayed == 0
    s.close()


def test_oversize_map_is_logged_not_sent_and_not_replaced_by_the_old_one(hubs):
    h = hubs(heartbeat_idle=0.2)
    a = _join(h)
    assert h.publish(wire.KIND_MAP, MAP1)
    assert wire.recv_v2(a) == (wire.KIND_MAP, MAP1, 0)
    big = bytes(wire.MAX_PAYLOAD + 1)
    assert h.publish(wire.KIND_MAP, big) is False
    assert h.publish(wire.KIND_MAP, big) is False
    assert h.too_large == 2
    lines = [line for line in h.logs if 'map not sent' in line]
    assert len(lines) == 1 and str(wire.MAX_PAYLOAD + 1) in lines[0]    # 같은 크기는 한 번만 적음
    assert wire.recv_v2(a) == (wire.KIND_HEARTBEAT, b'', 0)             # 아무것도 보내지 않음
    b = _join(h, 2)
    assert wire.recv_v2(b) == (wire.KIND_HEARTBEAT, b'', 0)             # 옛 지도를 주지 않음
    assert h.publish(wire.KIND_MAP, bytes(wire.MAX_PAYLOAD))            # 한도까지는 보낸다
    assert _value(a) == (wire.KIND_MAP, bytes(wire.MAX_PAYLOAD), 0)
    assert _value(b) == (wire.KIND_MAP, bytes(wire.MAX_PAYLOAD), 0)
    assert h.publish(wire.KIND_MAP, MAP1)       # 초과 뒤에 예전과 같은 지도가 와도 다시 보낸다
    assert _value(a) == (wire.KIND_MAP, MAP1, 0)
    a.close()
    b.close()


def test_ctm2_publish_checks_kind_and_robot(hubs):
    one = hubs(robots=('r1',), heartbeat_idle=5.0)
    s = _join(one)
    bad = [(4, b's', 2), (4, b's', 0), (4, b's', 3), (4, b's', True), (4, b'', 1),
           (wire.KIND_MAP, b'm', 1), (wire.KIND_CCTV_IMAGE, b'i', 2),
           (wire.KIND_HEARTBEAT, b'', 0), (wire.KIND_ESTOP, b'\x01', 0), (10, b'x', 0),
           ('4', b's', 1)]
    for kind, payload, robot in bad:
        assert one.publish(kind, payload, robot=robot) is False
    assert one.invalid == len(bad) and one.too_large == 0
    assert one.publish(1, bytes(wire.MAX_PAYLOAD + 1), robot=1) is False
    assert one.too_large == 1
    good = [(5, b'\x01', 1), (4, b's', 1), (wire.KIND_CCTV_OBSERVATIONS, b'o', 0),
            (wire.KIND_CCTV_IMAGE, b'i', 0)]
    for kind, payload, robot in good:
        assert one.publish(kind, payload, robot=robot) is True
        assert wire.recv_v2(s) == (kind, payload, robot)
    assert not any(one.calls)
    s.close()


def test_two_robots_do_not_overwrite_each_other_and_nothing_starves():
    a, b = _pair()
    closed = []
    c = ts._Client(a, 'pair', closed.append, send_timeout=1.0, kinds=wire.KINDS_V2,
                   heartbeat=wire.encode_v2(0), heartbeat_idle=5.0)
    for i in range(3):
        c.offer(1, wire.encode_v2(1, b'r1-image-%d' % i, 1), 1)
    c.offer(wire.KIND_CCTV_IMAGE, wire.encode_v2(7, b'cctv-image'))
    c.offer(1, wire.encode_v2(1, b'r2-image', 2), 2)
    c.offer(1, wire.encode_v2(1, b'r1-image-3', 1), 1)      # r1 이 또 와도 r2·CCTV 앞에 서지 않음
    c.offer(wire.KIND_MAP, wire.encode_v2(6, b'map'))
    c.offer(4, wire.encode_v2(4, b'r2-status', 2), 2)
    c.offer(5, wire.encode_v2(5, b'\x02', 2), 2)
    c.offer(4, wire.encode_v2(4, b'r1-status', 1), 1)
    c.start()
    got = [wire.recv_v2(b) for _ in range(7)]
    assert got == [(5, b'\x02', 2), (4, b'r2-status', 2), (4, b'r1-status', 1),
                   (6, b'map', 0), (1, b'r1-image-3', 1), (7, b'cctv-image', 0),
                   (1, b'r2-image', 2)]
    assert c.replaced[1] == 3 and c.reader is None
    c.close()
    assert closed == [c]
    b.close()


def test_every_estop_request_is_forwarded_as_received(hubs):
    h = hubs()
    s = _join(h)
    sent = [(True, ''), (True, 'r1'), (False, 'r2'), (True, ''), (True, ''), (True, ''),
            (False, ''), (False, '')]
    for on, target in sent:
        s.sendall(wire.encode_estop(on, target))
    assert _wait(lambda: len(h.calls) == len(sent))
    assert h.calls == sent                      # 순서·값 그대로, 같은 요청도 매번 (걸러 내지 않음)
    assert h.estops == {'received': 8, 'delivered': 8, 'rejected': 0, 'undelivered': 0,
                        'failed': 0, 'late': 0}
    assert wire.recv_v2(s) == (wire.KIND_HEARTBEAT, b'', 0)     # 응답은 따로 없다
    s.close()


def test_estop_arrives_split_over_many_writes(hubs):
    h = hubs()
    s = _join(h)
    raw = wire.encode_estop(True, 'r2') + wire.encode_estop(False, 'r2')
    for i in range(len(raw)):
        s.sendall(raw[i:i + 1])
        time.sleep(0.005)
    assert _wait(lambda: h.calls == [(True, 'r2'), (False, 'r2')])
    s.close()


def test_estop_is_forwarded_while_the_send_side_is_blocked(hubs):
    h = hubs(heartbeat_idle=5.0, send_timeout=20.0)
    s = _join(h)                                # 읽지 않는 손님
    client = next(iter(h._clients))
    big = bytes(4_000_000)
    for i in range(6):
        h.publish(1, big, robot=1)
        time.sleep(0.1)
    h.publish(4, b'status', robot=1)
    time.sleep(0.3)
    with client._cond:
        assert (4, 1) in client._slots          # 보내기 스레드가 sendall 에 막혀 있다
    t0 = time.monotonic()
    s.sendall(wire.encode_estop(True, 'r1'))
    assert _wait(lambda: h.calls == [(True, 'r1')], timeout=1.0)
    assert time.monotonic() - t0 < 0.5
    with client._cond:
        assert (4, 1) in client._slots          # 그동안에도 보내기는 여전히 막혀 있었다
    s.close()


def test_values_and_estops_flow_both_ways_at_once(hubs):
    h = hubs(heartbeat_idle=5.0)
    s = _join(h)
    got = []

    def read():
        try:
            while len(got) < 200:
                got.append(wire.recv_v2(s))
        except (OSError, EOFError, ValueError):
            pass

    reader = threading.Thread(target=read, daemon=True)
    reader.start()
    for i in range(200):
        h.publish(wire.KIND_ODOM, b'odom-%03d' % i, robot=1 + i % 2)
        if i % 4 == 0:
            s.sendall(wire.encode_estop(i % 8 == 0, 'r1'))
        while len(got) <= i and reader.is_alive():
            time.sleep(0.0005)
    reader.join(timeout=3.0)
    assert got == [(wire.KIND_ODOM, b'odom-%03d' % i, 1 + i % 2) for i in range(200)]
    assert _wait(lambda: len(h.calls) == 50)
    assert h.calls == [(i % 8 == 0, 'r1') for i in range(0, 200, 4)]
    s.close()


def test_estop_for_a_robot_that_is_not_configured_is_dropped_not_widened(hubs):
    h = hubs(robots=('r1',))
    s = _join(h)
    s.sendall(wire.encode_estop(True, 'r2'))
    s.sendall(wire.encode_estop(False, 'r2'))
    assert _wait(lambda: h.estops['rejected'] == 2)
    assert h.calls == []                        # '전체'나 r1 로 바꿔 내지 않는다
    assert any("target='r2'" in line and 'not forwarded' in line for line in h.logs)
    s.sendall(wire.encode_estop(True, 'r1'))    # 연결은 그대로, 맞는 요청은 계속 받는다
    s.sendall(wire.encode_estop(True, ''))
    assert _wait(lambda: h.calls == [(True, 'r1'), (True, '')])
    assert h.client_count() == 1
    s.close()


@pytest.mark.parametrize('raw', [
    wire.encode_v2(4, b'status', 1),                        # 순방향 종류
    wire.encode_v2(wire.KIND_HEARTBEAT),
    wire.encode_packet(4, b'status'),                       # CTM1
    struct.pack('!4sBBI', b'CTM2', 9, 0, 1) + b'\x02',      # 0/1 이 아닌 값
    struct.pack('!4sBBI', b'CTM2', 9, 0, 3) + b'\x01r9',    # 모르는 대상
    struct.pack('!4sBBI', b'CTM2', 9, 1, 1) + b'\x01',      # robot 0 이 아님
    struct.pack('!4sBBI', b'CTM2', 9, 0, 0),                # 본문 없음
    struct.pack('!4sBBI', b'CTM2', 9, 0, 4194304),          # 길이
    b'stop please\n',
])
def test_a_client_that_sends_anything_but_a_valid_estop_is_dropped(hubs, raw):
    h = hubs(heartbeat_idle=5.0)
    s = _join(h)
    s.sendall(raw)
    assert s.recv(1) == b''                     # 그 손님만 끊는다
    assert _wait(lambda: h.client_count() == 0)
    assert h.calls == [] and h.estops['received'] == 0
    assert any('bad packet' in line for line in h.logs)
    t = _join(h)                                # 서버는 계속 받는다
    t.sendall(wire.encode_estop(True, ''))
    assert _wait(lambda: h.calls == [(True, '')])
    s.close()
    t.close()


def test_disconnect_never_replays_or_releases_an_estop(hubs):
    h = hubs(heartbeat_idle=0.2)
    s = _join(h)
    s.sendall(wire.encode_estop(True, ''))
    assert _wait(lambda: h.calls == [(True, '')])
    s.sendall(wire.encode_estop(False, '')[:-1])    # 해제 요청을 보내다 말고 끊김
    s.close()
    assert _wait(lambda: h.client_count() == 0)
    assert _quiet(h) and h.calls == [(True, '')]    # 풀지 않는다, 읽다 만 요청도 넘기지 않는다
    t = _join(h)                                    # 다시 접속해도 지난 요청을 다시 내지 않는다
    assert wire.recv_v2(t) == (wire.KIND_HEARTBEAT, b'', 0)     # 손님에게도 정지를 되보내지 않음
    assert _quiet(h) and h.calls == [(True, '')]
    u = _join(h, 2)
    u.sendall(wire.encode_estop(True, 'r1'))
    assert _wait(lambda: h.calls == [(True, ''), (True, 'r1')])
    h.close()                                       # 서버를 닫을 때도 내지 않는다
    assert _quiet(h, 0.2) and h.calls == [(True, ''), (True, 'r1')]
    assert h.estops['received'] == 2
    t.close()
    u.close()


def test_estop_without_a_callback_is_counted_and_a_failing_callback_does_not_stop_the_reader(hubs):
    h = hubs(callback=False)
    s = _join(h)
    s.sendall(wire.encode_estop(True, ''))
    assert _wait(lambda: h.estops['undelivered'] == 1)
    assert any('no on_estop' in line for line in h.logs) and h.client_count() == 1
    seen = []

    def flaky(on, target):
        seen.append((on, target))
        if len(seen) == 1:
            raise RuntimeError('publisher gone')

    h.on_estop = flaky                              # telemetry_ros2.install 처럼 나중에 넣는다
    s.sendall(wire.encode_estop(True, 'r1'))
    s.sendall(wire.encode_estop(True, 'r1'))        # 같은 요청을 다시 보내면 다시 넘긴다
    assert _wait(lambda: len(seen) == 2)
    assert h.estops == {'received': 3, 'delivered': 1, 'rejected': 0, 'undelivered': 1,
                        'failed': 1, 'late': 0}
    assert any('publisher gone' in line for line in h.logs)
    s.close()


def test_estops_from_two_clients_are_forwarded_one_at_a_time(hubs):
    h = hubs()
    busy, overlaps, calls = threading.Lock(), [], []

    def slow(on, target):
        overlaps.append(not busy.acquire(blocking=False))
        time.sleep(0.01)
        calls.append((on, target))
        if not overlaps[-1]:
            busy.release()

    h.on_estop = slow
    a, b = _join(h), _join(h, 2)
    for _ in range(10):
        a.sendall(wire.encode_estop(True, 'r1'))
        b.sendall(wire.encode_estop(True, 'r2'))
    assert _wait(lambda: len(calls) == 20)
    assert not any(overlaps)
    assert calls.count((True, 'r1')) == 10 and calls.count((True, 'r2')) == 10
    a.close()
    b.close()


def test_ctm2_hub_close_ends_both_threads_of_each_client(hubs):
    h = hubs()
    s = _join(h)
    client = next(iter(h._clients))
    assert client.thread.is_alive() and client.reader.is_alive()
    h.close()
    assert not client.thread.is_alive() and not client.reader.is_alive()
    assert s.recv(16) in (b'', wire.encode_v2(0))
    s.close()


# ---- 중계가 멈췄다 다시 돌 때 쌓인 해제 (SIGSTOP 모사) ----

class StallClock:
    """읽기 루프의 시계. freeze() 로 루프를 시각 확인에서 세우고 resume(초) 로 그만큼 지난 뒤 다시 돌린다."""

    def __init__(self):
        self.now = 100.0
        self._run = threading.Event()
        self._run.set()
        self._held = threading.Event()

    def __call__(self):
        if not self._run.is_set():
            self._held.set()
            self._run.wait()
        return self.now

    def freeze(self):
        self._held.clear()
        self._run.clear()
        assert self._held.wait(2.0)             # 읽기 스레드가 멈춰 섰다

    def resume(self, after):
        self.now += after
        self._run.set()


def test_release_sent_while_the_relay_was_stopped_is_discarded_after_it_resumes(hubs):
    clock = StallClock()
    h = hubs(robots=('r1',), heartbeat_idle=30.0, stall_clock=clock)
    s = _join(h)
    s.sendall(wire.encode_estop(True, 'r1'))
    assert _wait(lambda: h.calls == [(True, 'r1')])
    clock.freeze()                              # 중계가 멈춤 (SIGSTOP)
    s.sendall(wire.encode_estop(False, 'r1'))   # 그동안 관제가 해제를 보내고
    s.sendall(wire.encode_estop(False, ''))
    s.close()                                   # 중계가 끊긴 줄 알고 연결을 닫음
    time.sleep(0.2)
    clock.resume(ts.STALL_SEC)                  # 다시 돎 (SIGCONT)
    assert _wait(lambda: h.client_count() == 0)
    assert _quiet(h) and h.calls == [(True, 'r1')]      # 뒤늦게 풀지 않는다
    assert h.estops['late'] == 2 and h.estops['delivered'] == 1
    assert any('late release discarded' in line for line in h.logs)
    assert any('read loop stalled' in line and 'closed' in line for line in h.logs)


def test_on_sent_while_the_relay_was_stopped_is_forwarded_at_once_and_the_client_must_reconnect(
        hubs):
    clock = StallClock()
    h = hubs(heartbeat_idle=30.0, stall_clock=clock)
    s = _join(h)
    clock.freeze()
    for on, target in [(True, 'r1'), (False, 'r1'), (True, ''), (False, ''), (True, 'r2')]:
        s.sendall(wire.encode_estop(on, target))
    s.sendall(wire.encode_estop(False, 'r2')[:-1])      # 보내다 만 해제
    time.sleep(0.2)
    clock.resume(30.0)
    assert _wait(lambda: len(h.calls) == 3)
    assert h.calls == [(True, 'r1'), (True, ''), (True, 'r2')]      # 켬은 막지 않는다
    assert s.recv(64) == b''                    # 연결은 끊는다 (손님이 열어 둔 채여도)
    assert _wait(lambda: h.client_count() == 0)
    assert h.estops['late'] == 2 and _quiet(h)
    t = _join(h)                                # 다시 접속해 보낸 해제는 넘긴다
    t.sendall(wire.encode_estop(False, ''))
    assert _wait(lambda: h.calls[-1] == (False, ''))
    assert h.client_count() == 1
    s.close()
    t.close()


def test_a_short_pause_of_the_relay_is_not_taken_for_a_stall(hubs):
    clock = StallClock()
    h = hubs(heartbeat_idle=30.0, stall_clock=clock)
    s = _join(h)
    clock.freeze()
    s.sendall(wire.encode_estop(False, 'r1'))
    time.sleep(0.1)
    clock.resume(ts.STALL_SEC - 0.1)
    assert _wait(lambda: h.calls == [(False, 'r1')])
    assert h.client_count() == 1 and h.estops['late'] == 0
    s.close()


def test_release_is_checked_again_just_before_it_is_forwarded(hubs, monkeypatch):
    clock = StallClock()
    h = hubs(heartbeat_idle=30.0, stall_clock=clock)
    s = _join(h)
    parse = ts._parse

    def stopped_after_reading(buf):
        out = parse(buf)
        if out[0]:
            clock.now += 10.0                   # 읽은 뒤 넘기기 전에 멈췄다 다시 돎
        return out

    monkeypatch.setattr(ts, '_parse', stopped_after_reading)
    s.sendall(wire.encode_estop(True, 'r1') + wire.encode_estop(False, 'r1') +
              wire.encode_estop(True, 'r2'))
    assert _wait(lambda: h.client_count() == 0)
    assert h.calls == [(True, 'r1'), (True, 'r2')] and h.estops['late'] == 1
    s.close()


def test_an_idle_connection_is_not_taken_for_a_stall(hubs):
    """실제 시계. STALL_SEC 넘게 아무것도 보내지 않은 연결의 해제·켬은 그대로 넘긴다."""
    h = hubs(heartbeat_idle=0.5)
    assert h._stall_clock is ts.stall_clock
    s = _join(h)
    end = time.monotonic() + ts.STALL_SEC + 0.7
    while time.monotonic() < end:
        assert wire.recv_v2(s) == (wire.KIND_HEARTBEAT, b'', 0)
    s.sendall(wire.encode_estop(False, 'r1'))
    s.sendall(wire.encode_estop(True, ''))
    assert _wait(lambda: h.calls == [(False, 'r1'), (True, '')])
    assert h.client_count() == 1 and h.estops['late'] == 0
    assert not any('stalled' in line for line in h.logs)
    s.close()


def test_a_packet_that_is_not_finished_in_time_is_dropped_with_the_connection(hubs):
    clock = StallClock()
    h = hubs(heartbeat_idle=30.0, stall_clock=clock)
    s = _join(h)
    raw = wire.encode_estop(False, 'r1')
    s.sendall(raw[:6])
    time.sleep(0.5)                             # 읽기 루프가 앞부분을 봤다
    clock.now += ts.PARTIAL_SEC - 0.1
    time.sleep(0.5)
    assert h.client_count() == 1                # 아직은 기다린다
    clock.now += 0.2
    assert _wait(lambda: h.client_count() == 0)
    assert any('not finished' in line for line in h.logs)
    with contextlib.suppress(OSError):
        s.sendall(raw[6:])                      # 나머지가 뒤늦게 와도 넘기지 않는다
    assert _quiet(h) and h.calls == [] and h.estops['received'] == 0
    s.close()


RELAY = """
import os, time
# Multiple threads share stdout. Emit each marker in a single pipe write even with -u.
def marker(text):
    os.write(1, (text + chr(10)).encode())

from robot_mission import telemetry_server as ts
hub = ts.TelemetryHub(port=0, version=2, robots=('r1',),
                      on_estop=lambda on, target: marker(f'ESTOP {on} {target!r}'),
                      log=lambda text: marker('LOG ' + text))
marker(f'PORT {hub.port}')
time.sleep(120)
"""


def test_sigstop_of_the_relay_process_does_not_apply_a_release_late():
    """실제 프로세스에 SIGSTOP·SIGCONT (ROS 없음, loopback). 시험이 띄운 프로세스에만 신호를 보낸다."""
    import os
    import signal
    import subprocess
    import sys
    env = dict(os.environ, PYTHONPATH=os.pathsep.join(
        [os.path.dirname(os.path.dirname(ts.__file__)), os.environ.get('PYTHONPATH', '')]))
    proc = subprocess.Popen([sys.executable, '-c', RELAY], stdout=subprocess.PIPE, text=True,
                            env=env)
    lines = []
    threading.Thread(target=lambda: lines.extend(iter(proc.stdout.readline, '')),
                     daemon=True).start()
    try:
        assert _wait(lambda: any(line.startswith('PORT') for line in lines), timeout=10.0)
        port = int(lines[0].split()[1])
        s = socket.create_connection(('127.0.0.1', port), timeout=2.0)
        s.sendall(wire.encode_estop(True, 'r1'))
        assert _wait(lambda: "ESTOP True 'r1'\n" in lines)

        def state():
            with open(f'/proc/{proc.pid}/stat') as f:
                return f.read().rsplit(')', 1)[1].split()[0]

        os.kill(proc.pid, signal.SIGSTOP)
        assert _wait(lambda: state() == 'T')
        s.sendall(wire.encode_estop(False, 'r1'))       # 멈춘 동안 해제, 이어서 전체 켬
        s.sendall(wire.encode_estop(True, ''))
        s.close()                                       # 관제는 중계 끊김으로 보고 닫는다
        time.sleep(ts.STALL_SEC + 0.5)
        os.kill(proc.pid, signal.SIGCONT)
        assert _wait(lambda: any('client closed' in line for line in lines), timeout=5.0)
        time.sleep(0.5)
        assert not any(line.startswith('ESTOP False') for line in lines)   # 뒤늦게 풀지 않았다
        assert "ESTOP True ''\n" in lines                                   # 켬은 재개 직후 넘겼다
        assert any('late release discarded' in line for line in lines)
        t = socket.create_connection(('127.0.0.1', port), timeout=2.0)     # 다시 접속하면 된다
        t.sendall(wire.encode_estop(False, 'r1'))
        assert _wait(lambda: "ESTOP False 'r1'\n" in lines)
        t.close()
    finally:
        with contextlib.suppress(OSError):
            os.kill(proc.pid, signal.SIGCONT)
        proc.kill()
        proc.wait(timeout=5.0)


# ---- CTM2 node 진입부 (격리 LOCALHOST, 가짜 install: ROS 발행 없음) ----

@pytest.fixture(autouse=True)
def isolated_ros(monkeypatch):
    """C 임의, 다른 파트 미합의: 이 파일의 시험 노드가 모두 이 PC 밖으로 나가지 않게 한다."""
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('ROS_DOMAIN_ID', '87')
    monkeypatch.delenv('ROS_STATIC_PEERS', raising=False)


class FakeBinding:
    def __init__(self, node, hub, **kw):
        self.node, self.hub, self.kw, self.closed = node, hub, kw, 0
        hub.on_estop = self.on_estop
        self.estops = []

    def on_estop(self, on, target):
        self.estops.append((on, target))

    def close(self):
        self.closed += 1


@pytest.fixture
def fake_install(monkeypatch):
    from robot_mission import telemetry_ros2
    made = []

    def install(node, hub, **kw):
        made.append(FakeBinding(node, hub, **kw))
        return made[-1]

    monkeypatch.setattr(telemetry_ros2, 'install', install)
    return made


def _own_topics(node):
    skip = ('/parameter_events', '/rosout')
    return (sorted(s.topic_name for s in node.subscriptions if s.topic_name not in skip),
            sorted(p.topic_name for p in node.publishers if p.topic_name not in skip))


def test_ctm2_node_leaves_every_subscription_to_install(isolated_ros, fake_install, hubs,
                                                        monkeypatch):
    import rclpy
    monkeypatch.setattr(ts, 'default_encoder', _no_encoder)
    h = hubs(robots=('r1',), callback=False)
    rclpy.init(args=['--ros-args', '-p', 'camera_transport:=compressed'])
    node = None
    try:
        node = ts.make_node(h, encoder='enc', rate_hz=7.0)
        assert len(fake_install) == 1               # CTM2 일 때만, 한 번
        binding = fake_install[0]
        assert (binding.node, binding.hub) == (node, h)
        assert binding.kw == {'encoder': 'enc', 'rate_hz': 7.0}
        assert node.camera_transport == 'compressed' and node.ros2 is binding
        assert _own_topics(node) == ([], [])        # CTM1 구독·영상 작업자를 겹쳐 만들지 않는다
        assert node.worker is None
        s = _join(h)
        s.sendall(wire.encode_estop(True, 'r1'))    # TCP → hub → install 이 넣은 콜백
        assert _wait(lambda: binding.estops == [(True, 'r1')])
        binding.rejected = 3                        # 버린 영상 수는 install 이 돌려준 것에서 읽는다
        lines = []
        monkeypatch.setattr(node.get_logger().__class__, 'info',
                            lambda self, text, **kw: lines.append(text))
        node._stats()
        assert len(lines) == 1 and ' rejected=3 ' in lines[0] and "'delivered': 1" in lines[0]
        node._stats()                               # 바뀐 것이 없으면 다시 적지 않는다
        assert len(lines) == 1
        node.destroy_node()
        node = None
        assert binding.closed == 1 and h.on_estop is None
        s.sendall(wire.encode_estop(False, 'r1'))   # 노드가 없어진 뒤에는 넘기지 않는다
        assert _wait(lambda: h.estops['undelivered'] == 1)
        assert binding.estops == [(True, 'r1')]
        s.close()
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


def test_ctm1_node_never_calls_install(isolated_ros, monkeypatch):
    import rclpy
    from robot_mission import telemetry_ros2

    def install(node, hub, **kw):
        raise AssertionError('CTM1 에서는 telemetry_ros2.install 을 부르지 않아야 한다')

    monkeypatch.setattr(telemetry_ros2, 'install', install)
    h = ts.TelemetryHub(port=0)
    rclpy.init()
    node = None
    try:
        node = ts.make_node(h, FakeEncoderImage())
        assert _own_topics(node) == (['/camera/image_raw', '/odom', '/perception/observations',
                                      '/robot/status', '/safety/stop_reason'], [])
        assert node.ros2 is None and node.worker is not None
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        h.close()


def test_ctm2_node_is_destroyed_when_install_fails(isolated_ros, hubs, monkeypatch):
    import rclpy
    from robot_mission import telemetry_ros2

    def install(node, hub, **kw):
        hub.on_estop = lambda on, target: None
        raise RuntimeError('install failed')

    monkeypatch.setattr(telemetry_ros2, 'install', install)
    h = hubs(callback=False)
    rclpy.init()
    try:
        with pytest.raises(RuntimeError, match='install failed'):
            ts.make_node(h, FakeEncoderImage())
        assert h.on_estop is None                   # 반쯤 만든 노드로 정지가 넘어가지 않는다
    finally:
        rclpy.try_shutdown()


@pytest.mark.parametrize('robots,prefixes', [(('r1',), ['']), (('r1', 'r2'), ['/r1', '/r2'])])
def test_ctm2_node_with_the_real_install_has_each_topic_once(isolated_ros, hubs, robots,
                                                             prefixes):
    """실제 telemetry_ros2.install (builder3). 격리 LOCALHOST 에서 구독·발행기만 만들고 내보내지 않는다."""
    import rclpy
    h = hubs(robots=robots, callback=False)
    rclpy.init()
    node = None
    try:
        node = ts.make_node(h, FakeEncoderImage())
        subs, pubs = _own_topics(node)
        per_robot = ['/camera/image_raw', '/odom', '/perception/observations', '/robot/status',
                     '/safety/stop_reason']
        assert subs == sorted([p + t for p in prefixes for t in per_robot] +
                              ['/map', '/cctv/image_raw/compressed',
                               '/perception/cctv/observations'])     # 겹친 구독 없음
        assert pubs == sorted(p + '/safety/estop' for p in prefixes)
        assert callable(h.on_estop)
        node.destroy_node()
        node = None
        assert h.on_estop is None
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


@pytest.mark.parametrize('env,version,robots', [
    ({}, 1, ('r1',)),
    ({'C_TELEMETRY_VERSION': '1', 'C_TELEMETRY_ROBOTS': 'r1'}, 1, ('r1',)),
    ({'C_TELEMETRY_VERSION': '2'}, 2, ('r1',)),
    ({'C_TELEMETRY_VERSION': '2', 'C_TELEMETRY_ROBOTS': 'r1,r2'}, 2, ('r1', 'r2')),
])
def test_main_takes_version_and_robots_from_env(isolated_ros, fake_install, monkeypatch, env,
                                                version, robots):
    import rclpy
    port = _free_port()
    monkeypatch.setenv('C_TELEMETRY_PORT', str(port))
    for name in ('C_TELEMETRY_VERSION', 'C_TELEMETRY_ROBOTS'):
        monkeypatch.delenv(name, raising=False)
    for name, value in env.items():
        monkeypatch.setenv(name, value)
    seen = []

    def stop(node):
        seen.append((node.hub.version, node.hub.robots, node.hub.port,
                     node.hub._listener.getsockname()[0], len(list(node.subscriptions))))
        raise KeyboardInterrupt

    monkeypatch.setattr(rclpy, 'spin', stop)
    monkeypatch.setattr(ts, 'default_encoder', FakeEncoderImage)
    ts.main([])
    assert seen[0][:4] == (version, robots, port, '127.0.0.1')
    assert len(fake_install) == (1 if version == 2 else 0)      # CTM2 를 명시한 때만
    assert (seen[0][4] == 0) is (version == 2)
    if version == 2:
        assert fake_install[0].closed == 1 and fake_install[0].hub.on_estop is None
    with socket.socket() as s:          # 끝난 뒤에는 포트를 놓는다
        s.bind(('127.0.0.1', port))


@pytest.mark.parametrize('env', [
    {'C_TELEMETRY_ROBOTS': 'r1,r2'},                                # CTM1 은 2대를 가리지 못한다
    {'C_TELEMETRY_VERSION': '1', 'C_TELEMETRY_ROBOTS': 'r1,r2'},
    {'C_TELEMETRY_VERSION': '3'},
    {'C_TELEMETRY_VERSION': '2', 'C_TELEMETRY_ROBOTS': 'r2'},
])
def test_main_refuses_a_wrong_env_before_opening_anything(monkeypatch, env):
    import rclpy
    port = _free_port()
    monkeypatch.setenv('C_TELEMETRY_PORT', str(port))
    for name in ('C_TELEMETRY_VERSION', 'C_TELEMETRY_ROBOTS'):
        monkeypatch.delenv(name, raising=False)
    for name, value in env.items():
        monkeypatch.setenv(name, value)

    def no_ros(*args, **kw):
        raise AssertionError('틀린 설정이면 ROS 를 시작하기 전에 멈춰야 한다')

    monkeypatch.setattr(rclpy, 'init', no_ros)
    monkeypatch.setattr(ts, 'TelemetryHub', no_ros)
    with pytest.raises(ValueError, match='C_TELEMETRY|telemetry'):
        ts.main([])
