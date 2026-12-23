"""
C 관제 전달 서버 (telemetry_server).

D가 A·B ROS 입력을 직접 구독하지 않고 C에서 받도록 한 곳에 모아 TCP로 넘긴다. C 임의, 다른 파트 미합의 (12-21 main 지시 공유 계약, 시험용).

구독 (D console_node와 같은 토픽·QoS, 로봇 1대 r1·접두어 없음)
  /perception/observations  TargetObservationArray  RELIABLE KEEP_LAST 10
  /camera/image_raw         sensor_msgs/Image       RELIABLE KEEP_LAST 1 (C 임의)
                            camera_transport=raw (기본) 일 때만
  /camera/image_raw/compressed  CompressedImage     BEST_EFFORT KEEP_LAST 1 (C 임의)
                            camera_transport=compressed 일 때만
  /odom                     nav_msgs/Odometry       depth 10
  /robot/status             RobotStatus             RELIABLE KEEP_LAST 10
  /safety/stop_reason       std_msgs/UInt8          depth 10

내보내기: 127.0.0.1:C_TELEMETRY_PORT(기본 18766)의 TCP 손님마다 telemetry_wire 패킷.
  - B 관측은 원문을 종류 2로 그대로 보낸다 (C가 고치거나 줄이지 않음).
  - 영상은 라벨·박스를 그리지 않는다. 작업자 스레드가 최신 1장만 남겨 단조 시계 격자로 최대
    TARGET_FPS(15)까지 telemetry_image.JpegEncoder(jpeg_quality=80)로 압축하고, 원래 영상 header를
    그대로 쓴 CompressedImage(종류 1)로 보낸다. 같은 영상(stamp·frame_id)은 다시 보내지 않는다.
    화면의 라벨·박스 표시는 D가 B 관측(종류 2)으로 한다.
  - camera_transport=compressed (실물 Pi 용. C 임의, 다른 파트 미합의): 압축 토픽 하나만 구독하고
    비압축 토픽은 구독하지 않는다. 토픽 이름은 A real.launch.py 의 remap, 값 이름은 D console_node 의
    camera_transport 와 같다. 받은 JPEG 바이트를 다시 압축하지 않고 그대로 넘긴다 (같은 작업자: 최대
    fps, 같은 영상 버리기, 원래 header, format 은 전처럼 'jpeg'). cv2·numpy 를 쓰지 않는다.
    format 이 JPEG 가 아니거나, 비었거나, JPEG 시작(FF D8 FF)·끝(FF D9) 표시가 없는 영상은 버리고
    다음 영상을 기다린다 (rejected). 그림 내용은 풀어 보지 않는다.
  - 손님은 접속한 뒤 publish된 값만 받는다 (지난 값 재전송 없음).
  - 손님마다 종류별 최신 1개만 담아 둔다 (느린 손님은 덮어써서 버림). ROS 콜백은
    소켓을 기다리지 않는다. 손님이 끊기거나 보내기가 send_timeout을 넘으면 그 손님만 정리한다.
기존 C 임무 TCP(d_link)와 D의 비상 정지 직접 출력은 바꾸지 않는다.

실행: python3 -m robot_mission.telemetry_server --ros-args -p use_sim_time:=true
      python3 -m robot_mission.telemetry_server --ros-args -p camera_transport:=compressed
"""
import os
import select
import socket
import threading
import time

from robot_mission import telemetry_wire as wire

MAX_CLIENTS = 4                 # C 임의
PEER_CHECK_SEC = 0.5           # C 임의: 보낼 것이 없을 때 끊김 확인 주기
SEND_TIMEOUT_SEC = 2.0          # C 임의: 한 패킷 보내기가 이보다 오래 막히면 그 손님을 끊음
TARGET_FPS = 15.0               # C 임의, 다른 파트 미합의: 영상 최대 전달 fps (A sim 카메라 15 Hz)
JPEG_QUALITY = 80               # C 임의, 다른 파트 미합의
STATS_WINDOW = 31               # 최근 fps 계산에 쓰는 보낸 시각 수
CAMERA_TRANSPORTS = ('raw', 'compressed')   # D console_node camera_transport 와 같은 값
COMPRESSED_TOPIC = '/camera/image_raw/compressed'   # A real.launch.py usb_cam remap 과 같은 이름
SEND_ORDER = (wire.KIND_STOP_REASON, wire.KIND_ROBOT_STATUS, wire.KIND_OBSERVATIONS,
              wire.KIND_ODOM, wire.KIND_IMAGE)


class _Client:
    """손님 하나. 종류별 최신 패킷 1개만 보관하고 전용 스레드가 보낸다."""

    def __init__(self, sock, addr, on_close, send_timeout):
        self.sock = sock
        self.addr = addr
        self._on_close = on_close
        self._cond = threading.Condition()
        self._slots = {}
        self._closed = False
        self.sent = {k: 0 for k in wire.KINDS}
        self.replaced = {k: 0 for k in wire.KINDS}
        sock.settimeout(send_timeout)
        self.thread = threading.Thread(target=self._run, name=f'telemetry-send-{addr}',
                                       daemon=True)

    def offer(self, kind, packet):
        """막히지 않음. 아직 못 보낸 같은 종류가 있으면 덮어쓴다."""
        with self._cond:
            if self._closed:
                return
            if kind in self._slots:
                self.replaced[kind] += 1
            self._slots[kind] = packet
            self._cond.notify()

    def _take(self):
        while True:
            with self._cond:
                if not self._slots and not self._closed:
                    self._cond.wait(PEER_CHECK_SEC)
                if self._closed:
                    return None
                for kind in SEND_ORDER:
                    if kind in self._slots:
                        return kind, self._slots.pop(kind)
            if self._peer_closed():     # 보낼 것이 없을 때도 끊긴 손님을 정리
                return None

    def _peer_closed(self):
        """손님이 닫았으면 True. 손님이 보낸 바이트는 쓰지 않고 버린다."""
        # settimeout 소켓의 recv는 MSG_DONTWAIT여도 시간 제한까지 기다리므로 select로 먼저 본다
        try:
            readable, _, _ = select.select([self.sock], [], [], 0)
            if not readable:
                return False
            return self.sock.recv(4096) == b''
        except (BlockingIOError, InterruptedError, socket.timeout):
            return False
        except (OSError, ValueError):
            return True

    def _run(self):
        try:
            while True:
                item = self._take()
                if item is None:
                    return
                self.sock.sendall(item[1])
                self.sent[item[0]] += 1
        except OSError:
            pass
        finally:
            self.close()

    def close(self):
        with self._cond:
            if self._closed:
                return
            self._closed = True
            self._slots.clear()
            self._cond.notify_all()
        try:
            self.sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self.sock.close()
        self._on_close(self)


class TelemetryHub:
    """ROS와 무관한 TCP 쪽. publish()는 ROS 콜백·그리기 작업자에서 부르며 막히지 않는다."""

    def __init__(self, host=wire.BIND_HOST, port=wire.DEFAULT_PORT,
                 max_clients=MAX_CLIENTS, send_timeout=SEND_TIMEOUT_SEC, log=None):
        self._log = log or (lambda text: None)
        self._lock = threading.Lock()
        self._clients = set()
        self.max_clients = max_clients
        self.send_timeout = send_timeout
        self.published = {k: 0 for k in wire.KINDS}
        self.too_large = 0
        self.accepted = 0
        self.refused = 0
        self._stop = threading.Event()
        self._listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._listener.bind((host, port))
        self._listener.listen(max_clients)
        self._listener.settimeout(0.5)
        self.port = self._listener.getsockname()[1]
        self._accept_thread = threading.Thread(target=self._accept_loop,
                                               name='telemetry-accept', daemon=True)
        self._accept_thread.start()

    def client_count(self):
        with self._lock:
            return len(self._clients)

    def publish(self, kind, payload):
        """직렬화된 본문을 모든 손님에 최신값으로 넘긴다. 너무 크면 버리고 False."""
        try:
            packet = wire.encode_packet(kind, payload)
        except ValueError:
            with self._lock:
                self.too_large += 1
            return False
        with self._lock:
            self.published[kind] += 1
            clients = list(self._clients)
        for c in clients:
            c.offer(kind, packet)
        return True

    def _accept_loop(self):
        while not self._stop.is_set():
            try:
                sock, addr = self._listener.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            try:
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            except OSError:
                sock.close()
                continue
            # 지난 값은 다시 보내지 않는다: 접속한 뒤 publish된 값만 받는다 (예전 값 재전송 경쟁 없음)
            with self._lock:
                full = len(self._clients) >= self.max_clients
                if not full:
                    client = _Client(sock, addr, self._forget, self.send_timeout)
                    self._clients.add(client)
                    self.accepted += 1
                else:
                    self.refused += 1
            if full:
                sock.close()
                self._log(f'telemetry client refused (max {self.max_clients}) {addr}')
                continue
            client.thread.start()
            self._log(f'telemetry client connected {addr}')

    def _forget(self, client):
        with self._lock:
            known = client in self._clients
            self._clients.discard(client)
        if known:
            self._log(f'telemetry client closed {client.addr} sent={client.sent} '
                      f'replaced={client.replaced}')

    def close(self):
        self._stop.set()
        try:
            self._listener.close()
        except OSError:
            pass
        self._accept_thread.join(timeout=2.0)
        with self._lock:
            clients = list(self._clients)
        for c in clients:
            c.close()
        for c in clients:
            if c.thread.is_alive() and c.thread is not threading.current_thread():
                c.thread.join(timeout=2.0)


class Pacer:
    """
    목표 주기 격자.

    보낸 시각이 아니라 예정 시각에 주기를 더해 다음 예정을 잡으므로
    인코딩 시간이 쌓여 늦어지지(drift) 않는다. 한 주기 넘게 늦으면 밀린 몫을 몰아 보내지 않고
    지금부터 다시 잡는다. 시각은 단조 시계(초).
    """

    def __init__(self, rate_hz):
        rate_hz = float(rate_hz)
        if not rate_hz > 0:
            raise ValueError(f'rate_hz must be > 0, got {rate_hz!r}')
        self.period = 1.0 / rate_hz
        self.next_due = None
        self.resyncs = 0

    def wait_time(self, now):
        """지금 보내도 되면 0, 아니면 남은 초."""
        return 0.0 if self.next_due is None else max(0.0, self.next_due - now)

    def mark(self, now):
        """now에 한 장을 보냈다."""
        if self.next_due is None or now - self.next_due >= self.period:
            if self.next_due is not None:
                self.resyncs += 1
            self.next_due = now + self.period
        else:
            self.next_due += self.period


def frame_key(image_msg):
    """같은 영상인지 가리는 열쇠 (stamp, frame_id). stamp가 0이면 None (가리지 않음)."""
    try:
        h = image_msg.header
        stamp = (int(h.stamp.sec), int(h.stamp.nanosec))
    except (AttributeError, TypeError, ValueError):
        return None
    if stamp == (0, 0):
        return None
    return stamp + (str(h.frame_id),)


class FrameWorker:
    """
    카메라 영상을 목표 fps 이하로 JPEG 압축해 넘긴다. 그리기(라벨·박스)는 하지 않는다.

    - 최신 1장만 남긴다: 보내기 전에 새 영상이 오면 덮어쓴다 (skipped).
    - 같은 영상(같은 stamp·frame_id)은 다시 보내지 않는다 (duplicates).
    - 예정 시각 전에 온 영상은 버리지 않고 예정 시각까지 기다렸다 보낸다. 그래서 흔들리는
      15 Hz 입력도 15 fps 한도에서 절반으로 줄지 않는다.
    - 압축은 이 작업자 스레드에서만 한다 (ROS 콜백·다른 토픽 전달을 막지 않음).
    """

    def __init__(self, encoder, emit, rate_hz=TARGET_FPS, log=None, clock=time.monotonic):
        self._encoder = encoder               # encoder.encode(image_msg) -> JPEG bytes
        self._emit = emit                     # emit(image_msg, jpeg_bytes)
        self._log = log or (lambda text: None)
        self._clock = clock
        self.pacer = Pacer(rate_hz)
        self._cond = threading.Condition()
        self._image = None
        self._last_key = None
        self._closed = False
        self.received = 0
        self.skipped = 0                      # 보내기 전에 새 영상으로 덮인 수
        self.duplicates = 0                   # 이미 받은 영상과 같아 버린 수
        self.encoded = 0
        self.failed = 0
        self.emit_times = []                  # 최근 보낸 시각 (단조, 최대 STATS_WINDOW개)
        self._thread = threading.Thread(target=self._run, name='telemetry-frames', daemon=True)
        self._thread.start()

    def submit(self, image_msg):
        with self._cond:
            self.received += 1
            key = frame_key(image_msg)
            if key is not None and key == self._last_key:
                self.duplicates += 1
                return
            self._last_key = key
            if self._image is not None:
                self.skipped += 1
            self._image = image_msg
            self._cond.notify()

    def _next(self):
        """보낼 영상 하나, 닫히면 None. 예정 시각까지 기다리는 동안 온 새 영상이 이긴다."""
        with self._cond:
            while not self._closed:
                if self._image is None:
                    self._cond.wait()
                    continue
                wait = self.pacer.wait_time(self._clock())
                if wait <= 0:
                    image, self._image = self._image, None
                    self.pacer.mark(self._clock())
                    return image
                self._cond.wait(wait)
            return None

    def _run(self):
        while True:
            image = self._next()
            if image is None:
                return
            try:
                jpeg = bytes(self._encoder.encode(image))
            except Exception as exc:  # noqa: B902 - 한 장이 실패해도 작업자는 계속
                self.failed += 1
                self._log(f'telemetry jpeg encode failed: {exc!r}')
                continue
            self.encoded += 1
            self.emit_times.append(self._clock())
            del self.emit_times[:-STATS_WINDOW]
            self._emit(image, jpeg)

    def fps(self):
        """Return fps over recent sends (0.0 with fewer than two)."""
        t = list(self.emit_times)
        return 0.0 if len(t) < 2 or t[-1] <= t[0] else (len(t) - 1) / (t[-1] - t[0])

    def close(self):
        with self._cond:
            self._closed = True
            self._cond.notify_all()
        self._thread.join(timeout=2.0)


def jpeg_problem(msg):
    """
    CompressedImage 를 그대로 넘겨도 되면 None, 아니면 버리는 이유.

    format 은 'jpeg' 또는 ROS 표준 'rgb8; jpeg compressed bgr8' 꼴 (D camera_image.is_jpeg_format 과
    같은 규칙). 바이트는 시작·끝 표시만 본다 (뒤에 붙은 0 채움은 무시). 그림을 풀어 보지 않는다.
    """
    fmt = str(msg.format).lower()
    if 'jpeg' not in fmt and 'jpg' not in fmt:
        return f'format {msg.format!r} is not jpeg'
    data = bytes(msg.data)
    if not data:
        return 'empty data'
    if not data.startswith(b'\xff\xd8\xff') or not data.rstrip(b'\x00').endswith(b'\xff\xd9'):
        return f'not a whole jpeg ({len(data)} bytes)'
    return None


class Passthrough:
    """compressed 모드의 '인코더': 받은 JPEG 바이트를 그대로 돌려준다 (다시 압축하지 않음)."""

    def encode(self, image_msg):
        return image_msg.data


def default_encoder():
    """raw 모드에서만 부른다. compressed 모드는 telemetry_image(cv2·numpy)를 들이지 않는다."""
    from robot_mission.telemetry_image import JpegEncoder
    return JpegEncoder(jpeg_quality=JPEG_QUALITY)


def compressed_from(image_msg, jpeg):
    from sensor_msgs.msg import CompressedImage
    out = CompressedImage()
    out.header = image_msg.header
    out.format = 'jpeg'
    out.data = bytes(jpeg)
    return out


def make_node(hub, encoder=None, stats_period=5.0, rate_hz=TARGET_FPS):
    """
    Build the rclpy node. 테스트에서는 hub·encoder를 바꿔 끼운다.

    encoder 는 raw 모드에서만 쓴다 (None 이면 default_encoder()). ROS 파라미터 camera_transport 가
    'raw'(기본)·'compressed' 가 아니면 ValueError.
    """
    from nav_msgs.msg import Odometry
    from project_robot_interfaces.msg import RobotStatus, TargetObservationArray
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import CompressedImage, Image
    from std_msgs.msg import UInt8

    observation_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                                 history=HistoryPolicy.KEEP_LAST, depth=10)
    camera_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                            history=HistoryPolicy.KEEP_LAST, depth=1)
    compressed_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                                history=HistoryPolicy.KEEP_LAST, depth=1)

    class TelemetryServer(Node):

        def __init__(self):
            super().__init__('c_telemetry_server')
            log = self.get_logger().info
            self.hub = hub
            self.camera_transport = self.declare_parameter('camera_transport', 'raw').value
            if self.camera_transport not in CAMERA_TRANSPORTS:
                super().destroy_node()
                raise ValueError(f"camera_transport={self.camera_transport!r}: "
                                 "'raw' 또는 'compressed'만 지원한다")
            compressed = self.camera_transport == 'compressed'
            self.rejected = 0                 # compressed 모드에서 JPEG 가 아니어서 버린 수
            if compressed:
                source = Passthrough()
            else:
                source = default_encoder() if encoder is None else encoder
            self.worker = FrameWorker(source, self._on_frame, rate_hz=rate_hz,
                                      log=self.get_logger().warning)
            # B 관측은 받은 그대로 전달한다 (C가 고치거나 줄이지 않음)
            self.create_subscription(TargetObservationArray, '/perception/observations',
                                     lambda m: self._send(wire.KIND_OBSERVATIONS, m),
                                     observation_qos)
            if compressed:
                self.create_subscription(CompressedImage, COMPRESSED_TOPIC,
                                         self._on_compressed, compressed_qos)
            else:
                self.create_subscription(Image, '/camera/image_raw', self.worker.submit,
                                         camera_qos)
            self.create_subscription(Odometry, '/odom',
                                     lambda m: self._send(wire.KIND_ODOM, m), 10)
            self.create_subscription(RobotStatus, '/robot/status',
                                     lambda m: self._send(wire.KIND_ROBOT_STATUS, m),
                                     observation_qos)
            self.create_subscription(UInt8, '/safety/stop_reason',
                                     lambda m: self._send(wire.KIND_STOP_REASON, m), 10)
            self._last = None
            self.create_timer(stats_period, self._stats)
            camera = ('압축 그대로 BEST_EFFORT depth 1' if compressed else 'RELIABLE depth 1')
            log(f'C telemetry 127.0.0.1:{hub.port} (r1, 접두어 없음, 카메라 {camera}, '
                f'영상 최대 {rate_hz:g} fps, 그리기 없음)')

        def _send(self, kind, msg):
            self.hub.publish(kind, serialize_message(msg))

        def _on_compressed(self, msg):
            problem = jpeg_problem(msg)
            if problem is None:
                self.worker.submit(msg)
                return
            self.rejected += 1
            self.get_logger().warning(f'telemetry compressed frame rejected: {problem}',
                                      throttle_duration_sec=5.0)

        def _on_frame(self, image_msg, jpeg):
            self._send(wire.KIND_IMAGE, compressed_from(image_msg, jpeg))

        def _stats(self):
            w, h = self.worker, self.hub
            now = (w.received, w.encoded, w.skipped, w.duplicates, w.failed, self.rejected,
                   dict(h.published), h.client_count())
            if now == self._last:
                return
            self._last = now
            published = {wire.KIND_NAMES[k]: v for k, v in h.published.items()}
            self.get_logger().info(
                f'telemetry frames rx={w.received} encoded={w.encoded} skipped={w.skipped} '
                f'duplicates={w.duplicates} failed={w.failed} rejected={self.rejected} '
                f'fps={w.fps():.1f} '
                f'resyncs={w.pacer.resyncs} too_large={h.too_large} '
                f'published={published} '
                f'clients={h.client_count()}')

        def destroy_node(self):
            self.worker.close()
            return super().destroy_node()

    return TelemetryServer()


def main(args=None):
    import rclpy
    from rclpy.executors import ExternalShutdownException

    port = wire.port_from_env(os.environ)
    rclpy.init(args=args)
    hub = node = None
    try:
        hub = TelemetryHub(port=port, log=lambda text: print(f'[telemetry] {text}', flush=True))
        node = make_node(hub)
        if node.camera_transport == 'compressed':
            # pi_monitor.launch.py 가 이 줄을 보고 D 화면을 띄운다 (ROS 로그 형식에 기대지 않음).
            # 포트를 잡고 압축 토픽 구독까지 만든 뒤에만 낸다. raw 모드에서는 내지 않는다.
            print(f'PI_TELEMETRY_READY {hub.port}', flush=True)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            if node is not None:
                node.destroy_node()
            if hub is not None:
                hub.close()
            rclpy.try_shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
