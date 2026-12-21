"""
C 관제 전달 서버 (telemetry_server). D가 A·B ROS 입력을 직접 구독하지 않고 C에서 받도록
한 곳에 모아 TCP로 넘긴다. C 임의, 다른 파트 미합의 (12-21 main 지시 공유 계약, 시험용).

구독 (D console_node와 같은 토픽·QoS, 로봇 1대 r1·접두어 없음)
  /perception/observations  TargetObservationArray  RELIABLE KEEP_LAST 10
  /camera/image_raw         sensor_msgs/Image       RELIABLE KEEP_LAST 1 (C 임의)
  /odom                     nav_msgs/Odometry       depth 10
  /robot/status             RobotStatus             RELIABLE KEEP_LAST 10
  /safety/stop_reason       std_msgs/UInt8          depth 10

내보내기: 127.0.0.1:C_TELEMETRY_PORT(기본 18766)의 TCP 손님마다 telemetry_wire 패킷.
  - B 관측은 Overlay.observe로도 넘기고, 원문을 종류 2로 그대로 보낸다.
  - 영상은 최신 1장만 남기는 그리기 작업자가 Overlay.render로 JPEG을 만들고,
    원래 영상 header를 그대로 쓴 CompressedImage(종류 1)로 보낸다.
  - 손님은 접속한 뒤 publish된 값만 받는다 (지난 값 재전송 없음).
  - 손님마다 종류별 최신 1개만 담아 둔다 (느린 손님은 덮어써서 버림). ROS 콜백은
    소켓을 기다리지 않는다. 손님이 끊기거나 보내기가 send_timeout을 넘으면 그 손님만 정리한다.
기존 C 임무 TCP(d_link)와 D의 비상 정지 직접 출력은 바꾸지 않는다.

실행: python3 -m robot_mission.telemetry_server --ros-args -p use_sim_time:=true
"""
import os
import select
import socket
import threading

from robot_mission import telemetry_wire as wire

MAX_CLIENTS = 4                 # C 임의
PEER_CHECK_SEC = 0.5           # C 임의: 보낼 것이 없을 때 끊김 확인 주기
SEND_TIMEOUT_SEC = 2.0          # C 임의: 한 패킷 보내기가 이보다 오래 막히면 그 손님을 끊음
PENDING_OBSERVATIONS = 32       # C 임의: 그리기 전 쌓아 둘 B 관측 수 (넘치면 오래된 것부터 버림)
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


class RenderWorker:
    """최신 영상 1장만 남기고 Overlay로 그린다. Overlay는 이 스레드에서만 쓴다."""

    def __init__(self, overlay, emit, log=None, pending_observations=PENDING_OBSERVATIONS):
        self._overlay = overlay
        self._emit = emit                     # emit(image_msg, jpeg_bytes, drawn_count)
        self._log = log or (lambda text: None)
        self._cond = threading.Condition()
        self._image = None
        self._observations = []
        self._pending_max = pending_observations
        self._closed = False
        self.received = 0
        self.skipped = 0                      # 그리기 전에 새 영상으로 덮인 수
        self.rendered = 0
        self.failed = 0
        self.drawn_total = 0
        self.last_drawn = 0
        self.observations_dropped = 0
        self._thread = threading.Thread(target=self._run, name='telemetry-render', daemon=True)
        self._thread.start()

    def observe(self, msg):
        with self._cond:
            self._observations.append(msg)
            if len(self._observations) > self._pending_max:
                del self._observations[0]
                self.observations_dropped += 1
            self._cond.notify()

    def submit(self, image_msg):
        with self._cond:
            self.received += 1
            if self._image is not None:
                self.skipped += 1
            self._image = image_msg
            self._cond.notify()

    def _run(self):
        while True:
            with self._cond:
                while self._image is None and not self._observations and not self._closed:
                    self._cond.wait()
                if self._closed:
                    return
                observations, self._observations = self._observations, []
                image, self._image = self._image, None
            try:
                for obs in observations:
                    self._overlay.observe(obs)
                if image is None:
                    continue
                jpeg, drawn = self._overlay.render(image)
            except Exception as exc:  # noqa: B902 - 그리기 하나가 실패해도 작업자는 계속
                self.failed += 1
                self._log(f'telemetry render failed: {exc!r}')
                continue
            self.rendered += 1
            self.last_drawn = int(drawn)
            self.drawn_total += int(drawn)
            self._emit(image, jpeg, int(drawn))

    def close(self):
        with self._cond:
            self._closed = True
            self._cond.notify_all()
        self._thread.join(timeout=2.0)


def compressed_from(image_msg, jpeg):
    from sensor_msgs.msg import CompressedImage
    out = CompressedImage()
    out.header = image_msg.header
    out.format = 'jpeg'
    out.data = bytes(jpeg)
    return out


def make_node(hub, overlay, stats_period=5.0):
    """rclpy 노드. 테스트에서는 hub·overlay를 바꿔 끼운다."""
    from nav_msgs.msg import Odometry
    from project_robot_interfaces.msg import RobotStatus, TargetObservationArray
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import Image
    from std_msgs.msg import UInt8

    observation_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                                 history=HistoryPolicy.KEEP_LAST, depth=10)
    camera_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                            history=HistoryPolicy.KEEP_LAST, depth=1)

    class TelemetryServer(Node):

        def __init__(self):
            super().__init__('c_telemetry_server')
            log = self.get_logger().info
            self.hub = hub
            self.worker = RenderWorker(overlay, self._on_rendered, log=self.get_logger().warning)
            self.create_subscription(TargetObservationArray, '/perception/observations',
                                     self._on_observations, observation_qos)
            self.create_subscription(Image, '/camera/image_raw', self.worker.submit, camera_qos)
            self.create_subscription(Odometry, '/odom',
                                     lambda m: self._send(wire.KIND_ODOM, m), 10)
            self.create_subscription(RobotStatus, '/robot/status',
                                     lambda m: self._send(wire.KIND_ROBOT_STATUS, m),
                                     observation_qos)
            self.create_subscription(UInt8, '/safety/stop_reason',
                                     lambda m: self._send(wire.KIND_STOP_REASON, m), 10)
            self._last = None
            self.create_timer(stats_period, self._stats)
            log(f'C telemetry 127.0.0.1:{hub.port} (r1, 접두어 없음, 카메라 RELIABLE depth 1)')

        def _send(self, kind, msg):
            self.hub.publish(kind, serialize_message(msg))

        def _on_observations(self, msg):
            self.worker.observe(msg)
            self._send(wire.KIND_OBSERVATIONS, msg)

        def _on_rendered(self, image_msg, jpeg, drawn):
            self._send(wire.KIND_IMAGE, compressed_from(image_msg, jpeg))

        def _stats(self):
            w, h = self.worker, self.hub
            now = (w.received, w.rendered, w.skipped, w.failed, w.drawn_total,
                   dict(h.published), h.client_count())
            if now == self._last:
                return
            self._last = now
            published = {wire.KIND_NAMES[k]: v for k, v in h.published.items()}
            self.get_logger().info(
                f'telemetry frames rx={w.received} rendered={w.rendered} skipped={w.skipped} '
                f'failed={w.failed} drawn_last={w.last_drawn} drawn_total={w.drawn_total} '
                f'obs_dropped={w.observations_dropped} too_large={h.too_large} '
                f'published={published} '
                f'clients={h.client_count()}')

        def destroy_node(self):
            self.worker.close()
            return super().destroy_node()

    return TelemetryServer()


def main(args=None):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from robot_mission.telemetry_overlay import Overlay

    port = wire.port_from_env(os.environ)
    rclpy.init(args=args)
    hub = node = None
    try:
        hub = TelemetryHub(port=port, log=lambda text: print(f'[telemetry] {text}', flush=True))
        node = make_node(hub, Overlay())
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
