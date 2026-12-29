"""
CTM2 관제 중계의 ROS 연결부. telemetry_server 가 C_TELEMETRY_VERSION=2 일 때만 install() 을 부른다.

C 임의, 다른 파트 미합의 (D-C4·D-C5 회신 초안 기준). 실물에서 확인하지 않았다.

구독 (접두어: 로봇이 r1 하나면 없음, r1·r2 면 가상 시험용 /r1 /r2)
  종류 1  {접두어}/camera/image_raw[/compressed]  카메라 (node.camera_transport, 기존 QoS·압축)
  종류 2  {접두어}/perception/observations        B 관측
  종류 3  {접두어}/odom
  종류 4  {접두어}/robot/status
  종류 5  {접두어}/safety/stop_reason
  종류 6  /map                                    RELIABLE·TRANSIENT_LOCAL·깊이 1
  종류 7  /cctv/image_raw/compressed              BEST_EFFORT 깊이 1, JPEG 그대로, 최대 15 fps
  종류 8  /perception/cctv/observations
발행
  종류 9 (관제 → 중계)  {접두어}/safety/estop (std_msgs/Bool)

비상 정지는 받은 값을 그대로, 받을 때마다 낸다. 시작·종료·연결 끊김에 스스로 내지 않고, 반복하거나
풀지도 않는다. hub 의 손님 읽기 스레드에서 바로 낸다(타이머로 미루지 않음).
"""
import threading

from nav_msgs.msg import OccupancyGrid, Odometry
from project_robot_interfaces.msg import RobotStatus, TargetObservationArray
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import serialize_message
from robot_mission import telemetry_server as server
from robot_mission import telemetry_wire as wire
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Bool, UInt8

ROBOT_NUMBERS = {'r1': 1, 'r2': 2}      # 패킷 머리의 robot 값. 0 은 공통
CCTV_TOPIC = '/cctv/image_raw/compressed'
CCTV_OBSERVATIONS_TOPIC = '/perception/cctv/observations'
MAP_TOPIC = '/map'


def prefixes(robots):
    """로봇 ID 목록의 토픽 접두어. ('r1',) 또는 ('r1', 'r2') 만 받는다."""
    robots = tuple(robots)
    if robots == ('r1',):
        return {'r1': ''}
    if robots == ('r1', 'r2'):
        return {'r1': '/r1', 'r2': '/r2'}
    raise ValueError(f'telemetry robots={robots!r}: only r1, or r1,r2 (virtual)')


class Binding:
    """install() 이 만든 구독·발행·영상 작업자."""

    def __init__(self, node, hub, *, encoder=None, rate_hz=None):
        # make_node 가 node 에 둔 값(encoder, rate_hz)을 쓴다. 인자는 시험용.
        if encoder is None:
            encoder = getattr(node, 'encoder', None)
        if rate_hz is None:
            rate_hz = getattr(node, 'rate_hz', server.TARGET_FPS)
        names = prefixes(hub.robots)
        transport = getattr(node, 'camera_transport', 'raw')
        if transport not in server.CAMERA_TRANSPORTS:
            raise ValueError(f"camera_transport={transport!r}: 'raw' or 'compressed'")
        self.node, self.hub = node, hub
        self.workers = {}       # 'r1'·'r2'·'cctv' → FrameWorker (서로의 최신 영상을 덮지 않게 따로)
        self.rejected = 0       # JPEG 가 아니어서 버린 압축 영상 수
        self._lock = threading.Lock()
        self._closed = False
        self._last_estop = {}   # 로봇별 마지막으로 낸 값 (바뀔 때만 로그)

        reliable = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                              history=HistoryPolicy.KEEP_LAST, depth=10)
        raw_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST, depth=1)
        compressed_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                                    history=HistoryPolicy.KEEP_LAST, depth=1)
        map_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=1)

        self.estop_pubs = {rid: node.create_publisher(Bool, prefix + '/safety/estop', 10)
                           for rid, prefix in names.items()}
        for rid, prefix in names.items():
            robot = ROBOT_NUMBERS[rid]
            worker = self._worker(rid, wire.KIND_IMAGE, robot, transport == 'compressed',
                                  encoder, rate_hz)
            if transport == 'compressed':
                node.create_subscription(CompressedImage, prefix + server.COMPRESSED_TOPIC,
                                         self._checked(worker), compressed_qos)
            else:
                node.create_subscription(Image, prefix + '/camera/image_raw', worker.submit,
                                         raw_qos)
            for msg_type, topic, kind, qos in (
                    (TargetObservationArray, '/perception/observations',
                     wire.KIND_OBSERVATIONS, reliable),
                    (Odometry, '/odom', wire.KIND_ODOM, 10),
                    (RobotStatus, '/robot/status', wire.KIND_ROBOT_STATUS, reliable),
                    (UInt8, '/safety/stop_reason', wire.KIND_STOP_REASON, 10)):
                node.create_subscription(msg_type, prefix + topic,
                                         self._forward(kind, robot), qos)

        node.create_subscription(OccupancyGrid, MAP_TOPIC, self._forward(wire.KIND_MAP, 0),
                                 map_qos)
        cctv = self._worker('cctv', wire.KIND_CCTV_IMAGE, 0, True, None, rate_hz)
        node.create_subscription(CompressedImage, CCTV_TOPIC, self._checked(cctv),
                                 compressed_qos)
        node.create_subscription(TargetObservationArray, CCTV_OBSERVATIONS_TOPIC,
                                 self._forward(wire.KIND_CCTV_OBSERVATIONS, 0), reliable)
        hub.on_estop = self.on_estop

    def _send(self, kind, robot, msg):
        if not self.hub.publish(kind, serialize_message(msg), robot=robot):
            self.node.get_logger().warning(
                f'telemetry kind={kind} robot={robot} not sent (too large)',
                throttle_duration_sec=5.0)

    def _forward(self, kind, robot):
        return lambda msg: self._send(kind, robot, msg)

    def _worker(self, name, kind, robot, compressed, encoder, rate_hz):
        if compressed:
            source = server.Passthrough()
        else:
            source = server.default_encoder() if encoder is None else encoder
        worker = server.FrameWorker(
            source,
            lambda image, jpeg: self._send(kind, robot, server.compressed_from(image, jpeg)),
            rate_hz=rate_hz, log=self.node.get_logger().warning)
        self.workers[name] = worker
        return worker

    def _checked(self, worker):
        def submit(msg):
            problem = server.jpeg_problem(msg)
            if problem is None:
                worker.submit(msg)
                return
            self.rejected += 1
            if hasattr(self.node, 'rejected'):
                self.node.rejected += 1          # telemetry_server 의 통계
            self.node.get_logger().warning(f'telemetry compressed frame rejected: {problem}',
                                           throttle_duration_sec=5.0)
        return submit

    def on_estop(self, on, target):
        """관제의 정지 요청. target '' 는 설정된 모든 로봇, 모르는 대상은 내지 않는다."""
        with self._lock:
            if self._closed:
                return
            log = self.node.get_logger()
            if target and target not in self.estop_pubs:
                log.error(f'telemetry estop ignored: unknown target {target!r} (on={on})')
                return
            msg = Bool()
            msg.data = bool(on)
            for rid in ([target] if target else list(self.estop_pubs)):
                try:
                    self.estop_pubs[rid].publish(msg)
                    if self._last_estop.get(rid) != msg.data:   # 해제도 빠짐없이 남긴다
                        self._last_estop[rid] = msg.data
                        log.warning(f'telemetry estop {rid} -> {msg.data}')
                except Exception as exc:  # noqa: B902 - 한 로봇이 실패해도 나머지에는 낸다
                    log.error(f'telemetry estop publish failed for {rid}: {exc!r}')

    def close(self):
        """정지 콜백을 떼고 영상 작업자를 끝낸다. 여러 번 불러도 된다. node 를 없애기 전에 부른다."""
        with self._lock:
            if self._closed:
                return
            self._closed = True
            self.hub.on_estop = None
        for worker in self.workers.values():
            worker.close()


def install(node, hub, *, encoder=None, rate_hz=None):
    """CTM2 의 ROS 구독 전체와 정지 발행을 node 에 만들고 hub.on_estop 을 잇는다."""
    return Binding(node, hub, encoder=encoder, rate_hz=rate_hz)
