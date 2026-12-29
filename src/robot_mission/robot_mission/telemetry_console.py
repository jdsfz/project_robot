"""
D 관제 어댑터: D ConsoleNode를 그대로 쓰되 A·B 입력 5개를 C 텔레메트리 TCP로 받는다 (C 소유).

C 임의, 다른 파트 미합의 — 통합 시연용으로 C가 정한 잠정 구성이다. D 패키지(robot_console)는
고치지 않고 상속만 한다. D 화면·웹 API·C 임무 TCP(mission_link=tcp)·비상 정지 직접 발행은 D 코드
그대로다.

무엇을 바꾸나
  - ConsoleNode가 만들려는 구독 중 아래 5개는 만들지 않고 콜백만 잡아 둔다. 그 밖의 A·B 영상·상태
    타입 구독(접두어가 붙은 토픽, raw 카메라 등)은 시작을 거부한다. /clock(use_sim_time) 같은 다른
    구독은 그대로 둔다.
        종류 1  /camera/image_raw/compressed  sensor_msgs/CompressedImage  (C가 압축만 한 JPEG, 라벨·박스 없음)
        종류 2  /perception/observations       TargetObservationArray (생략 없음)
        종류 3  /odom                          nav_msgs/Odometry
        종류 4  /robot/status                  RobotStatus
        종류 5  /safety/stop_reason            std_msgs/UInt8
  - 예외 하나: D 설정 cctv_topic을 준 때만 고정 CCTV를 D가 직접 구독한다 (D-C3 #7). D의 CCTV
    콜백·cctv_transport 타입이고, 이름을 푼(remap 포함) 토픽이 /cctv/ 아래일 때만이다. 로봇
    카메라나 다른 A·B 토픽을 이 길로 받을 수는 없다. 기본(빈 값)은 구독하지 않는다.
  - 잡아 둔 콜백(D의 on_compressed('r1', …), on_odom 등)은 C 텔레메트리 TCP에서 받은 메시지로 부른다.
    연결이 끊기면 직접 구독으로 우회하지 않는다. D의 입력 기한이 지나 화면에 단절로 보인다.
  - on_observations는 D summarize_observations 결과에 대상별 observation_id와
    bbox {x, y, width, height}를 더한다.
  - state()에 최상위 키 telemetry {source: 'c_tcp', connected, …, cctv_direct}를 더한다 (검증용).
    cctv_direct는 직접 구독하는 CCTV 토픽, 없으면 ''.
  - 라벨·박스는 C가 영상에 그리지 않는다. D 화면이 종류 2(B 관측 원문)로 표시한다.
  - D #75(5601a73)의 /map 지도 표시는 C 텔레메트리가 다루지 않는다 (D 직접 구독 그대로, 손대지 않음).
  - D #137(1980b2e)의 로봇별 비상 정지도 손대지 않는다. 로봇이 r1 하나라 대상 없음(전체)과 'r1'이 같은
    /safety/estop 하나로 나가고, 다른 대상은 D가 거부한다 (TELEMETRY.md 「비상 정지 경로」).

전송 형식 (telemetry_wire.py, C 공용): 머리 struct '!4sBI' = magic b'CTM1', 종류(1~5), 길이
(1..4194304), 그 뒤 rclpy 직렬화 CDR. 수신은 telemetry_wire.recv_packet(sock) → (kind, payload),
EOFError·ValueError·OSError를 낸다.

CTM2 (C_TELEMETRY_VERSION=2를 준 때만, D-C4·D-C5. 기본은 위 CTM1 그대로). 로봇은 여전히 r1 하나다.
  - 지도(/map), CCTV 압축 영상(/cctv/image_raw/compressed), CCTV 인식 결과
    (/perception/cctv/observations)도 중계로만 받는다. CCTV 둘은 D 설정(cctv_topic·
    cctv_transport=compressed, cctv_observations_topic)에 위 이름을 준 때만 화면에 넘기고, 다른 이름은
    시작을 거부한다. 위의 「CCTV 직접 구독」 예외는 이 판에 없다.
  - 비상 정지는 ROS로 내지 않고 같은 TCP의 반대 방향으로 보낸다 (늘 대상 'r1').
    보낼 수 없으면 켬·해제 요청을 503으로 거부하고 D의 켬 상태를 바꾸지 않는다. 이미 켠 상태의
    1 s 반복은 다시 연결되면 이어진다. 정지했는지는 전처럼 A 정지 사유(종류 5)로만 판정한다.
  - 연결은 첫 패킷의 CTM2 표식을 받은 뒤에 connected가 된다. heartbeat(종류 0)는 D에 넘기지 않는다. 3 s 동안
    한 바이트도 오지 않으면 끊고 다시 붙는다.
  - 지도 발행자 수는 이쪽 ROS에서 셀 수 없으므로 None(모름)으로 둔다.

실행
  C_TELEMETRY_PORT=18766 python3 -m robot_mission.telemetry_console --ros-args \
      --params-file <console.yaml> -p use_sim_time:=true -p camera_transport:=compressed \
      -p mission_link:=tcp -p mission_tcp_port:=<C 포트> -p http_port:=<포트>
  C_TELEMETRY_PORT 기본 18766, 주소는 127.0.0.1 고정. 로봇은 r1 하나, 접두어 없음만 받는다.
"""

import os
import select
import signal
import socket
import struct
import sys
import threading
import time

from nav_msgs.msg import OccupancyGrid, Odometry
from project_robot_interfaces.msg import RobotStatus, TargetObservationArray
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.serialization import deserialize_message
from robot_console.console_node import ConsoleNode, summarize_observations
from robot_mission import telemetry_wire as wire
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Bool, UInt8

HOST = wire.BIND_HOST           # 127.0.0.1
PORT_ENV = wire.PORT_ENV        # C_TELEMETRY_PORT
DEFAULT_PORT = wire.DEFAULT_PORT   # 18766, C 임의, 다른 파트 미합의

KIND_IMAGE = wire.KIND_IMAGE
KIND_OBSERVATIONS = wire.KIND_OBSERVATIONS
KIND_ODOM = wire.KIND_ODOM
KIND_STATUS = wire.KIND_ROBOT_STATUS
KIND_STOP_REASON = wire.KIND_STOP_REASON
KIND_TYPES = {
    KIND_IMAGE: CompressedImage,
    KIND_OBSERVATIONS: TargetObservationArray,
    KIND_ODOM: Odometry,
    KIND_STATUS: RobotStatus,
    KIND_STOP_REASON: UInt8,
}
KIND_NAMES = {
    KIND_IMAGE: 'camera',
    KIND_OBSERVATIONS: 'observations',
    KIND_ODOM: 'odom',
    KIND_STATUS: 'robot_status',
    KIND_STOP_REASON: 'stop_reason',
}
# (타입, 토픽) → 종류. 로봇 r1, 접두어 없음일 때 D가 만드는 토픽 그대로.
CAPTURE = {
    (CompressedImage, '/camera/image_raw/compressed'): KIND_IMAGE,
    (TargetObservationArray, '/perception/observations'): KIND_OBSERVATIONS,
    (Odometry, '/odom'): KIND_ODOM,
    (RobotStatus, '/robot/status'): KIND_STATUS,
    (UInt8, '/safety/stop_reason'): KIND_STOP_REASON,
}
# 이 타입의 구독은 위 5개 말고는 만들지 않는다 (D가 A·B에 직접 붙지 않게).
GUARDED_TYPES = {Image, CompressedImage, TargetObservationArray, Odometry, RobotStatus, UInt8}

# ---- CTM2 (C_TELEMETRY_VERSION=2) ----
KIND_TYPES_V2 = {**KIND_TYPES, wire.KIND_MAP: OccupancyGrid,
                 wire.KIND_CCTV_IMAGE: CompressedImage,
                 wire.KIND_CCTV_OBSERVATIONS: TargetObservationArray}
KIND_NAMES_V2 = {wire.KIND_HEARTBEAT: 'heartbeat', **KIND_NAMES, wire.KIND_MAP: 'map',
                 wire.KIND_CCTV_IMAGE: 'cctv',
                 wire.KIND_CCTV_OBSERVATIONS: 'cctv_observations'}
MAP_TOPIC = '/map'
CCTV_TOPIC = '/cctv/image_raw/compressed'
CCTV_OBSERVATIONS_TOPIC = '/perception/cctv/observations'
CAPTURE_V2 = {**CAPTURE, (OccupancyGrid, MAP_TOPIC): wire.KIND_MAP,
              (CompressedImage, CCTV_TOPIC): wire.KIND_CCTV_IMAGE,
              (TargetObservationArray, CCTV_OBSERVATIONS_TOPIC): wire.KIND_CCTV_OBSERVATIONS}
REQUIRED_KINDS_V2 = set(KIND_NAMES) | {wire.KIND_MAP}      # CCTV 둘은 D 설정을 준 때만
ESTOP_TOPIC = '/safety/estop'
SILENCE_SEC = 3.0          # D-C4 #3·#4 잠정값

# D가 직접 구독해도 되는 CCTV 토픽의 앞부분. C 임의, 다른 파트 미합의
CCTV_PREFIX = '/cctv/'

ROBOT_ID = 'r1'
RECONNECT_SEC = 0.5        # C 임의, 다른 파트 미합의
MAX_RECONNECT_SEC = 2.0    # C 임의, 다른 파트 미합의
CONNECT_TIMEOUT_SEC = 1.0  # C 임의, 다른 파트 미합의


def telemetry_port(environ=None):
    """C_TELEMETRY_PORT (없거나 비면 18766). 1..65535 정수가 아니면 ValueError (wire와 같은 규칙)."""
    return wire.port_from_env(os.environ if environ is None else environ)


def observations_value(msg):
    """D summarize_observations에 대상별 observation_id와 bbox를 더한다 (순서는 msg와 같음)."""
    value = summarize_observations(msg)
    for item, o in zip(value['observations'], msg.observations):
        item['observation_id'] = o.observation_id
        item['bbox'] = {'x': int(o.bbox.x_offset), 'y': int(o.bbox.y_offset),
                        'width': int(o.bbox.width), 'height': int(o.bbox.height)}
    return value


class _Skipped:
    """만들지 않은 구독 자리 (D가 camera_subs에 넣어 두는 값)."""

    def __init__(self, topic, kind):
        self.topic_name = topic
        self.kind = kind

    def destroy(self):
        pass


class TelemetryReceiver:
    """
    C 텔레메트리 TCP 클라이언트. 끊기면 다시 붙는다 (간격 RECONNECT_SEC부터 MAX_RECONNECT_SEC까지).

    on_packet(kind, payload)는 수신 스레드에서 불린다. 거기서 난 예외는 그 패킷만 버린다
    (틀 단위 형식은 유지되므로 연결은 그대로). recv가 ValueError(틀 깨짐)·EOFError·OSError를 내면
    연결을 닫고 다시 붙는다.

    version=2: recv는 (kind, payload, robot)을 주고 on_packet도 셋을 받는다. heartbeat는 세기만 한다.
    silence_sec 동안 한 바이트도 없으면 끊는다. 첫 패킷의 표식이 와야 connected다 (멈춘 서버도
    TCP 접속은 되므로). send_estop으로 비상 정지를 보낼 수 있다.
    """

    def __init__(self, host, port, on_packet, recv, log=None,
                 reconnect_sec=RECONNECT_SEC, max_reconnect_sec=MAX_RECONNECT_SEC,
                 connect_timeout=CONNECT_TIMEOUT_SEC, version=1, silence_sec=SILENCE_SEC):
        self.host, self.port = host, port
        self._on_packet = on_packet
        self._recv = recv
        self._log = log or (lambda level, text: None)
        self._reconnect = reconnect_sec
        self._max_reconnect = max_reconnect_sec
        self._connect_timeout = connect_timeout
        self.version = version
        self._names = KIND_NAMES if version == 1 else KIND_NAMES_V2
        self._silence = None if version == 1 else silence_sec
        self.estop_sent = 0
        self.estop_failed = 0
        self._reason_connect = None     # 정지 사유(종류 5)를 마지막으로 처리한 연결의 번호 (connects)
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._sock = None
        self._thread = threading.Thread(target=self._run, name='c_telemetry', daemon=True)
        self.connected = False
        self.connects = 0
        self.disconnects = 0
        self.packets = {name: 0 for name in self._names.values()}
        self.dropped = 0          # 종류를 모르거나 처리 중 예외로 버린 패킷
        self.last_error = None
        self.last_rx_mono = None
        self.last_rx_wall = None

    def start(self):
        self._thread.start()

    def alive(self):
        return self._thread.is_alive()

    def close(self, timeout=2.0):
        """멈추고 기다린다. timeout 안에 끝났으면 True."""
        self._stop.set()
        with self._lock:
            sock = self._sock
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        if self._thread.ident is not None:
            self._thread.join(timeout)
        return not self._thread.is_alive()

    def view(self):
        with self._lock:
            age = (None if self.last_rx_mono is None
                   else round(time.monotonic() - self.last_rx_mono, 3))
            view = {
                'source': 'c_tcp', 'version': self.version, 'connected': self.connected,
                'host': self.host, 'port': self.port,
                'connects': self.connects, 'disconnects': self.disconnects,
                'packets': dict(self.packets), 'dropped': self.dropped,
                'last_rx_wall': self.last_rx_wall, 'last_rx_age_s': age,
                'last_error': self.last_error,
            }
            if self.version == 2:
                view.update(estop_sent=self.estop_sent, estop_failed=self.estop_failed,
                            stop_reason_current=(self.connected
                                                 and self._reason_connect == self.connects))
            return view

    def send_estop(self, on, target=ROBOT_ID):
        """
        비상 정지 값 하나를 보낸다 (CTM2). 소켓에 다 넘겼으면 True, 보낼 수 없으면 False. 막히지 않는다.

        True는 보냈다는 뜻일 뿐 로봇이 받았다는 뜻이 아니다. 실패한 값은 쌓아 두지 않는다.
        """
        packet = wire.encode_estop(on, target)
        with self._lock:
            sock = self._sock
            sent = 0
            if self.version == 2 and sock is not None and self.connected:
                try:
                    if select.select([], [sock], [], 0)[1]:
                        sent = sock.send(packet)
                        if sent != len(packet):      # 틀이 깨졌으므로 이 연결은 더 쓸 수 없다
                            sock.shutdown(socket.SHUT_RDWR)
                except (OSError, ValueError):
                    sent = 0
            ok = sent == len(packet)
            if ok:
                self.estop_sent += 1
            else:
                self.estop_failed += 1
        return ok

    def _set_error(self, text):
        with self._lock:
            changed = text != self.last_error
            self.last_error = text
        return changed

    def _run(self):
        delay = self._reconnect
        while not self._stop.is_set():
            try:
                sock = socket.create_connection((self.host, self.port), self._connect_timeout)
            except OSError as e:
                if self._set_error(f'연결 실패: {e}'):
                    self._log('warning', f'C 텔레메트리 {self.host}:{self.port} 연결 실패: {e}')
                self._stop.wait(delay)
                delay = min(delay * 2, self._max_reconnect)
                continue
            sock.settimeout(self._silence)      # CTM1은 None
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
            with self._lock:
                self._sock = sock
                self.connected = self.version == 1     # CTM2는 첫 표식이 온 뒤
                self.connects += 1
                self.last_error = None
            self._log('info', f'C 텔레메트리 {self.host}:{self.port} 연결됨')
            delay = self._reconnect
            reason = self._serve(sock)
            with self._lock:
                self._sock = None
                self.connected = False
                self.disconnects += 1
                self.last_error = reason
            try:
                sock.close()
            except OSError:
                pass
            if not self._stop.is_set():
                self._log('warning', f'C 텔레메트리 연결 끊김: {reason} — 다시 연결합니다 '
                                     f'(직접 구독으로 우회하지 않음)')
                self._stop.wait(delay)

    def _serve(self, sock):
        """연결 하나에서 패킷을 읽는다. 끝난 이유 문자열을 돌려준다."""
        while not self._stop.is_set():
            try:
                # 첫 패킷이 큰 지도여도 다 받을 때까지 비상 정지를 막지 않게 표식만 먼저 본다
                if not self.connected and sock.recv(4, socket.MSG_PEEK) == wire.MAGIC_V2:
                    with self._lock:
                        self.connected = True
                kind, payload, *robot = self._recv(sock)
            except socket.timeout:
                # 이 PC에서 아직 못 내보낸 정지·해제를 버리고 끊는다. 이미 SSH 터널이나 상대 쪽으로
                # 넘어간 값은 되돌릴 수 없다: 옛 해제가 늦게, 새 연결의 켬보다 뒤에 적용될 수도 있다
                # (켠 동안의 1 s 반복이 다시 켠다).
                try:
                    sock.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack('ii', 1, 0))
                except OSError:
                    pass
                return f'{self._silence:g} s 동안 받은 것 없음 (중계 멈춤 또는 망 끊김)'
            except EOFError:
                return '상대가 연결을 닫음'
            except ValueError as e:
                return f'형식 오류: {e}'
            except OSError as e:
                return f'소켓 오류: {e}'
            now, wall = time.monotonic(), time.time()
            name = self._names.get(kind)
            if not self.connected:
                with self._lock:
                    self.connected = True
            try:
                if name is None:
                    raise ValueError(f'모르는 종류 {kind}')
                if kind != wire.KIND_HEARTBEAT:
                    self._on_packet(kind, payload, *robot)
            except Exception as e:   # noqa: BLE001 — 패킷 하나만 버리고 계속 받는다
                with self._lock:
                    self.dropped += 1
                if self._set_error(f'패킷 버림 (종류 {kind}): {e}'):
                    self._log('warning', f'C 텔레메트리 패킷 버림 (종류 {kind}): {e}')
                continue
            with self._lock:
                self.packets[name] += 1
                if kind == KIND_STOP_REASON:    # D에 값을 넘긴 뒤에만 표시한다
                    self._reason_connect = self.connects
                self.last_rx_mono, self.last_rx_wall = now, wall
        return '정지'


class _EstopPublisher:
    """CTM2: D의 비상 정지 발행자 자리. ROS로 내지 않고 중계로 보낸다. 실패해도 예외를 내지 않는다."""

    def __init__(self, node, topic):
        self.topic_name = topic
        self._node = node

    def publish(self, msg):
        tm = self._node.telemetry
        ok = tm is not None and tm.send_estop(bool(msg.data))
        self._node._tm_estop.ok = ok        # 스레드별: 웹 요청과 1 s 반복이 섞이지 않게


class TelemetryConsoleNode(ConsoleNode):
    """D ConsoleNode + C 텔레메트리 입력. 시작 조건이 맞지 않으면 ValueError로 시작을 거부한다."""

    # Node.__init__ 안에서(이 클래스 __init__ 본문보다 먼저) 불리는 구독도 있어 클래스 기본값을 둔다.
    _tm_handlers = None
    _tm_cctv = ''            # 직접 구독하는 CCTV 토픽 (푼 이름)
    telemetry = None
    _tm_version = 1

    def __init__(self, port=None, recv=None, start=True, version=None):
        """version을 주지 않으면 C_TELEMETRY_VERSION (기본 1)."""
        self._tm_version = wire.version_from_env(os.environ) if version is None else version
        if self._tm_version not in (1, 2):
            raise ValueError(f'텔레메트리 판은 1 또는 2여야 합니다: {version!r}')
        if self._tm_version == 2 and wire.robots_from_env(os.environ) != (ROBOT_ID,):
            raise ValueError(f'이 어댑터는 로봇 {ROBOT_ID} 하나만 받습니다 ({wire.ROBOTS_ENV}='
                             f'{os.environ.get(wire.ROBOTS_ENV)!r})')
        if recv is None:
            recv = wire.recv_packet if self._tm_version == 1 else wire.recv_v2
        self._tm_estop = threading.local()
        self._tm_handlers = {}
        self._tm_checked = False
        self._tm_closed = False
        try:
            super().__init__()
        except Exception:
            # 설정 거부는 웹·C 연결을 띄우기 전(첫 입력 구독)에 난다. 노드 핸들만 정리한다.
            try:
                self.destroy_node()
            except Exception:   # noqa: BLE001 — Node 초기화 자체가 실패한 경우
                pass
            raise
        required = KIND_NAMES if self._tm_version == 1 else REQUIRED_KINDS_V2
        missing = sorted(KIND_NAMES_V2[k] for k in required if k not in self._tm_handlers)
        if missing:
            # D 버전이 달라 입력을 다 잡지 못했다. 이미 띄운 웹·C 연결을 닫고 거부한다.
            self._stop_console(1.0)
            self.destroy_node()
            raise ValueError(f'D 입력 {missing}을 잡지 못했습니다 (지원 D: bfcadb3, ea62ab8, 5601a73)')
        self.telemetry = TelemetryReceiver(
            HOST, telemetry_port() if port is None else port, self._on_packet, recv,
            log=self._log, version=self._tm_version)
        if start:
            self.telemetry.start()
        if self._tm_version == 2:
            self.get_logger().info(
                f'C 텔레메트리 입력 CTM2 {HOST}:{self.telemetry.port} (A·B·지도·CCTV 직접 구독 없음, '
                f'비상 정지는 중계로 보냄)')
            return
        self.get_logger().info(
            f'C 텔레메트리 입력 {HOST}:{self.telemetry.port} (A·B 직접 구독 '
            f'{"CCTV " + self._tm_cctv + "만" if self._tm_cctv else "없음"}, '
            f'비상 정지는 D 직접 발행 유지)')

    def _log(self, level, text):
        log = self.get_logger()
        if level == 'warning':
            log.warning(text)
        elif level == 'error':
            log.error(text)
        else:
            log.info(text)

    def _tm_check(self):
        """ConsoleNode가 첫 입력 구독을 만들 때(웹·C 연결 시작 전) 설정을 검사한다."""
        if self._tm_checked:
            return
        problems = []
        if self.camera_transport != 'compressed':
            problems.append(f'camera_transport={self.camera_transport!r} (compressed여야 함)')
        if getattr(self.link, 'source', None) != 'tcp':
            problems.append(f'mission_link={getattr(self.link, "source", None)!r} (tcp여야 함)')
        robots = [(r.robot_id, r.prefix) for r in self.robots]
        if robots != [(ROBOT_ID, '')]:
            problems.append(f'로봇 {robots} (r1 하나, 접두어 없음이어야 함)')
        topic = getattr(self, 'cctv_topic', '')     # CCTV가 없는 옛 D면 ''
        if self._tm_version == 2:
            transport = getattr(self, 'cctv_transport', '')
            observations = getattr(self, 'cctv_observations_topic', '')
            map_topic = getattr(self, 'map_topic', MAP_TOPIC)
            if topic and (topic != CCTV_TOPIC or transport != 'compressed'):
                problems.append(f'cctv_topic={topic!r}, cctv_transport={transport!r} '
                                f'({CCTV_TOPIC}, compressed여야 함)')
            if observations and observations != CCTV_OBSERVATIONS_TOPIC:
                problems.append(f'cctv_observations_topic={observations!r} '
                                f'({CCTV_OBSERVATIONS_TOPIC}여야 함)')
            if map_topic != MAP_TOPIC:
                problems.append(f'map_topic={map_topic!r} ({MAP_TOPIC}여야 함)')
        elif topic and not self._tm_cctv_name(topic):
            problems.append(f'cctv_topic={topic!r} ({CCTV_PREFIX} 아래여야 함)')
        if problems:
            text = 'C 텔레메트리 어댑터 시작 거부: ' + '; '.join(problems)
            self.get_logger().error(text)
            raise ValueError(text)
        self._tm_checked = True

    def _tm_cctv_name(self, topic):
        """이름을 푼 CCTV 토픽. 허용 범위 밖이거나 이름이 잘못되면 ''."""
        try:
            name = self.resolve_topic_name(topic)
        except Exception:   # noqa: BLE001 — rclpy 이름 오류 종류와 관계없이 거부
            return ''
        return name if name.startswith(CCTV_PREFIX) else ''

    def _tm_is_cctv(self, msg_type, topic, callback):
        """D 설정에 적은 CCTV를 D의 CCTV 콜백으로 구독하려는 것인지."""
        want = getattr(self, 'cctv_topic', '')
        if not want or topic != want:
            return False
        kind, name = ((CompressedImage, 'on_cctv_compressed')
                      if self.cctv_transport == 'compressed' else (Image, 'on_cctv_image'))
        return msg_type is kind and callback == getattr(self, name, None)

    def create_subscription(self, msg_type, topic, callback, qos_profile, **kwargs):
        v2 = self._tm_version == 2
        guarded = GUARDED_TYPES | {OccupancyGrid} if v2 else GUARDED_TYPES
        if self._tm_handlers is None or msg_type not in guarded:
            return super().create_subscription(msg_type, topic, callback, qos_profile, **kwargs)
        self._tm_check()
        kind = (CAPTURE_V2 if v2 else CAPTURE).get((msg_type, topic))
        if kind is None and not v2 and self._tm_is_cctv(msg_type, topic, callback):
            self._tm_cctv = self._tm_cctv_name(topic)
            return super().create_subscription(msg_type, topic, callback, qos_profile, **kwargs)
        if kind is None:
            text = f'A·B 직접 구독은 만들지 않습니다: {topic} ({msg_type.__name__})'
            self.get_logger().error(text)
            raise ValueError(text)
        if kind in self._tm_handlers:
            raise ValueError(f'같은 입력을 두 번 구독하려 함: {topic}')
        self._tm_handlers[kind] = callback
        return _Skipped(topic, kind)

    def create_publisher(self, msg_type, topic, qos_profile, **kwargs):
        if self._tm_version != 2 or msg_type is not Bool:
            return super().create_publisher(msg_type, topic, qos_profile, **kwargs)
        if topic != ESTOP_TOPIC:
            raise ValueError(f'CTM2에서 직접 내지 않는 토픽입니다: {topic}')
        return _EstopPublisher(self, topic)

    def destroy_subscription(self, subscription):
        if isinstance(subscription, _Skipped):
            return True
        return super().destroy_subscription(subscription)

    def _map_publishers_tick(self):
        if self._tm_version == 2:
            self.map_publishers = None      # 지도 발행자는 중계 건너편에 있어 셀 수 없다
        else:
            super()._map_publishers_tick()

    def set_estop(self, on, operator, t_recv=None, robot=None):
        """CTM2에서 보내지 못한 요청은 HttpError 503으로 알린다. CTM1은 D 그대로."""
        if self._tm_version != 2:
            return super().set_estop(on, operator, t_recv, robot=robot)
        from robot_console.web_api import HttpError
        self.estop.check_target(robot)
        if self.telemetry is None or not self.telemetry.connected:
            raise HttpError(503, '정지 요청을 보낼 수 없음(중계 끊김): 켬·해제 모두 보내지 않았습니다. '
                                 '현장 정지 수단을 쓰세요')
        self._tm_estop.ok = None
        result = super().set_estop(on, operator, t_recv, robot=robot)
        if self._tm_estop.ok is not True:
            raise HttpError(503, '정지 요청을 보내지 못함(중계 끊김): '
                                 + ('다시 연결되면 켬을 이어서 보냅니다. 현장 정지 수단을 쓰세요' if on
                                    else '로봇은 정지 상태로 남아 있을 수 있습니다. 해제를 다시 누르세요'))
        return result

    def _on_packet(self, kind, payload, robot=None):
        """수신 스레드에서: 역직렬화해서 D가 등록하려던 콜백을 부른다."""
        if robot is not None:
            if kind in KIND_TYPES and robot != wire.ROBOT_CODES[ROBOT_ID]:
                raise ValueError(f'{ROBOT_ID}이 아닌 로봇 {robot}의 값')
            if kind not in self._tm_handlers and kind not in REQUIRED_KINDS_V2:
                return                      # D 설정에서 끈 CCTV
        msg = deserialize_message(payload, KIND_TYPES_V2[kind])
        self._tm_handlers[kind](msg)

    def on_observations(self, msg):
        self._received(None, 'observations', observations_value(msg))

    def on_cctv_observations(self, msg):
        self._received(None, 'cctv_observations', observations_value(msg))

    def _tm_view(self):
        return (self.telemetry.view() if self.telemetry is not None
                else {'source': 'c_tcp', 'connected': False})

    @staticmethod
    def _tm_without_stop_reason(state):
        """
        옛 연결의 정지 사유를 지금 값으로 보이지 않게 한 사본을 돌려준다 (받은 state는 고치지 않는다).

        정지 사유 입력은 ok → stale (never는 그대로). 비상 정지 판정은 켬을 보내는 중이면 unconfirmed,
        아니면 none ('other'도 옛 정지 사유로 한 판정이라 남기지 않는다).
        """
        robots = {}
        for rid, robot in state['robots'].items():
            inputs = dict(robot['inputs'])
            if inputs['stop_reason']['status'] == 'ok':
                inputs['stop_reason'] = dict(inputs['stop_reason'], status='stale',
                                             status_label='단절')
            robots[rid] = dict(robot, inputs=inputs)
        per_robot = {rid: dict(r, confirmation='unconfirmed' if r['sending'] else 'none')
                     for rid, r in state['estop']['per_robot'].items()}
        sending = any(r['sending'] for r in per_robot.values())
        estop = dict(state['estop'], per_robot=per_robot,
                     confirmation='unconfirmed' if sending else 'none')
        return dict(state, robots=robots, estop=estop)

    def state(self):
        """
        D 상태 + telemetry. CTM2에서는 지금 연결로 받은 정지 사유가 아니면 판정에 쓰지 않는다.

        D는 끊긴 뒤에도 입력 기한까지 옛 정지 사유로 판정한다. 그래서 D 상태를 만들기 전과 뒤에 모두
        같은 연결이고 그 연결에서 정지 사유를 이미 처리했을 때만 D 판정을 그대로 쓴다. 만드는 사이에
        끊기거나 다시 붙어도 옛 값의 판정이 나가지 않는다.
        """
        before = self._tm_view()
        state = super().state()
        after = state['telemetry'] = self._tm_view()
        if self._tm_version == 2 and not (
                before.get('stop_reason_current') and after.get('stop_reason_current')
                and before['connects'] == after['connects']):
            state = self._tm_without_stop_reason(state)
        state['telemetry']['cctv_direct'] = self._tm_cctv
        return state

    def _stop_console(self, timeout):
        if not self.link.close(timeout):
            self.get_logger().warning(f'C 임무 연결 스레드가 {timeout} s 안에 끝나지 않음')
        self.server.shutdown()
        self.server.server_close()

    def close(self, timeout=2.0):
        """텔레메트리 수신 → D 임무 연결 → 웹 순서로 닫고 노드를 없앤다. 두 번 불러도 된다."""
        if self._tm_closed:
            return
        self._tm_closed = True
        if self.telemetry is not None and not self.telemetry.close(timeout):
            self.get_logger().warning(f'C 텔레메트리 수신 스레드가 {timeout} s 안에 끝나지 않음')
        self._stop_console(timeout)
        self.destroy_node()


def main(args=None):
    previous_sigint = signal.getsignal(signal.SIGINT)
    rclpy.init(args=args)
    node = None
    code = 0
    try:
        node = TelemetryConsoleNode(telemetry_port())
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (ValueError, ImportError) as e:
        print(f'telemetry_console: {e}', file=sys.stderr)
        code = 2
    finally:
        # launch가 SIGINT를 한 번 더 보내도 정리 도중 끊기지 않게 한다 (D main과 같음).
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        try:
            if node is not None:
                node.close()
        finally:
            try:
                rclpy.try_shutdown()
            finally:
                # 호출자와 이후 시작할 자식 프로세스에 SIG_IGN을 남기지 않는다.
                signal.signal(signal.SIGINT, previous_sigint)
    return code


if __name__ == '__main__':
    sys.exit(main())
