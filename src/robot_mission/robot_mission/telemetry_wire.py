"""
C 관제 전달(telemetry) TCP 전문 형식. C telemetry_server와 D 어댑터(telemetry_console)가 같이 쓴다.

C 임의, 다른 파트 미합의 (12-21 main 지시의 공유 계약을 따른 시험용 형식).

패킷 = 머리 9바이트 + 본문
  머리: struct '!4sBI' = 표식 b'CTM1', 종류(uint8), 본문 길이(uint32, 1..4194304)
  본문: rclpy serialize_message로 만든 CDR 바이트
종류
  1 sensor_msgs/CompressedImage   카메라 영상 JPEG, 그리기 없음, 최대 15 fps (원래 영상의 header 그대로)
  2 project_robot_interfaces/TargetObservationArray  B 관측 원문 (줄이지 않음)
  3 nav_msgs/Odometry
  4 project_robot_interfaces/RobotStatus
  5 std_msgs/UInt8                 A safety/stop_reason

CTM2 (D-C4·D-C5, C_TELEMETRY_VERSION=2를 준 때만). 위 CTM1 형식과 함수는 그대로이고 기본값도 CTM1이다.
종류 번호·머리 모양은 C가 정했고, D 정식 수신기는 input_link=telemetry, telemetry_version=2에서 CTM2를 받는다 (#146).
  머리 10바이트: struct '!4sBBI' = 표식 b'CTM2', 종류(uint8), 로봇(uint8, 0 공통·1 r1·2 r2), 본문 길이(uint32)
  C → 받는 쪽: encode_v2 / recv_v2
    0 연결 확인(heartbeat)            로봇 0, 본문 없음
    1~5 위와 같은 본문                로봇 1 또는 2
    6 nav_msgs/OccupancyGrid          로봇 0, 지도
    7 sensor_msgs/CompressedImage     로봇 0, CCTV 영상
    8 project_robot_interfaces/TargetObservationArray  로봇 0, CCTV 인식 결과
  받는 쪽 → C (이것만): encode_estop / recv_estop
    9 비상 정지  로봇 0, 본문 = 1바이트(1 켬, 0 해제) + 대상 ASCII('' 전체, 'r1', 'r2')
"""
import struct

HEADER = struct.Struct('!4sBI')
MAGIC = b'CTM1'
MAX_PAYLOAD = 4194304

KIND_IMAGE = 1
KIND_OBSERVATIONS = 2
KIND_ODOM = 3
KIND_ROBOT_STATUS = 4
KIND_STOP_REASON = 5
KINDS = (KIND_IMAGE, KIND_OBSERVATIONS, KIND_ODOM, KIND_ROBOT_STATUS, KIND_STOP_REASON)
KIND_NAMES = {KIND_IMAGE: 'image', KIND_OBSERVATIONS: 'observations', KIND_ODOM: 'odom',
              KIND_ROBOT_STATUS: 'robot_status', KIND_STOP_REASON: 'stop_reason'}

# CTM2
HEADER_V2 = struct.Struct('!4sBBI')
MAGIC_V2 = b'CTM2'
KIND_HEARTBEAT = 0
KIND_MAP = 6
KIND_CCTV_IMAGE = 7
KIND_CCTV_OBSERVATIONS = 8
KIND_ESTOP = 9
SHARED_KINDS = (KIND_MAP, KIND_CCTV_IMAGE, KIND_CCTV_OBSERVATIONS)
KINDS_V2 = (KIND_HEARTBEAT,) + KINDS + SHARED_KINDS      # C → 받는 쪽 (정지 9는 없음)
KIND_NAMES_V2 = {KIND_HEARTBEAT: 'heartbeat', **KIND_NAMES, KIND_MAP: 'map',
                 KIND_CCTV_IMAGE: 'cctv_image', KIND_CCTV_OBSERVATIONS: 'cctv_observations'}
ROBOT_SHARED = 0
ROBOT_CODES = {'r1': 1, 'r2': 2}
ESTOP_TARGETS = ('',) + tuple(ROBOT_CODES)
_ESTOP_MAX = 1 + max(len(t) for t in ESTOP_TARGETS)

VERSION_ENV = 'C_TELEMETRY_VERSION'
ROBOTS_ENV = 'C_TELEMETRY_ROBOTS'

DEFAULT_PORT = 18766
PORT_ENV = 'C_TELEMETRY_PORT'
BIND_HOST = '127.0.0.1'


def port_from_env(environ):
    """C_TELEMETRY_PORT (없으면 18766). 1..65535 정수가 아니면 ValueError."""
    text = environ.get(PORT_ENV, '')
    if text.strip() == '':
        return DEFAULT_PORT
    port = int(text.strip(), 10)
    if not 1 <= port <= 65535:
        raise ValueError(f'{PORT_ENV} out of range: {text!r}')
    return port


def version_from_env(environ):
    """C_TELEMETRY_VERSION (없거나 비면 1). 1·2가 아니면 ValueError."""
    text = environ.get(VERSION_ENV, '').strip()
    if text in ('', '1'):
        return 1
    if text == '2':
        return 2
    raise ValueError(f'{VERSION_ENV} must be 1 or 2: {text!r}')


def robots_from_env(environ):
    """C_TELEMETRY_ROBOTS (없거나 비면 r1). 'r1' 또는 'r1,r2'만 받고 그 밖은 ValueError."""
    text = environ.get(ROBOTS_ENV, '')
    if text.strip() == '':
        return ('r1',)
    robots = tuple(part.strip() for part in text.split(','))
    if robots not in (('r1',), ('r1', 'r2')):
        raise ValueError(f"{ROBOTS_ENV} must be 'r1' or 'r1,r2': {text!r}")
    return robots


def msg_type(kind):
    """종류 번호의 ROS 메시지 형. 모르는 종류면 ValueError."""
    if kind == KIND_IMAGE:
        from sensor_msgs.msg import CompressedImage
        return CompressedImage
    if kind == KIND_OBSERVATIONS:
        from project_robot_interfaces.msg import TargetObservationArray
        return TargetObservationArray
    if kind == KIND_ODOM:
        from nav_msgs.msg import Odometry
        return Odometry
    if kind == KIND_ROBOT_STATUS:
        from project_robot_interfaces.msg import RobotStatus
        return RobotStatus
    if kind == KIND_STOP_REASON:
        from std_msgs.msg import UInt8
        return UInt8
    if kind == KIND_MAP:
        from nav_msgs.msg import OccupancyGrid
        return OccupancyGrid
    if kind == KIND_CCTV_IMAGE:
        from sensor_msgs.msg import CompressedImage
        return CompressedImage
    if kind == KIND_CCTV_OBSERVATIONS:
        from project_robot_interfaces.msg import TargetObservationArray
        return TargetObservationArray
    raise ValueError(f'unknown telemetry kind {kind!r}')


def _check(kind, length):
    if type(kind) is not int or kind not in KINDS:
        raise ValueError(f'unknown telemetry kind {kind!r}')
    if not 1 <= length <= MAX_PAYLOAD:
        raise ValueError(f'telemetry payload length {length} out of 1..{MAX_PAYLOAD}')


def encode_packet(kind, payload):
    """머리+본문 바이트. 종류·길이가 틀리면 ValueError."""
    payload = bytes(payload)
    _check(kind, len(payload))
    return HEADER.pack(MAGIC, kind, len(payload)) + payload


def _recv_exact(sock, n):
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(min(n - len(buf), 65536))
        if not chunk:
            raise EOFError('telemetry socket closed' if not buf
                           else f'telemetry socket closed mid-packet ({len(buf)}/{n})')
        buf += chunk
    return bytes(buf)


def recv_packet(sock):
    """패킷 하나를 읽어 (kind, payload). 연결 끝 EOFError, 형식 오류 ValueError, 소켓 오류 OSError."""
    magic, kind, length = HEADER.unpack(_recv_exact(sock, HEADER.size))
    if magic != MAGIC:
        raise ValueError(f'bad telemetry magic {magic!r}')
    _check(kind, length)
    return kind, _recv_exact(sock, length)


def _check_v2(kind, robot, length):
    if type(kind) is not int or kind not in KINDS_V2:
        raise ValueError(f'unknown telemetry kind {kind!r}')
    robots = tuple(ROBOT_CODES.values()) if kind in KINDS else (ROBOT_SHARED,)
    if type(robot) is not int or robot not in robots:
        raise ValueError(f'telemetry kind {kind} robot {robot!r} not in {robots}')
    if kind == KIND_HEARTBEAT:
        if length != 0:
            raise ValueError(f'telemetry heartbeat length {length} must be 0')
    elif not 1 <= length <= MAX_PAYLOAD:
        raise ValueError(f'telemetry payload length {length} out of 1..{MAX_PAYLOAD}')


def _recv_header_v2(sock):
    magic, kind, robot, length = HEADER_V2.unpack(_recv_exact(sock, HEADER_V2.size))
    if magic != MAGIC_V2:
        raise ValueError(f'bad telemetry magic {magic!r} (expected {MAGIC_V2!r})')
    return kind, robot, length


def encode_v2(kind, payload=b'', robot=ROBOT_SHARED):
    """CTM2 순방향 패킷. 종류·로봇·길이가 틀리면 ValueError (비상 정지는 encode_estop)."""
    payload = bytes(payload)
    _check_v2(kind, robot, len(payload))
    return HEADER_V2.pack(MAGIC_V2, kind, robot, len(payload)) + payload


def recv_v2(sock):
    """CTM2 순방향 패킷 하나를 읽어 (kind, payload, robot). 예외는 recv_packet과 같다."""
    kind, robot, length = _recv_header_v2(sock)
    _check_v2(kind, robot, length)
    return kind, _recv_exact(sock, length) if length else b'', robot


def encode_estop(on, target=''):
    """CTM2 역방향 비상 정지 패킷. on은 bool, target은 ''(전체)·'r1'·'r2'만."""
    if type(on) is not bool:
        raise ValueError(f'estop on must be bool: {on!r}')
    if type(target) is not str or target not in ESTOP_TARGETS:
        raise ValueError(f'unknown estop target {target!r}')
    body = bytes([on]) + target.encode('ascii')
    return HEADER_V2.pack(MAGIC_V2, KIND_ESTOP, ROBOT_SHARED, len(body)) + body


def recv_estop(sock):
    """CTM2 역방향 패킷 하나를 읽어 (on, target). 비상 정지가 아니거나 값이 틀리면 ValueError."""
    kind, robot, length = _recv_header_v2(sock)
    if kind != KIND_ESTOP or robot != ROBOT_SHARED:
        raise ValueError(f'only estop is accepted from a client: kind {kind}, robot {robot}')
    if not 1 <= length <= _ESTOP_MAX:
        raise ValueError(f'estop payload length {length} out of 1..{_ESTOP_MAX}')
    body = _recv_exact(sock, length)
    if body[0] not in (0, 1):
        raise ValueError(f'estop value {body[0]} must be 0 or 1')
    target = body[1:].decode('ascii', 'replace')
    if target not in ESTOP_TARGETS:
        raise ValueError(f'unknown estop target {body[1:]!r}')
    return body[0] == 1, target
