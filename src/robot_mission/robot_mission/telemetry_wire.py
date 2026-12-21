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
