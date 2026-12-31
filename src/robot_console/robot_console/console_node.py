"""
D 관제 화면 노드 (F안 화면, 로봇 ID 키 구조).

ROS 입력을 받아 마지막 수신 시각과 단절을 기록하고, 브라우저 화면에 JSON으로
보여 준다. 운영자 버튼은 mission_link를 통해 C에 '요청'만 보낸다.
D는 A에 이동·취소 명령을 직접 보내지 않는다 (변경사항.md 3장).
예외 하나: 비상 정지 켬·해제는 C를 거치지 않고 A {접두어}/safety/estop(Bool)에 바로 낸다
(사용자 결정 12-21, A 요청, 작업 12).

구독 (모두 읽기 전용). {접두어}는 로봇마다 robot_prefixes 값 (기본 1대, 빈 값)
  /perception/observations          TargetObservationArray  B 관측 (공통)
  {접두어}/camera/image_raw         sensor_msgs/Image       탑재 카메라 (로봇별, camera_transport=raw)
  {접두어}/camera/image_raw/compressed  CompressedImage     탑재 카메라 (camera_transport=compressed)
  {접두어}/odom                     nav_msgs/Odometry       위치·속도 (로봇별)
  {접두어}/safety/stop_reason       std_msgs/UInt8          A 안전 계층 정지 사유 (로봇별)
  {접두어}/robot/status             RobotStatus             A 로봇 상태·배터리·충전·map 위치 (로봇별)
  cctv_topic (기본 빈 값 = 구독 안 함) Image 또는 CompressedImage  고정 CCTV (공통 입력, 접두어 없음, 작업 19)
  cctv_observations_topic (기본 빈 값 = 구독 안 함) TargetObservationArray  CCTV 인식 결과 (공통 입력, 작업 25)
아직 제공되지 않아 '수신 전'으로만 표시하는 항목: 지도, CCTV, 오류

웹 (표준 라이브러리 http.server, 기본 127.0.0.1:8080)
  GET  /                화면
  GET  /api/state       전체 상태 JSON
  GET  /api/camera.jpg?robot=r1  그 로봇의 마지막 카메라 영상 (없으면 404)
  GET  /api/cctv.jpg[?after=N]  CCTV 마지막 영상 (카메라와 같은 규칙, cctv_topic이 빈 값이면 404)
  GET  /api/history/missions?q=&limit=, /api/history/mission?mid=  임무 이력 (C DB 읽기 전용, 작업 18)
  POST /api/estop       {"on": bool, "operator", "robot"} → A safety/estop에 바로 publish
                        (robot이 없으면 전부, 로봇 ID면 그 로봇만)
  POST /api/request     {"kind", "robot_id", "mission_id", "operator", "hold_id"} → 요청 생성

C 임무 연결(mission_link): mock(모의, 기본) 또는 tcp(C 임무 노드의 TCP 서버에 붙음, C-D1.6).
tcp에서는 C state 전문을 실제로 받은 때만 C 임무 입력의 수신 시각을 갱신하고,
소켓이 끊기면 기한과 관계없이 바로 단절로 둔다 (작업 09 R6).

파라미터는 config/console.yaml 참고. 기한 값은 팀 합의 전 잠정값이다.
"""
from http.server import ThreadingHTTPServer
from pathlib import Path
import signal
import threading
import time

from ament_index_python.packages import get_package_share_directory
import cv2
from nav_msgs.msg import OccupancyGrid, Odometry
from project_robot_interfaces.msg import (
    PpeState, RobotStatus, TargetObservation, TargetObservationArray)
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.event_handler import SubscriptionEventCallbacks
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from robot_console import mission_history, mission_stats, telemetry_link, track_record
from robot_console.camera_frames import FrameStore, RESULT_FRAME
from robot_console.camera_image import (
    check_camera_wait, check_reliability, check_transport, compressed_to_jpeg, compressed_value,
    raw_value)
from robot_console.console_state import (
    all_reason_labels, apply_link_event, AutoOffWatch, build_state, CCTV_OBSERVATIONS,
    check_request_target, check_string_list, ESTOP_REFUSED_KINDS, FLEET_KINDS, InputMonitor,
    KIND_HINTS, KIND_LABELS, LINK_LABELS, LINK_OK, NO_A_KINDS, odom_value, parse_robots,
    RequestTracker, ROBOT_INPUTS, SHARED_INPUTS_ALL)
from robot_console.estop import (
    CONF_NONE, CONF_UNCONFIRMED, EstopFleet, KIND_LABELS_RELAY, overall_confirmation, REPEAT_SEC)
from robot_console.map_image import grid_meta, grid_png, yaw_of_quaternion
from robot_console.mission_link import MockMissionLink
from robot_console.mission_protocol import check_args, check_id_text, NO_MISSION_KINDS
from robot_console.mission_tcp import TcpMissionLink
from robot_console.robot_figure import load_figure
from robot_console.robot_status import (
    SessionWatch, status_value, STOP_CODE_ESTOP, stop_reason_value)
from robot_console.web_api import HttpError, make_handler, render_page
from robot_perception.video_input import image_msg_to_array, stamp_to_sec
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Bool, UInt8

OBSERVATION_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10)

# 지도는 래치 토픽(transient local)이라 다시 안 올 수 있다. 시간이 지났다고 단절로 바꾸지 않도록 기한을 사실상
# 없앤다 (작업 17 M2). 발행자가 사라졌는지는 발행자 수(`publishers`)로 따로 알린다.
MAP_LATCHED_TIMEOUT = 1e9
TELEMETRY_ROBOT = 'r1'   # 중계 전문은 로봇 1대, 접두어 없음만 지원한다
CCTV_KEY = ('cctv',)   # cctv_frames·camera_fail 안의 키 (문자열인 로봇 ID와 섞이지 않는다)

TELEMETRY_TYPES = {
    telemetry_link.KIND_IMAGE: CompressedImage,
    telemetry_link.KIND_OBSERVATIONS: TargetObservationArray,
    telemetry_link.KIND_ODOM: Odometry,
    telemetry_link.KIND_ROBOT_STATUS: RobotStatus,
    telemetry_link.KIND_STOP_REASON: UInt8,
}
# 2판에서 쓸 수 있는 로봇 구성 (머리의 로봇 번호 1·2가 r1·r2다)
TELEMETRY_V2_ROBOTS = (['r1'], ['r1', 'r2'])

PPE_NAMES = {PpeState.UNKNOWN: 'UNKNOWN', PpeState.WORN: 'WORN', PpeState.NOT_WORN: 'NOT_WORN'}
TRACK_NAMES = {
    TargetObservation.TRACK_TRACKED: 'TRACKED',
    TargetObservation.TRACK_TEMPORARILY_LOST: 'TEMPORARILY_LOST',
    TargetObservation.TRACK_EXPIRED: 'EXPIRED',
}
SOURCE_NAMES = {
    TargetObservationArray.SOURCE_UNKNOWN: 'UNKNOWN',
    TargetObservationArray.SOURCE_CAMERA_OK: 'CAMERA_OK',
    TargetObservationArray.SOURCE_STALE: 'STALE',
    TargetObservationArray.SOURCE_DISCONNECTED: 'DISCONNECTED',
    TargetObservationArray.SOURCE_INVALID: 'INVALID',
}
TO_BGR = {'rgb8': cv2.COLOR_RGB2BGR, 'rgba8': cv2.COLOR_RGBA2BGR,
          'bgra8': cv2.COLOR_BGRA2BGR, 'mono8': cv2.COLOR_GRAY2BGR}


def summarize_observations(msg):
    """B 관측 배열을 화면용 사전으로 바꾼다 (안전모만 1차 범위, 협업요청 16번)."""
    return {
        'stamp': stamp_to_sec(msg.header.stamp),
        'frame_id': msg.header.frame_id,
        'camera_id': msg.camera_id,
        'session_id': msg.session_id,
        'source_status': SOURCE_NAMES.get(msg.source_status, str(msg.source_status)),
        'observations': [{
            'track_id': o.track_id,
            'track_state': TRACK_NAMES.get(o.track_state, str(o.track_state)),
            'helmet': PPE_NAMES.get(o.helmet.state, str(o.helmet.state)),
            'helmet_confirmed': PPE_NAMES.get(o.helmet.confirmed_state,
                                              str(o.helmet.confirmed_state)),
            'helmet_reason': o.helmet.reason,
            'confidence': round(float(o.helmet.confidence), 2),
            'position': [round(o.position.x, 2), round(o.position.y, 2)],
            'position_valid': o.position_valid,
            'zone_id': o.zone_id,
        } for o in msg.observations],
    }


class ConsoleNode(Node):
    """D 관제 노드. lock이 monitor·tracker·link를 ROS 콜백과 웹 스레드 사이에서 보호한다."""

    def __init__(self):
        super().__init__('robot_console')
        p = self.declare_parameter
        self.http_host = p('http_host', '127.0.0.1').value
        self.http_port = p('http_port', 8080).value
        self.operator_default = p('operator', 'D').value
        self.jpeg_quality = p('jpeg_quality', 70).value
        # 모르는 값이면 시작을 거부한다 (조용히 raw로 바꾸지 않음).
        try:
            self.camera_transport = check_transport(p('camera_transport', 'raw').value)
        except ValueError as e:
            self.get_logger().error(str(e))
            raise
        # 작업 19 (D-09): 고정 CCTV 영상. 토픽이 빈 값이면 구독을 만들지 않는다(꺼짐). 잘못된 값이면 시작을 거부한다.
        self.cctv_topic = p('cctv_topic', '').value
        self.cctv_name = p('cctv_name', 'CCTV').value
        # 작업 25 (D-09 후속): CCTV 인식 결과 토픽. 빈 값이면 구독을 만들지 않는다(꺼짐). 이름은 합의 전이라 설정으로 받는다.
        self.cctv_observations_topic = p('cctv_observations_topic', '').value
        try:
            self.cctv_transport = check_transport(
                p('cctv_transport', 'raw').value, 'cctv_transport')
        except ValueError as e:
            self.get_logger().error(str(e))
            raise
        # 작업 23 (D-C3): 입력 경로. ros(기본)는 ROS 직접 구독, telemetry는 임무 서버의 중계(TCP)로 받는다.
        # 다른 값이면 시작을 거부한다 (조용히 ros로 바꾸지 않음).
        self.input_link = p('input_link', 'ros').value
        self.telemetry_host = p('telemetry_host', telemetry_link.DEFAULT_HOST).value
        self.telemetry_port = p('telemetry_port', telemetry_link.DEFAULT_PORT).value
        self.telemetry_silence_sec = p('telemetry_silence_sec', telemetry_link.SILENCE_SEC).value
        # 작업 33 R1: 중계 전문 판. 1(기본)은 CTM1, 2는 CTM2. 다른 값이나 ros와 2의 조합은 시작을 거부한다.
        # 형을 고정하지 않고 받아 직접 검사한다 (문자열 '2' 같은 값을 rclpy 형 오류가 아니라 사유와 함께 거부)
        self.telemetry_version = p('telemetry_version', 1,
                                   ParameterDescriptor(dynamic_typing=True)).value
        try:
            if self.input_link not in ('ros', 'telemetry'):
                raise ValueError(f"input_link={self.input_link!r}: 'ros' 또는 'telemetry'만 지원한다")
            telemetry_link.check_version(self.telemetry_version)
            if self.input_link == 'ros' and self.telemetry_version != 1:
                raise ValueError(
                    f"input_link='ros'에서는 telemetry_version={self.telemetry_version}을 쓸 수 없다 "
                    "(2판은 input_link='telemetry'일 때만. ros면 1로 두거나 지운다)")
            self.telemetry_host = telemetry_link.check_host(self.telemetry_host)
            self.telemetry_port = telemetry_link.check_port(self.telemetry_port)
            self.telemetry_silence_sec = telemetry_link.check_silence(self.telemetry_silence_sec)
        except ValueError as e:
            self.get_logger().error(str(e))
            raise
        # TODO(미확정: README 인터페이스 절, OPEN-08) 아래 웹 기한·상한은 잠정값이다.
        self.max_body_bytes = p('http_max_body_bytes', 4096).value
        self.body_read_timeout = p('http_body_read_timeout', 2.0).value
        # 작업 15 (C-D2, D 수용 12-21): 카메라 구독 신뢰성과 새 프레임 대기. 잘못된 값이면 시작을 거부한다.
        try:
            self.camera_reliability = check_reliability(p('camera_reliability', 'auto').value)
            self.camera_wait_sec = check_camera_wait(
                float(p('camera_wait_sec', 1.0).value), self.body_read_timeout)
        except ValueError as e:
            self.get_logger().error(str(e))
            raise
        ui_config = {
            'poll_interval_ms': int(p('ui_poll_interval', 0.5).value * 1000),
            'fetch_timeout_ms': int(p('ui_fetch_timeout', 2.0).value * 1000),
            # TODO(미확정: 작업 50 지시서 R1·R7) 지나온 길의 조회 주기·그리는 구간·전체 다시 받는 간격. 잠정값
            'trail_interval_ms': int(p('ui_trail_interval', 2.0).value * 1000),
            'trail_window_ms': int(p('ui_trail_window_min', 10.0).value * 60000),
            'trail_refresh_ms': int(p('ui_trail_refresh', 60.0).value * 1000),
        }
        # TODO(미확정: UI 설계 §8.6 U7·U10) 로봇 목록·접두어. 기본 1대, 접두어 없음 = 지금 토픽.
        # 형을 고정해 선언하면 목록이 아닌 값(robots:=r1)을 rclpy가 형 오류로만 거부해 무엇이 틀렸는지 알기 어렵다.
        # 어떤 형이든 받도록 선언하고 직접 검사해 사유를 남긴다. 값을 고쳐서 받아 주지는 않는다 (작업 30 R1)
        any_type = ParameterDescriptor(dynamic_typing=True)
        try:
            self.robots = parse_robots(*(
                check_string_list(name, p(name, default, any_type).value)
                for name, default in (('robots', ['r1']), ('robot_names', ['R1']),
                                      ('robot_prefixes', ['']))))
        except ValueError as e:
            self.get_logger().error(f'로봇 목록 설정 오류로 시작하지 않음: {e}')
            self.destroy_node()              # 만들다 만 노드를 남기지 않는다
            raise
        self.robot_ids = [r.robot_id for r in self.robots]
        self.relay_v2 = self.input_link == 'telemetry' and self.telemetry_version == 2
        if self.relay_v2:
            # 작업 33 R4: 2판은 로봇 번호로 가른다. r1 하나 또는 r1·r2 (이 순서). 접두어는 쓰이지 않는다
            if self.robot_ids not in TELEMETRY_V2_ROBOTS:
                text = (f'telemetry_version=2는 robots가 [r1] 또는 [r1, r2]일 때만 지원한다 '
                        f'(받음: {self.robot_ids})')
                self.get_logger().error(text)
                self.destroy_node()
                raise ValueError(text)
            unused = [r.prefix for r in self.robots if r.prefix]
            if unused:
                self.get_logger().info(
                    f'telemetry_version=2: robot_prefixes {unused}는 쓰이지 않습니다 '
                    '(로봇은 전문의 로봇 번호로 가르고, 토픽 접두어는 중계 쪽 설정이 정합니다)')
        elif self.input_link == 'telemetry' and [(r.robot_id, r.prefix) for r in self.robots] != [
                (TELEMETRY_ROBOT, '')]:
            text = (f"input_link='telemetry'는 로봇 {TELEMETRY_ROBOT} 하나, 접두어 없음만 지원한다 "
                    f'(받음: {[(r.robot_id, r.prefix) for r in self.robots]})')
            self.get_logger().error(text)
            raise ValueError(text)
        # TODO(미확정: OPEN-08) 단절 기한은 잠정값. 로봇 입력은 모든 로봇에 같은 값을 쓴다.
        t = {name: p(f'timeouts.{name}', default).value for name, default in (
            ('observations', 2.0), ('camera', 2.0), ('odom', 1.0), ('stop_reason', 1.0),
            ('robot_status', 2.0), ('battery', 2.0), ('mission', 5.0),
            ('cctv', 2.0), ('cctv_observations', 2.0), ('errors', 10.0))}
        t['map'] = MAP_LATCHED_TIMEOUT   # 지도는 래치 토픽이라 기한 없음 (작업 17 M2)
        self.shared = InputMonitor({n: (label, t[n]) for n, label in SHARED_INPUTS_ALL.items()})
        self.robot_monitors = {
            r.robot_id: InputMonitor({n: (label, t[n]) for n, label in ROBOT_INPUTS.items()})
            for r in self.robots}
        self.tracker = RequestTracker(p('c_reply_timeout', 3.0).value,
                                      p('a_reply_timeout', 10.0).value)
        self.auto_watch = AutoOffWatch()
        # 모르는 값이면 시작을 거부한다 (조용히 mock으로 바꾸지 않음, 작업 09 R1).
        link = p('mission_link', 'mock').value
        # TODO(미확정: C-D1.6 2절 C 제안·D 미합의) TCP 주소·간격 기본값은 C 12-19 구현과 같게 둔 것.
        tcp = (p('mission_tcp_host', '127.0.0.1').value, p('mission_tcp_port', 8765).value,
               p('mission_tcp_reconnect_sec', 1.0).value, p('mission_tcp_ping_sec', 1.0).value)
        mock = (p('mock_mode', 'normal').value, p('mock_c_delay', 0.5).value,
                p('mock_a_delay', 1.5).value, p('mock_hold', False).value)
        if link == 'mock':
            self.link = MockMissionLink(mock[0], mock[1], mock[2],
                                        time.time() if mock[3] else None)
        elif link == 'tcp':
            self.link = TcpMissionLink(*tcp)
        else:
            msg = f'mission_link={link!r}: mock 또는 tcp만 받습니다'
            self.get_logger().error(msg)
            raise ValueError(msg)

        self.lock = threading.Lock()
        self.map_topic = p('map_topic', '/map').value
        # 작업 18 (D-13): C 임무 DB 읽기 전용 조회. 빈 값이면 임무 이력이 꺼진다.
        self.mission_db_path = p('mission_db_path', '').value
        # 작업 20 (D-14): 통계에 더할 DB 경로 목록 (실행·환경을 구분해 따로 세려고). 빈 문자열은 무시한다.
        self.mission_db_paths = [x for x in p('mission_db_paths', ['']).value if x]
        # 작업 49: 로봇 위치 기록. track_db_path가 빈 값(기본)이면 메모리에만 두고 파일을 만들지 않는다.
        # TODO(미확정: 작업 49 지시서의 출발값) 주기·거리·각도·보관 값은 실물에서 재지 않았다
        try:
            track_config = track_record.TrackConfig(
                db_path=p('track_db_path', '').value,
                rate_hz=p('track_rate_hz', 2.0).value,
                min_move_m=p('track_min_move_m', 0.02).value,
                min_turn_deg=p('track_min_turn_deg', 5.0).value,
                keepalive_sec=p('track_keepalive_sec', 5.0).value,
                memory_min=p('track_memory_min', 30.0).value,
                keep_days=p('track_keep_days', 7.0).value,
                max_mb=p('track_max_mb', 200.0).value,
                queue_max=p('track_queue_max', 5000).value)
            track_record.check_db_path(track_config.db_path,
                                       [self.mission_db_path] + self.mission_db_paths)
        except ValueError as e:
            self.get_logger().error(str(e))
            raise
        # 끊김 기준은 화면의 입력 단절 기한과 같은 값을 쓴다 (화면이 「단절」로 보인 구간이 기록에서도 빈다)
        self.track = track_record.TrackRecorder(
            track_config, [r.robot_id for r in self.robots],
            {track_record.SOURCE_ODOM: t['odom'], track_record.SOURCE_STATUS: t['robot_status']},
            track_record.TrackStore(track_config).start() if track_config.db_path else None)
        self._track_reason = None      # 마지막으로 로그한 저장 멈춤 사유
        # 마지막으로 받은 임무 상태의 (임무 ID, 배정 로봇). 없으면 None
        self._track_mission_state = (None, None)
        self.map_seq = 0
        self.map_msg = None            # (seq, 검증을 통과한 OccupancyGrid 값) 또는 None
        self.map_png_cache = None      # (seq, png)
        self.map_publishers = None
        self.map_lock = threading.Lock()
        self.frames = FrameStore([r.robot_id for r in self.robots])
        # CCTV는 로봇 ID와 겹치지 않게 따로 둔다 (robot_id가 'cctv'일 수도 있다)
        self.cctv_frames = FrameStore([CCTV_KEY])
        self.cctv_sub = None
        self.cctv_fallback = False
        self.camera_subs = {}
        self.camera_fallback = set()   # QoS가 맞지 않아 best_effort로 다시 구독해야 하는 로봇
        self.camera_fail = {r.robot_id: None for r in self.robots}  # 마지막으로 로그한 실패 이유
        self.camera_fail[CCTV_KEY] = None
        self.session_watch = {r.robot_id: SessionWatch() for r in self.robots}
        web = Path(get_package_share_directory('robot_console')) / 'web' / 'index.html'
        # 작업 55: 로봇 카드의 로봇 모형 그림. 미리 뽑아 실어 둔 파일만 읽는다(형상 파일을 읽지 않는다).
        # 그림이 없으면 주소를 None으로 주어 화면이 그림 없이 전과 같이 보인다
        self.robot_figure, figure_url = load_figure(web.parent)
        if self.robot_figure is None:
            self.get_logger().warn(f'로봇 모형 그림이 없어 카드에 그림을 넣지 않습니다: {web.parent}')
        ui_config['robot_figure'] = figure_url
        ui_config['stop_code_estop'] = STOP_CODE_ESTOP
        # 되감기에서 구간의 마지막 표본을 그 구간의 위치로 보는 시간: 가만히 있어도 남기는 간격 + 1초 (작업 50)
        ui_config['trail_hold_ms'] = int((track_config.keepalive_sec + 1.0) * 1000)
        self.page = render_page(web.read_text(encoding='utf-8'), ui_config)

        self.relay = None   # (C 어댑터가 self.telemetry를 쓰므로 이름을 겹치지 않는다)
        # 작업 33 R8: 로봇별로 정지 사유(종류 5)를 마지막으로 받은 접속 순번. 지금 연결에서 받은 값인지 가린다
        self._reason_conn = {}
        # 작업 33 R4: 2판에서 로봇별로 받은 관측(종류 2). 공통 「관측」 칸에는 첫 로봇 것만 넣는다
        self.relay_observations = InputMonitor(
            {r.robot_id: (f'{r.name} 관측', t['observations']) for r in self.robots})
        if self.relay_v2:
            # 2판: ROS 구독·발행자를 하나도 만들지 않는다. 지도·CCTV·CCTV 관측·비상 정지도 같은 TCP로 오간다.
            # telemetry_silence_sec 동안 아무 패킷도 없으면 끊고 다시 접속한다 (R5)
            # TODO(미확정: D-C4 #4 잠정값) 연결 확인 1 s, 무수신 3 s는 실물·터널에서 재지 않았다
            self.relay = telemetry_link.TelemetryLink(
                self.telemetry_host, self.telemetry_port, self._on_telemetry_v2,
                self._telemetry_log, silence_sec=self.telemetry_silence_sec, version=2)
        elif self.input_link == 'ros':
            self.create_subscription(TargetObservationArray, '/perception/observations',
                                     self.on_observations, OBSERVATION_QOS)
            for r in self.robots:
                rid = r.robot_id
                self._subscribe_camera(r, 'best_effort' if self.camera_reliability == 'best_effort'
                                       else 'reliable')
                self.create_subscription(Odometry, r.topic('/odom'),
                                         lambda m, rid=rid: self.on_odom(rid, m), 10)
                self.create_subscription(RobotStatus, r.topic('/robot/status'),
                                         lambda m, rid=rid: self.on_robot_status(rid, m),
                                         OBSERVATION_QOS)
                self.create_subscription(UInt8, r.topic('/safety/stop_reason'),
                                         lambda m, rid=rid: self.on_stop_reason(rid, m), 10)
        else:
            # 입력 다섯 가지(카메라·관측·odom·로봇 상태·정지 사유)는 구독을 만들지 않고 중계로만 받는다.
            # 끊겨도 직접 구독으로 우회하지 않는다. 지도·비상 정지·CCTV는 아래에서 지금처럼 D가 직접 처리한다.
            self.relay = telemetry_link.TelemetryLink(
                self.telemetry_host, self.telemetry_port, self._on_telemetry, self._telemetry_log,
                silence_sec=self.telemetry_silence_sec)
        if self.cctv_observations_topic and not self.relay_v2:
            # 공통 입력이라 로봇 접두어를 붙이지 않는다. input_link가 telemetry여도 D가 직접 구독한다 (중계 종류에 없음)
            self.create_subscription(TargetObservationArray, self.cctv_observations_topic,
                                     self.on_cctv_observations, OBSERVATION_QOS)
        if self.cctv_topic and not self.relay_v2:
            self._subscribe_cctv('best_effort' if self.camera_reliability == 'best_effort'
                                 else 'reliable')
        # 비상 정지 출력 (작업 12 R1): A safety_monitor 구독과 같은 기본 QoS depth 10. 시작·종료 때
        # 아무것도 내지 않는다 (estop_key와 같음).
        # 작업 33 R6: 2판에서는 발행자를 만들지 않고 같은 TCP로 종류 9를 보낸다 (estop_pubs는 빈 사전)
        self.estop_pubs = {} if self.relay_v2 else {
            r.robot_id: self.create_publisher(Bool, r.topic('/safety/estop'), 10)
            for r in self.robots}
        # 작업 31: 켬 상태를 로봇별로 가진다 (전부 / 한 대)
        self.estop = EstopFleet(self.robot_ids, REPEAT_SEC,
                                KIND_LABELS_RELAY if self.relay_v2 else None)
        if not self.relay_v2:
            # 작업 17 M1: 래치 지도 (RELIABLE·TRANSIENT_LOCAL·깊이 1, 늦게 떠도 받는다)
            self.create_subscription(
                OccupancyGrid, self.map_topic, self.on_map,
                QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL,
                           history=HistoryPolicy.KEEP_LAST, depth=1))
        # 작업 28 R2: 주기 타이머는 단조 시계로 돈다. 기본(시스템 시각) 타이머는 시스템 시각이 뒤로 가면
        # 그만큼 멈추고, use_sim_time이면 /clock이 멈출 때 같이 멈춘다. 세 콜백 모두 시각을
        # time.monotonic()으로 재므로 시뮬레이션 시간에 맞출 것이 없다.
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.2, self.tick, clock=steady)
        self.create_timer(0.1, self.estop_tick, clock=steady)
        if not self.relay_v2:
            # 2판에서는 지도를 중계로 받으므로 이 PC에서 센 발행자 수가 뜻이 없다: 세지 않고 None(모름)으로 둔다.
            # 0으로 두면 화면이 「지도 발행자 없음」으로 잘못 알린다 (작업 33 R3)
            self.create_timer(1.0, self._map_publishers_tick, clock=steady)

        self.server = ThreadingHTTPServer((self.http_host, self.http_port), make_handler(self))
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        if self.relay is not None:
            self.relay.start()
        if isinstance(self.link, TcpMissionLink):
            self.link.start()
            link_text = f'TCP {self.link.host}:{self.link.port}'
        else:
            link_text = f'모의 {self.link.mode}'
        robots = ', '.join(f'{r.robot_id}({r.prefix or "접두어 없음"})' for r in self.robots)
        self.get_logger().info(
            f'관제 화면 http://{self.http_host}:{self.http_port}/ '
            f'(임무 연결: {link_text}, 로봇: {robots}, 카메라: {self.camera_transport}, '
            f'입력: {self._input_text()})')

    def _input_text(self):
        if self.relay is None:
            return 'ROS 직접 구독'
        if self.relay_v2:
            return (f'중계 {self.telemetry_host}:{self.telemetry_port} CTM2 '
                    '(ROS 구독·발행 없음, 비상 정지도 중계 경유)')
        return f'중계 {self.telemetry_host}:{self.telemetry_port} (직접 구독 없음)'

    def _telemetry_log(self, level, text):
        log = self.get_logger()
        if level == 'warning':
            log.warning(text)
        elif level == 'error':
            log.error(text)
        else:
            log.info(text)

    def _on_telemetry(self, kind, payload):
        """
        중계 패킷 하나를 ROS 경로와 같은 콜백으로 넘긴다 (수신 스레드에서 불림).

        콜백들은 _received·frames·session_watch처럼 자기 잠금이 있는 것만 만지므로 웹 스레드와 겹쳐도 된다.
        역직렬화나 콜백이 실패하면 예외가 그대로 올라가 TelemetryLink가 그 패킷만 버리고 센다.
        """
        rid = TELEMETRY_ROBOT
        msg = deserialize_message(payload, TELEMETRY_TYPES[kind])
        if kind == telemetry_link.KIND_IMAGE:
            self.on_compressed(rid, msg)       # camera_transport와 관계없이 압축 영상
        elif kind == telemetry_link.KIND_OBSERVATIONS:
            self.on_observations(msg)
        elif kind == telemetry_link.KIND_ODOM:
            self.on_odom(rid, msg)
        elif kind == telemetry_link.KIND_ROBOT_STATUS:
            self.on_robot_status(rid, msg)
        else:
            self.on_stop_reason(rid, msg)

    def _on_telemetry_v2(self, kind, payload, robot):
        """
        2판(CTM2) 패킷 하나를 ROS 경로와 같은 콜백으로 넘긴다 (수신 스레드에서 불림, 작업 33 R3·R4).

        로봇 번호 1·2는 r1·r2다. 설정에 없는 로봇의 패킷은 다른 로봇 칸에 넣지 않고 버린다 (Dropped: 횟수만).
        CCTV 영상·관측은 설정으로 켠 때(cctv_topic·cctv_observations_topic이 빈 값이 아님)만 받는다. 꺼 둔 채
        받은 것은 오류성 「버린 전문」과 구분해 NotAccepted로 센다 (작업 35 R1).
        관측(종류 2)은 로봇별로 오지만 화면의 관측 칸은 공통 하나라, 첫 로봇 것만 공통 칸에 넣고 로봇별 값은
        relay_observations에 따로 둔다.
        """
        if kind == telemetry_link.KIND_MAP:
            self.on_map(deserialize_message(payload, OccupancyGrid))
            return
        if kind == telemetry_link.KIND_CCTV_IMAGE:
            if not self.cctv_topic:
                raise telemetry_link.NotAccepted('CCTV 영상 꺼짐 (cctv_topic 빈 값)')
            self.on_cctv_compressed(deserialize_message(payload, CompressedImage))
            return
        if kind == telemetry_link.KIND_CCTV_OBSERVATIONS:
            if not self.cctv_observations_topic:
                raise telemetry_link.NotAccepted('CCTV 관측 꺼짐 (cctv_observations_topic 빈 값)')
            self.on_cctv_observations(deserialize_message(payload, TargetObservationArray))
            return
        rid = telemetry_link.ROBOT_IDS[robot]
        if rid not in self.robot_monitors:
            raise telemetry_link.Dropped(f'설정에 없는 로봇 {rid}')
        msg = deserialize_message(payload, TELEMETRY_TYPES[kind])
        if kind == telemetry_link.KIND_IMAGE:
            self.on_compressed(rid, msg)
        elif kind == telemetry_link.KIND_OBSERVATIONS:
            value = summarize_observations(msg)
            with self.lock:
                self.relay_observations.received(rid, time.monotonic(), time.time(), value)
            if rid == self.robot_ids[0]:
                self._received(None, 'observations', value)
        elif kind == telemetry_link.KIND_ODOM:
            self.on_odom(rid, msg)
        elif kind == telemetry_link.KIND_ROBOT_STATUS:
            self.on_robot_status(rid, msg)
        else:
            connects = self.relay.current()[0]
            self.on_stop_reason(rid, msg)
            with self.lock:
                self._reason_conn[rid] = connects

    def _subscribe_camera(self, robot, reliability):
        """
        카메라를 깊이 1로 구독한다.

        auto는 reliable로 시작하고, 발행 쪽 QoS가 맞지 않으면(비호환 QoS
        이벤트) 틱에서 best_effort로 다시 구독한다 (작업 15 R1).
        """
        rid = robot.robot_id
        qos = QoSProfile(
            reliability=(ReliabilityPolicy.RELIABLE if reliability == 'reliable'
                         else ReliabilityPolicy.BEST_EFFORT),
            history=HistoryPolicy.KEEP_LAST, depth=1)
        events = None
        if self.camera_reliability == 'auto' and reliability == 'reliable':
            events = SubscriptionEventCallbacks(
                incompatible_qos=lambda _e, rid=rid: self.camera_fallback.add(rid))
        if self.camera_transport == 'compressed':
            msg_type, topic, cb = (CompressedImage, robot.topic('/camera/image_raw/compressed'),
                                   lambda m, rid=rid: self.on_compressed(rid, m))
        else:
            msg_type, topic, cb = (Image, robot.topic('/camera/image_raw'),
                                   lambda m, rid=rid: self.on_image(rid, m))
        self.camera_subs[rid] = self.create_subscription(
            msg_type, topic, cb, qos, event_callbacks=events)

    def _subscribe_cctv(self, reliability):
        """CCTV 토픽 하나를 깊이 1로 구독한다 (공통 입력, 접두어 없음). QoS는 탑재 카메라와 같은 방식."""
        qos = QoSProfile(
            reliability=(ReliabilityPolicy.RELIABLE if reliability == 'reliable'
                         else ReliabilityPolicy.BEST_EFFORT),
            history=HistoryPolicy.KEEP_LAST, depth=1)
        events = None
        if self.camera_reliability == 'auto' and reliability == 'reliable':
            events = SubscriptionEventCallbacks(
                incompatible_qos=lambda _e: setattr(self, 'cctv_fallback', True))
        msg_type, cb = ((CompressedImage, self.on_cctv_compressed)
                        if self.cctv_transport == 'compressed' else (Image, self.on_cctv_image))
        self.cctv_sub = self.create_subscription(
            msg_type, self.cctv_topic, cb, qos, event_callbacks=events)

    def _cctv_fallback_tick(self):
        """비호환 QoS가 알려지면 CCTV를 best_effort로 다시 구독한다 (경고 로그는 한 번)."""
        if not self.cctv_fallback:
            return
        self.cctv_fallback = False
        self.destroy_subscription(self.cctv_sub)
        self.get_logger().warning('CCTV 발행 QoS가 reliable과 맞지 않아 best_effort로 다시 구독합니다')
        self._subscribe_cctv('best_effort')

    def _camera_fallback_tick(self):
        """비호환 QoS가 알려진 로봇을 best_effort로 다시 구독한다 (경고 로그는 로봇마다 한 번)."""
        while self.camera_fallback:
            rid = self.camera_fallback.pop()
            robot = next(r for r in self.robots if r.robot_id == rid)
            self.destroy_subscription(self.camera_subs[rid])
            self.get_logger().warning(
                f'{rid} 카메라 발행 QoS가 reliable과 맞지 않아 best_effort로 다시 구독합니다')
            self._subscribe_camera(robot, 'best_effort')

    def on_map(self, msg):
        """
        지도 한 건을 받는다 (작업 17 M1·M2). 수신 시각만 기록하고 단절로 바꾸지 않는다.

        크기·해상도·데이터 길이가 맞지 않으면 그림 없이 이유만 메타에 싣는다(받은 값을 고치지 않음).
        """
        o = msg.info.origin
        info = msg.info
        yaw = yaw_of_quaternion(o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w)
        with self.map_lock:
            self.map_seq += 1
            seq = self.map_seq
            meta = grid_meta(seq, msg.header.frame_id, int(info.width), int(info.height),
                             round(float(info.resolution), 6), round(o.position.x, 4),
                             round(o.position.y, 4), round(yaw, 4), len(msg.data),
                             stamp_to_sec(msg.header.stamp))
            self.map_msg = (seq, int(info.width), int(info.height), list(msg.data)) \
                if meta['valid'] else None
            self.map_png_cache = None
        if not meta['valid']:
            self.get_logger().warning(f'지도 {seq}번을 그리지 않음: {meta["error"]}')
        self._received(None, 'map', meta)

    def history_missions(self, query, limit, since_ms=None, until_ms=None):
        """임무 목록 (화면이 열 때·새로고침할 때만 부른다. 상태 폴링에 싣지 않는다)."""
        return mission_history.list_missions(self.mission_db_path, query, limit, since_ms,
                                             until_ms)

    def history_mission(self, mid):
        """임무 하나의 전이와 관련 요청."""
        return mission_history.mission_detail(self.mission_db_path, mid)

    def history_stats(self):
        """임무 통계 (mission_db_path와 mission_db_paths의 DB마다 따로)."""
        return mission_stats.stats_all([self.mission_db_path] + self.mission_db_paths)

    def _map_publishers_tick(self):
        """지도 발행자 수를 1 s마다 센다. 0이면 마지막 지도를 보여 주되 발행자가 없다고 알린다."""
        self.map_publishers = self.count_publishers(self.map_topic)

    def map_png(self, seq=None):
        """
        (번호, PNG) 또는 None(지도 없음·그릴 수 없음). seq가 지금 번호와 다르면 (지금 번호, None).

        PNG는 번호마다 한 번만 만든다.
        """
        with self.map_lock:
            item = self.map_msg
            if item is None:
                return None
            cur, w, h, data = item
            if seq is not None and seq != cur:
                return cur, None
            if self.map_png_cache is not None and self.map_png_cache[0] == cur:
                return cur, self.map_png_cache[1]
            png = grid_png(w, h, data)
            self.map_png_cache = (cur, png)
            return cur, png

    def _received(self, robot_id, name, value):
        """robot_id가 None이면 공통 입력, 아니면 그 로봇의 입력으로 기록한다."""
        monitor = self.shared if robot_id is None else self.robot_monitors[robot_id]
        with self.lock:
            monitor.received(name, time.monotonic(), time.time(), value)

    def on_observations(self, msg):
        self._received(None, 'observations', summarize_observations(msg))

    def on_cctv_observations(self, msg):
        self._received(None, 'cctv_observations', summarize_observations(msg))

    def on_image(self, robot_id, msg):
        self.frames.put(robot_id, msg)
        self._received(robot_id, 'camera', raw_value(
            msg.width, msg.height, msg.encoding, stamp_to_sec(msg.header.stamp)))

    def on_compressed(self, robot_id, msg):
        self.frames.put(robot_id, msg)
        self._received(robot_id, 'camera', compressed_value(
            msg.format, len(msg.data), stamp_to_sec(msg.header.stamp)))

    def on_cctv_image(self, msg):
        self.cctv_frames.put(CCTV_KEY, msg)
        self._received(None, 'cctv', dict(raw_value(
            msg.width, msg.height, msg.encoding, stamp_to_sec(msg.header.stamp)),
            frame_id=msg.header.frame_id))

    def on_cctv_compressed(self, msg):
        self.cctv_frames.put(CCTV_KEY, msg)
        self._received(None, 'cctv', dict(compressed_value(
            msg.format, len(msg.data), stamp_to_sec(msg.header.stamp)),
            frame_id=msg.header.frame_id))

    def on_odom(self, robot_id, msg):
        pose, twist = msg.pose.pose, msg.twist.twist
        value = odom_value(
            pose.position, pose.orientation, twist.linear, twist.angular,
            msg.header.frame_id, stamp_to_sec(msg.header.stamp))
        self._received(robot_id, 'odom', value)
        now = time.monotonic()
        with self.lock:
            mission, pair = self._track_mission(robot_id, now)
        # 작업 49: 화면에 보인 값(반올림한 것) 그대로 위치 기록에 넣는다. odom에는 pose_valid가 없다(None)
        self.track.add(robot_id, track_record.SOURCE_ODOM, now, time.time(),
                       (value['x'], value['y'], value['yaw']), value['frame_id'], None, mission,
                       pair)

    def _track_mission(self, robot_id, now):
        """
        이 로봇의 위치 표본에 적을 (임무 ID, 짝 구분)을 돌려준다 (작업 49 R13 b). 없으면 (None, None).

        임무와 로봇의 짝은 임무 상태 전문의 assigned_robot으로만 안다. 그 값이 이 로봇이면 「배정됨」, 설정된
        다른 로봇이면 이 로봇에는 임무가 없는 것이고, 값이 없거나 설정에 없는 이름이면 추측하지 않고
        「짝 모름」으로 적는다(임무 ID는 그때 열려 있던 임무). 임무 상태가 수신 중이 아니면 적지 않는다.
        모의 연결의 임무 ID는 관제가 만든 값이라 적지 않는다. self.lock을 쥔 채 부른다.
        """
        mid, assigned = self._track_mission_state
        if (mid is None or self.link.source == 'mock'
                or self.shared.status('mission', now) != LINK_OK):
            return None, None
        if assigned == robot_id:
            return mid, track_record.PAIR_ASSIGNED
        if assigned in self.robot_ids:
            return None, None
        return mid, track_record.PAIR_UNKNOWN

    def _track_log(self):
        """위치 기록 파일 저장이 멈추거나 다시 될 때 한 번씩만 로그한다."""
        if self.track.store is None:
            return
        view = self.track.store.view()
        reason = view['reason'] if view['mode'] == track_record.MODE_STOPPED else ''
        if reason == self._track_reason:
            return
        self._track_reason = reason
        if reason:
            self.get_logger().warning(
                f'위치 기록 파일 저장 멈춤 ({view["file"]}): {reason}. 메모리 기록과 화면은 그대로 동작합니다')
        else:
            self.get_logger().info(f'위치 기록 파일 저장 중: {view["file"]}')

    def track_query(self, **query):
        """위치 기록 조회 (웹 스레드). 인자는 track_record.parse_query가 만든 것이다."""
        if query['robot_id'] is None:
            # 임무 ID만 왔다: 그 임무 ID가 적힌 모든 로봇을 로봇별로 묶는다 (R13 e)
            return self.track.query_mission(query['mission'], query['source'],
                                            query['max_points'])
        return self.track.query(**query)

    def track_index(self, **query):
        """로봇별 임무 기록 목록 (웹 스레드, R13 d). 인자는 track_record.parse_index_query가 만든 것이다."""
        return self.track.index(**query)

    def on_stop_reason(self, robot_id, msg):
        self._received(robot_id, 'stop_reason', stop_reason_value(msg.data))

    def on_robot_status(self, robot_id, msg):
        """로봇 상태 한 건으로 robot_status와 battery 두 입력을 함께 기록한다."""
        value = status_value(msg)
        wall = time.time()
        # session 비교와 수신 기록을 한 잠금 안에서 해 웹 스레드가 반쯤 바뀐 값을 읽지 않게 한다.
        with self.lock:
            value['restart_wall'] = self.session_watch[robot_id].observe(msg.session, wall)
            monitor = self.robot_monitors[robot_id]
            now = time.monotonic()
            monitor.received('robot_status', now, wall, value)
            monitor.received('battery', now, wall, value['battery'])
            mission, pair = self._track_mission(robot_id, now)
        # 작업 49: 로봇 상태 전문의 pose를 좌표계·pose_valid와 함께 받은 그대로 위치 기록에 넣는다
        pose = value['pose']
        self.track.add(robot_id, track_record.SOURCE_STATUS, now, wall,
                       (pose['x'], pose['y'], pose['yaw']), pose['frame_id'],
                       value['pose_valid'], mission, pair)

    def tick(self):
        now, wall = time.monotonic(), time.time()
        self.track.tick(now)
        self._track_log()
        self._camera_fallback_tick()
        self._cctv_fallback_tick()
        logs = []
        with self.lock:
            for event in self.link.poll(now):
                logs += apply_link_event(event, self.tracker, self.link, now, wall,
                                         self._on_mission_state, self.shared)
            self.tracker.tick(now)
            if self.link.source == 'mock':
                # 모의 연결은 같은 프로세스 안이라 늘 '수신'이다. tcp는 state 전문을 받을 때만 갱신한다.
                self._on_mission_state(self.link.snapshot(), now, wall)
        # rclpy 로거는 한 호출 위치에서 심각도를 바꿀 수 없어 수준마다 따로 부른다.
        log = self.get_logger()
        for level, text in logs:
            if level == 'error':
                log.error(text)
            elif level == 'warning':
                log.warning(text)
            else:
                log.info(text)

    def _publish_estop(self, pairs):
        """[(로봇 ID, 값)]을 그 로봇의 {접두어}/safety/estop에만 낸다 (작업 31 R2)."""
        for rid, value in pairs:
            msg = Bool()
            msg.data = bool(value)
            self.estop_pubs[rid].publish(msg)

    def estop_tick(self):
        """비상 정지를 켠 로봇에만 1 s마다 True를 다시 낸다 (브라우저가 끊겨도 계속, 작업 12 R3)."""
        with self.lock:
            if not self.relay_v2:
                self._publish_estop(self.estop.due(time.monotonic(), time.time()))
                return
            # 2판 (작업 33 R6·R7): 중계로 보낸다. 보낼 수 없는 동안에는 시도하지 않고 켬 상태만 기억한다.
            # 주기를 넘기지 않으므로 다시 보낼 수 있게 되면 다음 틱(0.1 s)에 바로 나가고 그 뒤 1 s마다 이어진다.
            now = time.monotonic()
            due = self.estop.due_robots(now)
            if not due or not self.relay.current()[1]:
                return
            if self.relay.send_estop([(True, rid) for rid in due]) is None:
                self.estop.due(now, time.time())

    def _estop_blocked(self, on, problem, still_on):
        """2판에서 비상 정지를 보내지 못했을 때 화면에 줄 사유 문구 (작업 33 R7)."""
        head = f'정지 요청을 보낼 수 없음({problem}): '
        if on:
            return (head + '켬을 보내지 못했습니다. 관제는 켬 상태로 기억해 두고, 다시 연결되면 바로 보낸 뒤 '
                    '1 s마다 이어서 보냅니다. 지금은 현장의 정지 수단을 쓰세요')
        tail = ' 관제가 켠 상태는 그대로이며 다시 연결되면 켬이 이어집니다.' if still_on else ''
        return (head + '해제를 보내지 못했고 나중에 보내지도 않습니다. 다시 연결된 뒤 로봇 주변을 확인하고 '
                '해제를 다시 누르세요.' + tail)

    def _set_estop_relay(self, on, operator, t_recv, robot):
        """
        2판(CTM2)의 비상 정지: 같은 TCP 연결로 종류 9를 보낸다 (작업 33 R6·R7).

        대상은 늘 로봇 ID로 적는다 (전체는 설정된 로봇마다 한 패킷. 전문의 「전체(빈 값)」는 쓰지 않는다:
        중계에 이 관제가 모르는 로봇이 있어도 그 로봇의 정지를 켜거나 풀지 않게).
        보내지 못하면 HttpError(503). 켬은 상태를 기억하고(다시 연결되면 이어짐), 해제는 아무 상태도 바꾸지
        않으며 나중에 다시 보내지 않는다.
        """
        with self.lock:
            now, wall = time.monotonic(), time.time()
            targets = list(self.robot_ids) if robot is None else [robot]
            problem = self.relay.send_estop([(on, rid) for rid in targets])
            latency = None if t_recv is None else round((time.monotonic() - t_recv) * 1000, 2)
            if on:
                self.estop.turn_on(now, wall, operator, robot, latency, failed=problem)
            elif problem is None:
                self.estop.turn_off(now, wall, operator, robot, latency)
            else:
                self.estop.off_failed(wall, operator, robot, problem)
            still_on = any(self.estop.units[rid].on for rid in targets)
        self.get_logger().info(
            f'비상 정지 {"켬" if on else "해제"} (중계 경유) operator={operator!r} '
            f'대상={"전부" if robot is None else robot} 로봇={targets} '
            f'{"소켓에 넘김" if problem is None else "보내지 못함: " + problem} 수신→송신 {latency} ms')
        if problem is not None:
            raise HttpError(503, self._estop_blocked(on, problem, still_on))
        return {'on': on, 'operator': operator, 'wall': wall, 'latency_ms': latency,
                'robot': robot, 'robots': targets}

    def set_estop(self, on, operator, t_recv=None, robot=None):
        """
        비상 정지 켬(on=True)·해제(False). 웹 스레드의 요청 처리 안에서 바로 낸다 (R3).

        robot이 None이면 설정된 모든 로봇, 로봇 ID면 그 로봇에만 낸다 (작업 31 R1). 모르는 ID나
        문자열이 아닌 값은 ValueError로 거부하고 아무것도 내지 않는다.
        t_recv는 HTTP 수신 시각(monotonic). 수신 → publish 직후 지연(ms)을 기록한다 (R11).
        """
        if not isinstance(on, bool):
            raise ValueError(f'on은 true 또는 false여야 합니다: {on!r}')
        if operator is not None and not isinstance(operator, str):
            raise ValueError(f'operator는 문자열이어야 합니다: {operator!r}')
        self.estop.check_target(robot)   # 로봇 목록은 시작 뒤 바뀌지 않아 잠금 없이 본다
        operator = operator or self.operator_default
        if self.relay_v2:
            return self._set_estop_relay(on, operator, t_recv, robot)
        with self.lock:
            now = time.monotonic()
            wall = time.time()
            # 지연은 기록 전에 잴 수 없어 publish 뒤에 채운다
            pairs = (self.estop.turn_on if on else self.estop.turn_off)(now, wall, operator, robot)
            self._publish_estop(pairs)
            latency = None if t_recv is None else round((time.monotonic() - t_recv) * 1000, 2)
            self.estop.last_latency_ms = latency
            self.estop.log[-1]['latency_ms'] = latency
        sent = [rid for rid, _ in pairs]
        self.get_logger().info(
            f'비상 정지 {"켬" if on else "해제"} (A 직접, C 거치지 않음) operator={operator!r} '
            f'대상={"전부" if robot is None else robot} 로봇={sent} 수신→publish {latency} ms')
        return {'on': on, 'operator': operator, 'wall': wall, 'latency_ms': latency,
                'robot': robot, 'robots': sent}

    def _on_mission_state(self, value, now, wall):
        """C 임무 state 한 건을 기록하고 자동 모드가 요청 없이 꺼졌는지 본다."""
        self.shared.received('mission', now, wall, value)
        mid = value.get('mission_id') if isinstance(value, dict) else None
        robot = value.get('assigned_robot') if isinstance(value, dict) else None
        self._track_mission_state = (mid if isinstance(mid, str) and mid else None,
                                     robot if isinstance(robot, str) and robot else None)
        if isinstance(value, dict):
            # 앞뒤 비교는 단조 시각으로 한다 (작업 28 R3: 벽시계가 뒤로 가면 요청이 켜짐보다 먼저로 보인다)
            self.auto_watch.observe(value.get('auto_mode'), value.get('auto_off_reasons'),
                                    wall, self.tracker.auto_off_since_now, now)

    # 아래는 웹 서버 스레드에서 불린다.

    def _apply_reason_freshness(self, state, before, after):
        """
        2판: 지금 연결에서 정지 사유(종류 5)를 새로 받지 못한 로봇은 옛 값으로 판정하지 않는다 (작업 33 R8).

        그런 로봇의 정지 사유 입력은 ok였어도 「단절」로 내리고(수신 전은 그대로) relay_stale을 붙인다.
        확인 판정은 켬을 보내는 중이면 「확인 안 됨」, 아니면 「없음」이다 (옛 값으로 「확인」·「다른 곳에서 켬」을
        보이지 않는다). before·after는 상태를 만들기 앞뒤의 (접속 순번, 쓸 수 있는지)이고, 그 사이에 연결이
        바뀌었으면 받지 못한 것으로 본다. self.lock을 쥔 채 부른다.
        """
        est = state['estop']
        usable = before == after and after[1]
        stale = []
        for rid in self.robot_ids:
            current = usable and self._reason_conn.get(rid) == after[0]
            est['per_robot'][rid]['reason_current'] = current
            if current:
                continue
            stale.append(rid)
            inp = state['robots'][rid]['inputs']['stop_reason']
            if inp['status'] == 'ok':
                inp['status'], inp['status_label'] = 'stale', LINK_LABELS['stale']
            inp['relay_stale'] = True
            est['per_robot'][rid]['confirmation'] = (
                CONF_UNCONFIRMED if est['per_robot'][rid]['sending'] else CONF_NONE)
        est['confirmation'] = overall_confirmation(
            p['confirmation'] for p in est['per_robot'].values())
        est['reason_stale_robots'] = stale

    def state(self):
        now = time.monotonic()
        relay_before = self.relay.current() if self.relay_v2 else None
        with self.lock:
            holds = self.link.holds()
            state = build_state(
                self.robots, self.shared, self.robot_monitors, self.tracker,
                holds, now, time.time(),
                request_kinds=KIND_LABELS, fleet_kinds=sorted(FLEET_KINDS),
                request_hints=KIND_HINTS,   # 작업 10 R5에서 추가
                no_a_kinds=sorted(NO_A_KINDS),   # 작업 10 r1 D1: 확인 창 문구용, A 단계 없는 종류
                operator_default=self.operator_default,
                mock={'mission_link': self.link.source == 'mock', 'mode': self.link.mode},
                # 아래는 작업 09에서 추가한 키 (기존 키는 그대로, R16)
                mission_link=self.link.view(),
                # 작업 14: 사유 코드 문구 표(화면이 같은 표를 쓴다)와 비상 정지 중 C가 거부하는 종류. 키 추가만
                reason_labels=all_reason_labels(),
                estop_refused_kinds=list(ESTOP_REFUSED_KINDS),
                auto_off_unrequested=self.auto_watch.event)
            # 승인 대기 항목 원본. None이면 C 제공 안 됨 (R7). build_state 인자와 이름이 같아 따로 넣는다.
            state['holds'] = holds
            # 작업 12 R7: 비상 정지 기록과 A 확인. 새 키 하나만 더한다.
            state['estop'] = self.estop.view(
                {rid: r['inputs']['stop_reason'] for rid, r in state['robots'].items()},
                time.time(), now)
            state['estop']['robots'] = list(self.robot_ids)
            # 작업 33 R7·R9: 비상 정지가 나가는 경로와 지금 보낼 수 있는지 (키 추가만)
            state['estop']['path'] = 'relay' if self.relay_v2 else 'ros'
            state['estop']['can_send'] = True
            if self.relay_v2:
                relay_after = self.relay.current()
                state['estop']['can_send'] = relay_after[1]
                self._apply_reason_freshness(state, relay_before, relay_after)
                # 로봇별로 받은 관측 (공통 관측 칸은 첫 로봇 것). 키 추가만
                state['observations_by_robot'] = self.relay_observations.view(now)
        # 작업 15 R6: 서버가 아는 카메라 수신 Hz. 입력 view에 키만 더한다(받은 적 없으면 None)
        # 작업 17 M2: 지도는 래치라 시간이 지나도 단절이 아니다. 발행자 수만 덧붙인다
        mp = state['shared']['map']
        mp['latched'] = True
        if isinstance(mp.get('value'), dict):
            mp['value'] = dict(mp['value'], publishers=self.map_publishers)
        # 작업 19: CCTV 입력. 꺼져 있으면(토픽 없음) 수신 전과 구분한다 (단절로 세지 않음). 키 추가만
        cc = state['shared']['cctv']
        cc['enabled'] = bool(self.cctv_topic)
        cc['rx_hz'] = (self.cctv_frames.rx_hz(CCTV_KEY)
                       if self.cctv_topic and cc['status'] != 'never' else None)
        # 작업 33 R3: 2판에서는 CCTV를 중계가 늘 압축(JPEG)으로 준다. cctv_topic은 켬 여부로만 쓰인다
        cctv_transport = 'compressed' if self.relay_v2 else self.cctv_transport
        state['shared'][CCTV_OBSERVATIONS]['enabled'] = bool(self.cctv_observations_topic)
        state['cctv_observations'] = {'enabled': bool(self.cctv_observations_topic),
                                      'topic': self.cctv_observations_topic}
        state['cctv'] = {'enabled': bool(self.cctv_topic), 'topic': self.cctv_topic,
                         'transport': cctv_transport, 'name': self.cctv_name}
        # 작업 23 R7·R8: 입력 경로. 중계로 받는 입력에는 via_relay와 relay_down을 붙여 화면이 「중계 끊김」과
        # 로봇·인식 쪽 단절을 구분하게 한다 (키 추가만). ros일 때는 mode만 둔다.
        if self.relay is None:
            state['input_link'] = {'mode': 'ros'}
        else:
            link = self.relay.view()
            state['input_link'] = link
            down = link['status'] != telemetry_link.STATUS_OK
            relayed = [state['shared']['observations']] + [
                r['inputs'][n] for r in state['robots'].values()
                for n in ('camera', 'odom', 'robot_status', 'battery', 'stop_reason')]
            if self.relay_v2:
                # 2판에서는 지도·CCTV·CCTV 관측도 중계로만 온다
                relayed += [mp, cc, state['shared'][CCTV_OBSERVATIONS]]
                relayed += list(state['observations_by_robot'].values())
            for item in relayed:
                item['via_relay'], item['relay_down'] = True, down
        for rid, r in state['robots'].items():
            cam = r['inputs']['camera']
            cam['rx_hz'] = None if cam['status'] == 'never' else self.frames.rx_hz(rid)
        # 작업 49 R8: 위치 기록 상태 (키 추가만). 파일은 이름만 싣는다
        state['track'] = self.track.view()
        return state

    def submit(self, kind, mission_id, operator, robot_id=None, hold_id=None, args=None):
        now, wall = time.monotonic(), time.time()
        robot_id = check_request_target(kind, robot_id, self.robot_ids)
        hold_id = check_id_text('hold_id', hold_id)
        # 보내기 전에 C와 같은 규칙으로 막는다: 현장 종료 확인값 없음 → 400 (작업 10 R3)
        args = check_args(kind, args)
        for name, value in (('operator', operator), ('mission_id', mission_id)):
            if value is not None and not isinstance(value, str):
                raise ValueError(f'{name}는 문자열이어야 합니다: {value!r}')
            try:
                (value or '').encode('utf-8')
            except UnicodeEncodeError as e:
                # 짝 없는 대리 문자: C에 UTF-8로 보낼 수 없다 (C 14절 19)
                raise ValueError(f'{name}를 UTF-8로 바꿀 수 없습니다: {e}') from e
        if kind == 'approve':
            mission_id = ''
            if self.link.source == 'tcp' and hold_id is None:
                # 운영자가 본 대상과 다른 대상이 승인되지 않게 한다 (C 14절 5, J24)
                raise ValueError('승인 요청에는 화면에 보인 승인 대기 항목의 hold_id가 필요합니다')
        with self.lock:
            if not mission_id and kind != 'approve' and kind not in NO_MISSION_KINDS:
                # 비어 있으면 지금 C state의 mission_id를 쓴다 (R8, J25)
                mission = self.shared.view(now)['mission']
                if mission['status'] == 'ok' and isinstance(mission['value'], dict):
                    mission_id = str(mission['value'].get('mission_id') or '')
            req = self.tracker.new(kind, mission_id, operator, now, wall, robot_id, hold_id,
                                   args)
            sent = self.link.submit(req, now)
            if not sent:
                # 연결이 없을 때 누른 요청은 모아 두지 않는다 (R11 ③)
                self.tracker.not_sent(req.request_id)
            self.get_logger().info(
                f'요청 {req.request_id} {kind} robot={robot_id or "전체"} '
                f'mission={mission_id} hold={hold_id} operator={operator!r}'
                f'{f" args={args}" if args else ""}'
                f'{"" if sent else " — C 연결 없음, 보내지 않음"}')
            return req.view()

    def _convert(self, robot_id, msg):
        """프레임 하나를 JPEG로 (바이트 또는 None, 실패 이유 또는 None). 프레임당 한 번만 불린다."""
        if isinstance(msg, CompressedImage):
            jpg, reason = compressed_to_jpeg(msg.format, msg.data, self.jpeg_quality)
            self._log_camera_fail(robot_id, reason)
            return jpg, reason
        arr = image_msg_to_array(msg)
        if arr is None:
            return None, '영상 변환 실패'
        if msg.encoding in TO_BGR:
            arr = cv2.cvtColor(arr, TO_BGR[msg.encoding])
        ok, buf = cv2.imencode('.jpg', arr, [cv2.IMWRITE_JPEG_QUALITY, int(self.jpeg_quality)])
        return (buf.tobytes(), None) if ok else (None, 'JPEG 인코딩 실패')

    def cctv_jpeg(self):
        """CCTV 마지막 영상을 JPEG로. 꺼져 있으면 KeyError, 영상 없으면 None."""
        if not self.cctv_topic:
            raise KeyError(CCTV_KEY)
        item = self.cctv_frames.latest(CCTV_KEY)
        if item is None:
            return None
        return self.cctv_frames.jpeg(CCTV_KEY, item[0], item[1],
                                     lambda m: self._convert(CCTV_KEY, m))[0]

    def cctv_wait(self, after):
        """camera_wait와 같은 규칙의 CCTV판. 꺼져 있으면 KeyError."""
        if not self.cctv_topic:
            raise KeyError(CCTV_KEY)
        res = self.cctv_frames.wait_frame(CCTV_KEY, after, self.camera_wait_sec)
        if res[0] != RESULT_FRAME:
            return None
        _, seq, msg = res
        jpg, _ = self.cctv_frames.jpeg(CCTV_KEY, seq, msg, lambda m: self._convert(CCTV_KEY, m))
        return seq, jpg

    def camera_jpeg(self, robot_id):
        """robot_id 로봇의 마지막 영상을 JPEG로. 모르는 로봇이면 KeyError, 영상 없으면 None."""
        if not self.frames.known(robot_id):
            raise KeyError(robot_id)
        item = self.frames.latest(robot_id)
        if item is None:
            return None
        return self.frames.jpeg(robot_id, item[0], item[1],
                                lambda m: self._convert(robot_id, m))[0]

    def camera_wait(self, robot_id, after):
        """
        번호가 after와 다른 프레임을 camera_wait_sec까지 기다려 (번호, JPEG 또는 None)으로 준다.

        프레임이 없거나 기한 안에 새 프레임이 없으면 None. 모르는 로봇이면 KeyError. JPEG이 None이면
        그 프레임의 변환 실패다 (작업 15 R3). 웹 스레드에서 불리며 ROS 콜백·node.lock을 잡지 않는다.
        """
        if not self.frames.known(robot_id):
            raise KeyError(robot_id)
        res = self.frames.wait_frame(robot_id, after, self.camera_wait_sec)
        if res[0] != RESULT_FRAME:
            return None
        _, seq, msg = res
        jpg, _ = self.frames.jpeg(robot_id, seq, msg, lambda m: self._convert(robot_id, m))
        return seq, jpg

    def _log_camera_fail(self, robot_id, reason):
        """영상 변환 실패를 처음 한 번, 이유가 바뀔 때만 로그한다 (매 프레임 로그 금지)."""
        with self.lock:
            if self.camera_fail[robot_id] == reason:
                return
            self.camera_fail[robot_id] = reason
        who = 'CCTV' if robot_id == CCTV_KEY else robot_id
        if reason:
            self.get_logger().warning(f'{who} 압축 영상 변환 실패: {reason}')
        else:
            self.get_logger().info(f'{who} 압축 영상 다시 전달 (format이 jpeg면 내용 검사 없이 받은 바이트 그대로)')


# rclpy가 공개 이름으로 내보내지 않아 구현 모듈에서 꺼낸다 (Jazzy에서 확인)
RCLError = rclpy_implementation.RCLError


def spin_until_shutdown(node, executor=None, spin=rclpy.spin, ok=rclpy.ok):
    """
    종료 신호가 올 때까지 돈다. 종료 신호로 끝난 것이면 조용히 돌아오고, 그 밖의 오류는 그대로 올린다.

    SIGINT·SIGTERM은 rclpy가 다른 스레드에서 context를 닫는다. spin이 그 순간 대기 묶음을 만들고 있으면
    ExternalShutdownException 대신 RCLError(context is not valid)가 난다 (작업 27 J5, 작업 28 R4).
    그래서 RCLError는 context가 이미 닫혔을 때만 종료로 본다. 닫히지 않았는데 난 RCLError는 삼키지 않는다.
    """
    try:
        spin(node, executor)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:
        if ok():
            raise


def main():
    rclpy.init()
    # 실행기를 노드보다 먼저 만든다. rclpy.spin이 처음 불릴 때 만들게 두면, 시작 로그 직후에 온 종료 신호가
    # 만드는 도중의 실행기를 깨뜨려 rclpy가 「Exception ignored in … __del__」 traceback을 찍는다 (작업 28 R4)
    executor = SingleThreadedExecutor()
    node = None
    try:
        node = ConsoleNode()
        spin_until_shutdown(node, executor)
    except KeyboardInterrupt:
        # 띄우는 도중(노드를 만드는 중이거나 spin에 들어가기 직전)에 온 Ctrl+C. 돌고 있을 때의 종료는
        # spin_until_shutdown이 받는다. 노드를 다 만들지 못했으면 아래에서 닫을 것이 없다(스레드는 모두 daemon)
        pass
    finally:
        # launch가 SIGINT를 한 번 더 보내도 정리 도중 끊기지 않게 한다.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if node is not None:
            if node.relay is not None and not node.relay.close(2.0):
                node.get_logger().warning('중계 수신 스레드가 2 s 안에 끝나지 않음')
            if not node.link.close(2.0):
                node.get_logger().warning('C 임무 연결 스레드가 2 s 안에 끝나지 않음')
            node.server.shutdown()
            node.server.server_close()
            # 작업 49: 남은 위치 표본을 파일에 쓰고 닫는다 (조회가 더 오지 않게 HTTP 서버를 닫은 뒤에)
            if not node.track.close(2.0):
                node.get_logger().warning('위치 기록 쓰기 스레드가 2 s 안에 끝나지 않음')
            node.destroy_node()
        rclpy.try_shutdown()
