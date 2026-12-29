#!/usr/bin/env python3
"""
Pi 실시간 입력 점검 — 읽기 전용 (구독만 함, 명령·서비스·액션·저장 없음).

C 임의, 다른 파트 미합의. 통과해도 실물 구동 허가가 아니다. 임무 노드와 따로 실행한다.
영상은 JPEG 앞뒤 표식만 보고 버린다 (풀지도, 저장하지도, 로그에 남기지도 않음).

사용 (ROS 와 저장소 install 을 source 한 터미널에서):
  python3 tools/c_link_eval/pi_link_check.py --seconds 8 [--json] [--no-cctv]
                                             [--include-observations]
                                             [--check-mission-inputs]
                                             [--diagnose-distributed]

--check-mission-inputs 는 통신이 되는지에 더해, 로봇 한 대의 값이 C 가 출동 입력으로 받는
값인지(세션, pose, 배터리, 정지 사유)도 대조한다. 통신만 되고 값이 모자라면 FAIL 이다.

--diagnose-distributed 는 로봇 한 대와 PC 를 나눠 돌릴 때 볼 단서를 덧붙인다: 토픽별 발행 노드
이름과 중복, 끊겼다 돌아온 구간과 종료 때 끊긴 상태의 구분, 환경 변수, 메시지 시각 차이.
단서일 뿐이라 판정과 종료 코드는 바꾸지 않는다.

종료 코드: 0 = 모든 입력 정상, 1 = 누락·끊김·잘못된 값(또는 임무 입력 미충족),
2 = 실행할 수 없음(환경·설정).
"""

import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
B_CONFIG = ROOT / 'src' / 'robot_perception' / 'config'

# 끝날 때 마지막 수신이 이보다 오래됐으면 끊김. C 임의, 다른 파트 미합의.
MAX_AGE_SEC = 1.0
SOURCE_CAMERA_OK = 1          # TargetObservationArray.SOURCE_CAMERA_OK
STOP_REASONS = range(0, 5)    # RobotStatus.STOP_NONE..STOP_SENSOR_LOST

# (토픽, 종류, 구독 reliability). 영상은 best_effort, 나머지는 telemetry_server 처럼 reliable.
BASE_STREAMS = (
    ('/camera/image_raw/compressed', 'image', 'best_effort'),
    ('/robot/status', 'status', 'reliable'),
    ('/odom', 'odom', 'reliable'),
    ('/safety/stop_reason', 'stop_reason', 'reliable'),
)
CCTV_IMAGE = ('/cctv/image_raw/compressed', 'image', 'best_effort')
ROBOT_OBSERVATIONS = ('/perception/observations', 'observations', 'reliable')
CCTV_OBSERVATIONS = ('/perception/cctv/observations', 'observations', 'reliable')
TYPE_NAMES = {
    'image': 'sensor_msgs/msg/CompressedImage',
    'status': 'project_robot_interfaces/msg/RobotStatus',
    'odom': 'nav_msgs/msg/Odometry',
    'stop_reason': 'std_msgs/msg/UInt8',
    'observations': 'project_robot_interfaces/msg/TargetObservationArray',
}
DEPTH = {'image': 1}          # 나머지는 10

# --check-mission-inputs 기준. robot_mission/a_link.py (on_status, readiness, estop_seen) 의
# 해석을 옮긴 것이고 그 해석은 C 임의, 다른 파트 미합의 (C-A1 #4·#8, C-A4 #2·#3, C-A6,
# C-A9 #4). a_link.py 가 바뀌면 여기도 맞춘다 (test_mission_inputs_match_a_link 가 잡는다).
STOP_NONE, STOP_ESTOP = 0, 2
MAX_ID_CHARS = 256
STOP_SPEED_MPS, STOP_TURN_RADPS = 0.02, 0.05      # /odom 정지 판정, 요약에만 쓴다
UNMET_TEXT = {
    'robot_status_missing': 'RobotStatus 를 하나도 받지 못함',
    'robot_status_link': '/robot/status 통신 점검이 실패 (C 는 로봇 상태를 모르는 것으로 봄)',
    'session_invalid': 'session 이 비었거나 쓸 수 없는 문자열 (C 는 그 상태 메시지를 버림)',
    'session_changed': '점검 중 session 이 여럿 (A 재시작, 또는 로봇이 한 대가 아님)',
    'pose_invalid': 'pose_valid=false (C 는 sensors_ok=false 로 보고 출동하지 않음)',
    'robot_position': 'pose 의 x·y 가 유한하지 않음 (C 는 로봇 위치를 모름)',
    'battery_unknown': 'battery_percent 가 NaN 이거나 0~100 밖 (C 는 배터리를 모름, 출동 보류)',
    'estop': '비상정지 (stop_reason 2, C 는 목표를 보내지 않음)',
    'stop_reason': 'RobotStatus.stop_reason 이 0 이 아님 (C 는 sensors_ok=false)',
    'direct_stop_reason': '/safety/stop_reason 이 0 이 아님 (C 는 sensors_ok=false)',
}

# --diagnose-distributed. 0.2 s 는 C 가 관측 시각에 허용하는 미래 폭과 같다. C 임의, 미합의.
MAX_AHEAD_SEC = 0.2
MAX_KEPT = 8                  # 토픽마다 남기는 노드 이름·끊긴 구간 수
# Fast DDS 2.14 (Jazzy) BuiltinTransports.hpp 의 이름. 이 밖의 값은 내용을 싣지 않는다.
FASTDDS_TRANSPORTS = ('NONE', 'DEFAULT', 'DEFAULTv6', 'SHM', 'UDPv4', 'UDPv6', 'LARGE_DATA',
                      'LARGE_DATAv6')
RECEPTION_TEXT = {
    'none': '수신 없음', 'single': '1개만 수신 (이어지는지 모름)', 'steady': '끊김 없음',
    'recovered': '끊겼다가 다시 수신', 'lost_at_end': '종료 때 끊긴 상태 (그 뒤는 모름)'}


def streams(cctv=True, observations=False):
    """점검할 (토픽, 종류, reliability) 목록."""
    out = list(BASE_STREAMS)
    if cctv:
        out.append(CCTV_IMAGE)
    if observations:
        out.append(ROBOT_OBSERVATIONS)
        if cctv:
            out.append(CCTV_OBSERVATIONS)
    return out


def expected_camera_ids(config_dir=B_CONFIG):
    """B 설정 YAML 의 camera_id 를 토픽별로 읽는다. 못 읽으면 ValueError."""
    import yaml
    out = {}
    for (topic, _, _), name, node in (
            (ROBOT_OBSERVATIONS, 'perception.yaml', 'perception_node'),
            (CCTV_OBSERVATIONS, 'perception_cctv.yaml', 'cctv_perception_node')):
        path = Path(config_dir) / name
        try:
            value = yaml.safe_load(path.read_text(encoding='utf-8'))
            camera_id = value[node]['ros__parameters']['camera_id']
        except (OSError, KeyError, TypeError, yaml.YAMLError) as error:
            raise ValueError(f'B 설정에서 camera_id 를 읽지 못함: {path} ({error!r})') from error
        if not isinstance(camera_id, str) or not camera_id:
            raise ValueError(f'B 설정의 camera_id 가 비어 있음: {path}')
        out[topic] = camera_id
    return out


def check_image(msg):
    """(오류 목록, 주의 목록). 판정 규칙은 telemetry_server.jpeg_problem 과 같다."""
    kind = str(msg.format).lower()
    if 'jpeg' not in kind and 'jpg' not in kind:
        return ['JPEG 형식이 아님'], []
    data = bytes(msg.data).rstrip(b'\x00')      # 뒤에 0 을 채워 보내는 카메라가 있다
    if not data.startswith(b'\xff\xd8\xff') or not data.endswith(b'\xff\xd9'):
        return ['JPEG 시작·끝 표식이 없음 (빈 영상이거나 잘림)'], []
    return [], []


def check_status(msg):
    errors, warnings = [], []
    if not msg.pose_valid:
        warnings.append('pose_valid=false (C 는 목표를 보내지 않음)')
    else:
        p, q = msg.pose.position, msg.pose.orientation
        if not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
            errors.append('pose 에 유한하지 않은 값')
        if msg.header.frame_id != 'map':
            errors.append("pose 좌표계가 'map' 이 아님")
    if not math.isfinite(msg.battery_percent):
        warnings.append('battery_percent 를 모름 (NaN, C 는 출동 조건 미충족으로 봄)')
    if msg.stop_reason not in STOP_REASONS:
        errors.append(f'알 수 없는 stop_reason {msg.stop_reason}')
    return errors, warnings


def check_odom(msg):
    p, t = msg.pose.pose.position, msg.twist.twist
    values = (p.x, p.y, t.linear.x, t.linear.y, t.angular.z)
    return ([] if all(math.isfinite(v) for v in values) else ['유한하지 않은 값']), []


def check_stop_reason(msg):
    if msg.data not in STOP_REASONS:
        return [f'알 수 없는 stop_reason {msg.data}'], []
    return [], ([f'정지 사유 {msg.data} 가 걸려 있음'] if msg.data else [])


def check_observations(msg, camera_id):
    errors = []
    if msg.camera_id != camera_id:
        errors.append(f'camera_id {msg.camera_id!r} (B 설정은 {camera_id!r})')
    if msg.source_status != SOURCE_CAMERA_OK:
        errors.append(f'source_status={msg.source_status} (CAMERA_OK=1 이 아님)')
    return errors, []


def _number(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(value))


class MissionInputs:
    """
    --check-mission-inputs: 받은 값이 C 의 출동 입력을 채우는지 센다.

    메시지는 보관하지 않고 마지막 숫자 몇 개와 횟수만 남긴다. session 문자열은 개수를 세는
    데만 쓰고 결과에 싣지 않는다. 판정은 점검 시간 내내 채웠는지다 (한 번이라도 어긋나면 미충족).
    """

    def __init__(self):
        self.samples = 0
        self.unmet = {}                 # 사유 -> 어긋난 메시지 수
        self.sessions = set()
        self.battery = None             # [마지막, 최소, 최대] (아는 값만)
        self.last = {'battery_percent': None, 'charging': None, 'pose_valid': None,
                     'pose_xy': None, 'stop_reason': None}
        self.direct = None              # 마지막 /safety/stop_reason
        self.odom = None

    def _miss(self, reason):
        self.unmet[reason] = self.unmet.get(reason, 0) + 1

    def status(self, msg):
        self.samples += 1
        session = getattr(msg, 'session', '')
        if (isinstance(session, str) and session and session.isprintable()
                and len(session) <= MAX_ID_CHARS):
            if len(self.sessions) < 8:
                self.sessions.add(session)
        else:
            self._miss('session_invalid')
        percent = getattr(msg, 'battery_percent', math.nan)
        known = _number(percent) and 0 <= percent <= 100
        if known:
            low, high = self.battery[1:] if self.battery else (percent, percent)
            self.battery = [percent, min(low, percent), max(high, percent)]
        else:
            self._miss('battery_unknown')
        pose_valid, xy = getattr(msg, 'pose_valid', False) is True, None
        if not pose_valid:
            self._miss('pose_invalid')
        else:
            p = msg.pose.position
            if _number(p.x) and _number(p.y):
                xy = [round(p.x, 2), round(p.y, 2)]
            else:
                self._miss('robot_position')
        reason = getattr(msg, 'stop_reason', None)
        if reason != STOP_NONE:
            self._miss('estop' if reason == STOP_ESTOP else 'stop_reason')
        self.last = {'battery_percent': round(percent, 1) if known else None,
                     'charging': getattr(msg, 'charging', False) is True,
                     'pose_valid': pose_valid, 'pose_xy': xy, 'stop_reason': reason}

    def stop_reason(self, msg):
        self.direct = msg.data
        if msg.data != STOP_NONE:
            self._miss('estop' if msg.data == STOP_ESTOP else 'direct_stop_reason')

    def odometry(self, msg):
        t = msg.twist.twist
        values = (t.linear.x, t.linear.y, t.angular.z)
        if all(_number(v) for v in values):
            speed, turn = math.hypot(values[0], values[1]), abs(values[2])
            self.odom = {'speed_mps': round(speed, 3), 'turn_radps': round(turn, 3),
                         'standstill': speed <= STOP_SPEED_MPS and turn <= STOP_TURN_RADPS}

    def result(self, status_link_ok):
        unmet = dict(self.unmet)
        if not self.samples:
            unmet['robot_status_missing'] = 0
        elif not status_link_ok:
            unmet['robot_status_link'] = 0
        if len(self.sessions) > 1:
            unmet['session_changed'] = 0
        battery = self.battery and {k: round(v, 1) for k, v in
                                    zip(('last', 'min', 'max'), self.battery)}
        return {'ok': not unmet, 'samples': self.samples, 'unmet': unmet,
                'summary': {**self.last, 'battery_range': battery,
                            'sessions': len(self.sessions),
                            'direct_stop_reason': self.direct, 'odom': self.odom}}


class StreamStats:
    """토픽 하나의 수신 통계. 메시지는 보관하지 않는다. 시각은 단조 시계(초)."""

    def __init__(self, topic, kind, reliability, check):
        self.topic, self.kind, self.reliability = topic, kind, reliability
        self.check = check
        self.count = self.invalid = 0
        self.first = self.last = self.started = None
        self.max_gap = None
        self.errors, self.warnings = {}, {}      # 문구 -> 횟수
        self.publishers = 0                      # 끝 시점 발행자 수
        self.max_publishers = 0
        self.types = set()
        self.best_effort_publisher = False
        # 아래는 --diagnose-distributed 에서만 보고한다.
        self.nodes, self.endpoints = set(), set()
        self.same_name = False                   # 한 시점에 같은 이름의 발행자가 둘 이상
        self.gaps, self.gap_count = [], 0        # 다시 수신해 끝난 끊김
        self.low = 0                             # 마지막 수신 뒤 본 가장 적은 발행자 수
        self.stamp_age = None                    # [최소, 최대] 이 PC 시각 - 메시지 시각

    def receive(self, msg, now, wall=None):
        if self.last is not None:
            gap = now - self.last
            self.max_gap = max(self.max_gap or 0.0, gap)
            if gap > MAX_AGE_SEC:
                self.gap_count += 1
                if len(self.gaps) < MAX_KEPT:
                    begin = self.last - (self.first if self.started is None else self.started)
                    self.gaps.append({'start_sec': round(begin, 1), 'length_sec': round(gap, 1),
                                      'publisher_vanished': self.low == 0})
        else:
            self.first = now
        self.last, self.low = now, self.publishers
        stamp = getattr(getattr(msg, 'header', None), 'stamp', None)
        if wall is not None and stamp is not None and (stamp.sec or stamp.nanosec):
            age = wall - (stamp.sec + stamp.nanosec * 1e-9)
            low, high = self.stamp_age or (age, age)
            self.stamp_age = [min(low, age), max(high, age)]
        self.count += 1
        errors, warnings = self.check(msg)
        self.invalid += bool(errors)
        for found, table in ((errors, self.errors), (warnings, self.warnings)):
            for text in found:
                if text in table or len(table) < 8:       # 값이 계속 바뀌어도 늘지 않게
                    table[text] = table.get(text, 0) + 1

    def see_publishers(self, infos):
        """infos: (타입 이름, best_effort 여부[, 노드 이름, 끝점 구분값]) 목록."""
        self.publishers = len(infos)
        self.low = min(self.low, len(infos))
        names = [info[2] for info in infos      # 발견 초기에는 이름을 아직 모를 수 있다
                 if len(info) > 2 and '_UNKNOWN_' not in info[2]]
        self.same_name |= len(set(names)) < len(names)
        for table, found in ((self.nodes, names),
                             (self.endpoints, [i[3] for i in infos if len(i) > 3])):
            for item in found:
                if len(table) < MAX_KEPT:
                    table.add(item)
        self.max_publishers = max(self.max_publishers, len(infos))
        for type_name, best_effort, *_ in infos:
            self.types.add(type_name)
            self.best_effort_publisher |= best_effort

    def result(self, now):
        problems, warnings = [], []
        age = None if self.last is None else now - self.last
        if self.max_publishers == 0:
            problems.append('발행자 없음')
        elif self.max_publishers > 1:
            problems.append(f'발행자가 {self.max_publishers}개 (하나만 있어야 함)')
        elif self.publishers == 0:
            problems.append('점검 중 발행자가 사라짐')
        wrong = sorted(self.types - {TYPE_NAMES[self.kind]})
        if wrong:
            problems.append(f'타입 불일치: {", ".join(wrong)} (기대 {TYPE_NAMES[self.kind]})')
        if self.reliability == 'reliable' and self.best_effort_publisher:
            problems.append('QoS 비호환: 발행은 best_effort, C 구독은 reliable')
        if not self.count:
            problems.append('수신 없음')
        else:
            if self.count < 2:
                problems.append('수신이 1개뿐 (계속 들어오는지 알 수 없음)')
            if age > MAX_AGE_SEC:
                problems.append(f'끊김: 마지막 수신 뒤 {age:.1f} s')
        first = None if self.first is None or self.started is None else self.first - self.started
        if first is not None and first > MAX_AGE_SEC:
            warnings.append(f'점검 시작 {first:.1f} s 뒤에야 첫 수신 (발견 지연 포함)')
        problems += [f'{text} ({n}회)' for text, n in self.errors.items()]
        warnings += [f'{text} ({n}회)' for text, n in self.warnings.items()]
        if self.max_gap is not None and self.max_gap > MAX_AGE_SEC:
            warnings.append(f'중간에 {self.max_gap:.1f} s 동안 수신이 없었음')
        return {
            'topic': self.topic, 'ok': not problems, 'count': self.count,
            'invalid': self.invalid, 'publishers': self.publishers,
            'max_gap_sec': None if self.max_gap is None else round(self.max_gap, 3),
            'age_sec': None if age is None else round(age, 3),
            'first_sec': None if first is None else round(first, 3),
            'problems': problems, 'warnings': warnings,
        }

    def diagnosis(self, now):
        """--diagnose-distributed 의 토픽별 단서. 판정이 아니다."""
        if not self.count:
            reception = 'none'
        elif now - self.last > MAX_AGE_SEC:
            reception = 'lost_at_end'
        elif self.count < 2:
            reception = 'single'
        else:
            reception = 'recovered' if self.gap_count else 'steady'
        clues = []
        if self.max_publishers > 1:
            clues.append('발행자가 동시에 여럿' + (', 같은 노드 이름도 있음' if self.same_name else '')
                         + ' (두 번 실행, 남은 시뮬·모의, 방금 재시작한 노드의 잔상을 구분하지 못함)')
        elif len(self.endpoints) > 1:
            clues.append('점검 중 발행자가 바뀜 (노드 재시작 가능)')
        if self.stamp_age and self.stamp_age[0] < -MAX_AHEAD_SEC:
            clues.append('메시지 시각이 이 PC 보다 앞섬 (두 시계의 차이 가능)')
        elif self.stamp_age and self.stamp_age[0] > MAX_AGE_SEC:
            clues.append('메시지 시각이 이 PC 보다 뒤짐 (시계 차이·전달 지연·시뮬 시각을 구분하지 못함)')
        return {
            'topic': self.topic, 'publisher_nodes': sorted(self.nodes),
            'max_publishers': self.max_publishers, 'same_node_name': self.same_name,
            'reception': reception, 'recovered_gaps': self.gap_count, 'gaps': self.gaps,
            'stamp_age_sec': self.stamp_age and dict(zip(
                ('min', 'max'), (round(v, 3) for v in self.stamp_age))),
            'clues': clues}


def environment(env):
    """통신 설정 요약과 안내. 주소가 들어갈 수 있는 값은 싣지 않는다. 아무것도 바꾸지 않는다."""
    values = {k: env.get(k) for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE',
                                      'ROS_LOCALHOST_ONLY', 'RMW_IMPLEMENTATION')}
    values['ROS_STATIC_PEERS'] = '설정됨' if env.get('ROS_STATIC_PEERS') else None
    hints = []
    local_only = (values['ROS_LOCALHOST_ONLY'] == '1'
                  or values['ROS_AUTOMATIC_DISCOVERY_RANGE'] in ('LOCALHOST', 'OFF'))
    if local_only:
        hints.append('이 터미널은 자동 발견이 이 PC 안으로 제한돼 있습니다. Pi 를 보려면 '
                     'ROS_LOCALHOST_ONLY 를 해제하고 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET 인지 '
                     '확인하세요.')
    hints.append(f'ROS_DOMAIN_ID={values["ROS_DOMAIN_ID"] or "0(미설정)"} — Pi 쪽과 같아야 합니다.')
    return {'values': values, 'local_only': local_only, 'hints': hints}


def distributed(stats, now, env, kernel=None):
    """--diagnose-distributed 보고. 주소가 들어갈 수 있는 환경 값은 설정 여부만 싣는다."""
    if kernel is None:
        kernel = os.uname().release
    wsl = 'microsoft' in kernel.lower()
    transports = env.get('FASTDDS_BUILTIN_TRANSPORTS') or None
    if transports and transports not in FASTDDS_TRANSPORTS:
        transports = '알 수 없는 값(숨김)'
    clues = []
    if wsl:
        clues.append('이 PC 는 WSL 이다. 네트워크 모드가 NAT 면 Pi 토픽이 안 보일 수 있다 '
                     '(12-22 A 확인).')
    return {
        'streams': [s.diagnosis(now) for s in stats],
        'environment': {
            'ROS_DISTRO': env.get('ROS_DISTRO'), 'wsl': wsl,
            'FASTDDS_BUILTIN_TRANSPORTS': transports,
            **{k: '설정됨' if env.get(k) else None for k in (
                'ROS_DISCOVERY_SERVER', 'FASTRTPS_DEFAULT_PROFILES_FILE',
                'FASTDDS_DEFAULT_PROFILES_FILE', 'CYCLONEDDS_URI')}},
        'clues': clues,
        'note': ('진단은 단서일 뿐 판정과 종료 코드를 바꾸지 않는다. 환경 값은 이 도구 프로세스의 '
                 '것이고 다른 노드에도 적용됐는지는 알 수 없다. 노드가 어느 기기에서 도는지, 끊긴 '
                 '동안 로봇이 멈췄는지는 알 수 없다. 끊긴 직후에는 발행자가 한동안 남아 보일 수 있다. '
                 '시각 차이에는 전달 지연이 섞여 있어 정확한 시계 차이는 양쪽 timedatectl 로 확인한다.')}


def ros_collect(stats, seconds):
    """seconds 동안 구독만 한다. 끝난 시점(단조 시계)을 돌려준다."""
    from nav_msgs.msg import Odometry
    from project_robot_interfaces.msg import RobotStatus, TargetObservationArray
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import UInt8

    classes = {'image': CompressedImage, 'status': RobotStatus, 'odom': Odometry,
               'stop_reason': UInt8, 'observations': TargetObservationArray}
    policies = {'reliable': ReliabilityPolicy.RELIABLE,
                'best_effort': ReliabilityPolicy.BEST_EFFORT}
    rclpy.init(args=[])
    node = executor = None
    try:
        node = rclpy.create_node(f'c_pi_link_check_{os.getpid()}', enable_rosout=False,
                                 start_parameter_services=False)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        for s in stats:
            qos = QoSProfile(reliability=policies[s.reliability], history=HistoryPolicy.KEEP_LAST,
                             depth=DEPTH.get(s.kind, 10))
            node.create_subscription(classes[s.kind], s.topic,
                                     lambda m, s=s: s.receive(
                                         m, time.monotonic(), time.time()), qos)

        def look():
            for s in stats:
                s.see_publishers([
                    (i.topic_type, i.qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT,
                     f"{i.node_namespace.rstrip('/')}/{i.node_name}", bytes(i.endpoint_gid))
                    for i in node.get_publishers_info_by_topic(s.topic)])

        now = time.monotonic()
        deadline, next_look = now + seconds, now
        for s in stats:
            s.started = now
        while now < deadline:
            if now >= next_look:
                look()
                next_look = now + 0.5
            executor.spin_once(timeout_sec=min(0.1, deadline - now))
            now = time.monotonic()
        look()
        return time.monotonic()
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


def make_stats(cctv, observations, camera_ids, mission=None):
    checks = {'image': check_image, 'status': check_status, 'odom': check_odom,
              'stop_reason': check_stop_reason}
    if mission is not None:
        for kind, note in (('status', mission.status), ('odom', mission.odometry),
                           ('stop_reason', mission.stop_reason)):
            checks[kind] = lambda m, note=note, check=checks[kind]: (note(m), check(m))[1]
    out = []
    for topic, kind, reliability in streams(cctv, observations):
        check = checks.get(kind) or (
            lambda m, wanted=camera_ids[topic]: check_observations(m, wanted))
        out.append(StreamStats(topic, kind, reliability, check))
    return out


def _print_mission(m):
    v = m['summary']
    battery = '모름' if v['battery_percent'] is None else f"{v['battery_percent']:g} %"
    if v['battery_range']:
        battery += f" (점검 중 {v['battery_range']['min']:g}~{v['battery_range']['max']:g})"
    odom = v['odom'] and (f"{v['odom']['speed_mps']:g} m/s, {v['odom']['turn_radps']:g} rad/s, "
                          f"{'정지' if v['odom']['standstill'] else '움직임'}")
    print(f"  {'✓' if m['ok'] else '✗'} 임무 입력 (C A-link 기준, RobotStatus {m['samples']}개)")
    print(f"      배터리 {battery}, 충전 {v['charging']}  |  pose_valid {v['pose_valid']}, "
          f"x·y {v['pose_xy']}  |  session {v['sessions']}개")
    print(f"      정지 사유 status {v['stop_reason']}, /safety {v['direct_stop_reason']}  |  "
          f"odom {odom or '없음'}")
    for reason, n in m['unmet'].items():
        times = f' ({n}/{m["samples"]}회)' if n else ''
        print(f'      ✗ {reason}{times}: {UNMET_TEXT[reason]}')


def _print_distributed(d):
    print('  분산 통신 단서 (판정에 넣지 않음)')
    for s in d['streams']:
        age = s['stamp_age_sec']
        age = f"{age['min']:.2f}~{age['max']:.2f} s" if age else '모름'
        print(f"    {s['topic']}  {RECEPTION_TEXT[s['reception']]}  |  발행 노드 "
              f"{', '.join(s['publisher_nodes']) or '없음'}  |  PC 시각 - 메시지 시각 {age}")
        for gap in s['gaps']:
            seen = '발행자도 사라졌었음' if gap['publisher_vanished'] else '발행자는 계속 보였음'
            print(f"      ! {gap['start_sec']:g} s 부터 {gap['length_sec']:g} s 끊긴 뒤 복구, {seen}")
        for text in s['clues']:
            print(f'      ! {text}')
    values = {k: v for k, v in d['environment'].items() if v}
    values.setdefault('FASTDDS_BUILTIN_TRANSPORTS', '미설정')
    print(f"    환경 (이 프로세스) {', '.join(f'{k}={v}' for k, v in values.items())}")
    for text in d['clues']:
        print(f'    i {text}')
    print(f"    {d['note']}")


def _print(report):
    head = ''
    if 'mission_inputs' in report:
        head = (f" — 통신 {'OK' if report['link_ok'] else 'FAIL'}, 임무 입력 "
                f"{'OK' if report['mission_inputs']['ok'] else '미충족'}")
    print(f"[{report['verdict']}] Pi 입력 점검 {report['seconds']:g} s (읽기 전용){head}")
    for s in report['streams']:
        gap = '-' if s['max_gap_sec'] is None else f"{s['max_gap_sec']:.2f}"
        age = '-' if s['age_sec'] is None else f"{s['age_sec']:.2f}"
        print(f"  {'✓' if s['ok'] else '✗'} {s['topic']}  수신 {s['count']}  "
              f"발행자 {s['publishers']}  최대간격 {gap} s  마지막 {age} s 전")
        for text in s['problems']:
            print(f'      ✗ {text}')
        for text in s['warnings']:
            print(f'      ! {text}')
    if 'mission_inputs' in report:
        _print_mission(report['mission_inputs'])
    if 'distributed' in report:
        _print_distributed(report['distributed'])
    for hint in report['environment']['hints']:
        print(f'  i {hint}')
    if not report.get('link_ok', report['verdict'] == 'OK'):
        print('  i 발행자가 없으면: Pi 노드 실행 여부, 같은 ROS_DOMAIN_ID, 같은 시험망, '
              '방화벽을 차례로 확인하세요. 이 도구는 설정을 바꾸지 않습니다.')
    print(report['note'])


def _seconds(text):
    value = float(text)
    if not 2.0 <= value <= 60.0:
        raise argparse.ArgumentTypeError('2 ~ 60 초')
    return value


def take_stdout():
    """
    원래 표준 출력을 따로 쥐고, fd 1 은 이 프로세스가 끝날 때까지 표준 오류로 돌린다.

    Fast DDS 같은 네이티브 라이브러리가 fd 1 에 쓰는 로그가 --json 출력에 섞이지 않게 한다.
    """
    sys.stdout.flush()
    # 3 이상으로 복제한다. 표준 오류가 닫혀 있으면 os.dup 은 빈 2 번을 돌려줘 다시 섞인다.
    out = os.fdopen(fcntl.fcntl(1, fcntl.F_DUPFD_CLOEXEC, 3), 'w', encoding=sys.stdout.encoding,
                    errors=sys.stdout.errors)
    try:
        os.dup2(2, 1)
    except OSError:                             # 표준 오류가 닫혀 있으면 버린다
        null = os.open(os.devnull, os.O_WRONLY)
        os.dup2(null, 1)
    return out


def main(argv=None, collect=ros_collect, cli=False):
    """cli: 명령으로 실행됨. --json 이면 fd 1 을 바꾸므로 import 해서 부를 때는 쓰지 않는다."""
    ap = argparse.ArgumentParser(description='Pi 실시간 입력 점검 (읽기 전용)')
    ap.add_argument('--seconds', type=_seconds, default=8.0, help='수신 시간 2~60 (기본 8)')
    ap.add_argument('--json', action='store_true')
    ap.add_argument('--no-cctv', action='store_true', help='CCTV 영상·관측을 점검하지 않음')
    ap.add_argument('--include-observations', action='store_true', help='B 관측 토픽도 점검')
    ap.add_argument('--check-mission-inputs', action='store_true',
                    help='로봇 한 대의 값이 C 출동 입력(세션·pose·배터리·정지 사유)을 채우는지도 대조')
    ap.add_argument('--diagnose-distributed', action='store_true',
                    help='발행 노드·끊김과 복구·환경·시각 단서를 덧붙임 (판정은 그대로)')
    args = ap.parse_args(argv)
    out = take_stdout() if cli and args.json else None
    mission = MissionInputs() if args.check_mission_inputs else None
    try:
        camera_ids = expected_camera_ids() if args.include_observations else {}
        stats = make_stats(not args.no_cctv, args.include_observations, camera_ids, mission)
        end = collect(stats, args.seconds)
    except ImportError as error:
        print(f'실행할 수 없음: {error}\nsource /opt/ros/jazzy/setup.bash 와 저장소의 '
              'install/setup.bash 를 먼저 실행하세요.', file=sys.stderr)
        return 2
    except (ValueError, RuntimeError) as error:
        print(f'실행할 수 없음: {error}', file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        return 130
    results = [s.result(end) for s in stats]
    report = {
        'verdict': 'OK' if all(r['ok'] for r in results) else 'FAIL',
        'seconds': args.seconds,
        'streams': results,
        'environment': environment(os.environ),
        'note': ('OK 는 점검 시간 동안 입력이 들어왔다는 뜻일 뿐 실물 구동 허가가 아니다. '
                 f'끊김 기준 {MAX_AGE_SEC:g} s 는 C 임의, 다른 파트 미합의.'),
    }
    if mission is not None:
        status_ok = all(r['ok'] for r in results if r['topic'] == '/robot/status')
        report['link_ok'] = report['verdict'] == 'OK'
        report['mission_inputs'] = mission.result(status_ok)
        if not report['mission_inputs']['ok']:
            report['verdict'] = 'FAIL'
        report['note'] += (
            ' 임무 입력 대조는 a_link.py 의 해석(C 임의, 다른 파트 미합의)을 옮긴 것이다. 값을 낸 쪽이 '
            '실물 로봇인지는 알 수 없고(모의 A·Gazebo 도 같은 토픽과 모의 배터리를 낸다), 배터리 '
            '하한(팀 미정)·/nav/stalled·액션 서버·B 관측과 대상은 보지 않는다.')
    if args.diagnose_distributed:
        report['distributed'] = distributed(stats, end, os.environ)
    if args.json:
        print(json.dumps(report, ensure_ascii=False, indent=1), file=out, flush=True)
    else:
        _print(report)
    return 0 if report['verdict'] == 'OK' else 1


if __name__ == '__main__':
    sys.exit(main(cli=True))
