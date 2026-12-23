#!/usr/bin/env python3
"""
Pi 실시간 입력 점검 — 읽기 전용 (구독만 함, 명령·서비스·액션·저장 없음).

C 임의, 다른 파트 미합의. 통과해도 실물 구동 허가가 아니다. 임무 노드와 따로 실행한다.
영상은 JPEG 앞뒤 표식만 보고 버린다 (풀지도, 저장하지도, 로그에 남기지도 않음).

사용 (ROS 와 저장소 install 을 source 한 터미널에서):
  python3 tools/c_link_eval/pi_link_check.py --seconds 8 [--json] [--no-cctv]
                                             [--include-observations]

종료 코드: 0 = 모든 입력 정상, 1 = 누락·끊김·잘못된 값, 2 = 실행할 수 없음(환경·설정).
"""

import argparse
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

    def receive(self, msg, now):
        if self.last is not None:
            self.max_gap = max(self.max_gap or 0.0, now - self.last)
        else:
            self.first = now
        self.last = now
        self.count += 1
        errors, warnings = self.check(msg)
        self.invalid += bool(errors)
        for found, table in ((errors, self.errors), (warnings, self.warnings)):
            for text in found:
                if text in table or len(table) < 8:       # 값이 계속 바뀌어도 늘지 않게
                    table[text] = table.get(text, 0) + 1

    def see_publishers(self, infos):
        """infos: (타입 이름, best_effort 여부) 목록."""
        self.publishers = len(infos)
        self.max_publishers = max(self.max_publishers, len(infos))
        for type_name, best_effort in infos:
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
                                     lambda m, s=s: s.receive(m, time.monotonic()), qos)

        def look():
            for s in stats:
                s.see_publishers([
                    (i.topic_type, i.qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT)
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


def make_stats(cctv, observations, camera_ids):
    checks = {'image': check_image, 'status': check_status, 'odom': check_odom,
              'stop_reason': check_stop_reason}
    out = []
    for topic, kind, reliability in streams(cctv, observations):
        check = checks.get(kind) or (
            lambda m, wanted=camera_ids[topic]: check_observations(m, wanted))
        out.append(StreamStats(topic, kind, reliability, check))
    return out


def _print(report):
    print(f"[{report['verdict']}] Pi 입력 점검 {report['seconds']:g} s (읽기 전용)")
    for s in report['streams']:
        gap = '-' if s['max_gap_sec'] is None else f"{s['max_gap_sec']:.2f}"
        age = '-' if s['age_sec'] is None else f"{s['age_sec']:.2f}"
        print(f"  {'✓' if s['ok'] else '✗'} {s['topic']}  수신 {s['count']}  "
              f"발행자 {s['publishers']}  최대간격 {gap} s  마지막 {age} s 전")
        for text in s['problems']:
            print(f'      ✗ {text}')
        for text in s['warnings']:
            print(f'      ! {text}')
    for hint in report['environment']['hints']:
        print(f'  i {hint}')
    if report['verdict'] != 'OK':
        print('  i 발행자가 없으면: Pi 노드 실행 여부, 같은 ROS_DOMAIN_ID, 같은 시험망, '
              '방화벽을 차례로 확인하세요. 이 도구는 설정을 바꾸지 않습니다.')
    print(report['note'])


def _seconds(text):
    value = float(text)
    if not 2.0 <= value <= 60.0:
        raise argparse.ArgumentTypeError('2 ~ 60 초')
    return value


def main(argv=None, collect=ros_collect):
    ap = argparse.ArgumentParser(description='Pi 실시간 입력 점검 (읽기 전용)')
    ap.add_argument('--seconds', type=_seconds, default=8.0, help='수신 시간 2~60 (기본 8)')
    ap.add_argument('--json', action='store_true')
    ap.add_argument('--no-cctv', action='store_true', help='CCTV 영상·관측을 점검하지 않음')
    ap.add_argument('--include-observations', action='store_true', help='B 관측 토픽도 점검')
    args = ap.parse_args(argv)
    try:
        camera_ids = expected_camera_ids() if args.include_observations else {}
        stats = make_stats(not args.no_cctv, args.include_observations, camera_ids)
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
    if args.json:
        print(json.dumps(report, ensure_ascii=False, indent=1))
    else:
        _print(report)
    return 0 if report['verdict'] == 'OK' else 1


if __name__ == '__main__':
    sys.exit(main())
