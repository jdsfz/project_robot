#!/usr/bin/env python3
"""
실물(real) C 임무 노드 설정 오프라인 사전 점검 — 읽기 전용, ROS·명령·네트워크 없음.

C 임의, 다른 파트 미합의. 이 도구가 통과시켜도 실물 구동 허가가 아니다. 현장 확인 항목
(A·B·D·팀 입력)은 늘 '미확인'으로 남겨 보고하고, 값을 지어내지 않는다.

하는 일
  1) YAML을 읽기만 한다(파일을 쓰지 않음). ros__parameters를 찾는다('/**' 또는 'mission_node').
  2) 노드가 시작할 때 하는 검사(a_link.startup_problems, dock_evidence.dock_of, 타입 검사,
     mission_bridge.receipt_timeout_problem·locker_problem)를 같은 코드로 다시 돌린다.
     ROS 없이 import 되는 순수 모듈만 쓴다.
  3) 그 위에 fail-closed 검사를 더한다: 자리표시 값(<...>, TODO, TBD, 미정 등), Gazebo 설정과
     같은 좌표(실물 입력 금지, C 상세설계서 3.3), 생존 신호 끄기, env/use_sim_time 오류,
     노드가 모르는 키(오타), 비었거나 공백이 든 토픽·액션 이름.
     PyYAML 과 ROS 가 다르게 읽어 노드가 시작하지 못하는 값도 막는다: null(ROS 는 문자열
     'null' 로 넘긴다), 정수와 실수가 섞인 배열(ROS 는 파일 해석에서 거부), bool 이 아닌 sim_loaded 등.
     P3-1 (C 임의, 다른 파트 미합의): 시뮬 전용 스위치·모의 입력·자동 승인은 노드와 launch 가 쓰는 것과
     같은 규칙(robot_mission.real_guard.problems)으로 막는다. 값이 false 여도 넣으면 안 되는 모의 입력
     (sim_battery, sim_sensors_ok, point_locker)도 오류다. --check-env 를 주면 이 셸의 시뮬 전환
     환경 변수(P2_GAZEBO 등)도 같은 규칙으로 본다 (기본은 보지 않는다: 점검하는 셸과 로봇의 셸이 다를 수 있다).
  4) 경고: [C 임의] 표시가 붙은 잠정 값, D TCP를 로컬 밖으로 열기, cancel_all 켜기 등.
     실물 노드는 로봇 밖에서 오는 요청 가운데 cancel·auto_off 만 실행한다 (onboard_control).
     D TCP 를 로컬 밖으로 열어도 그 경로로는 출동·승인·재개를 시킬 수 없다는 것을 경고에 적는다.
  5) 외부 입력(담당 A·B·D·팀)은 YAML로 확인할 수 없으므로 목록으로만 낸다.

현장 확인 기록 (--verified-points FILE, 선택. C 제안, 다른 파트 미합의)
  교실 지도(src/raspbot_bringup/maps/classroom.yaml·pgm)는 실측한 크기 8.45×7.75 m 와 배치로 만든
  Gazebo 교실에서 SLAM 으로 얻은 것이다(높이 2.6 m 는 미측정 기본값). 그래서 실물 지점의 좌표가
  Gazebo 설정과 같을 수 있다. 그 지점을 현장에서 확인했다는 기록을 주면, 기록과 설정이 정확히
  맞는 지점에 한해 3)의 'Gazebo 값과 같다' 오류만 면제한다. ROS 파라미터 파일과 따로 두는 JSON 이다.
    {"map_version": "<sim_map_version 과 같은 값>", "map_frame": "map", "frame_verified": true,
     "evidence": "<현장 확인 기록 ID 또는 경로>",
     "points": {"point_base": [x, y, yaw], "point_handover": [x, y, yaw], "dock_point": [x, y]}}
  points 에는 확인한 지점만 적는다. 면제 조건: map_version 이 sim_map_version 과, map_frame 이
  설정의 map_frame 과 글자까지 같고, frame_verified 가 true 이고(지도 축·원점이 실제 교실과 맞음을
  확인), evidence 가 비어 있지 않고, 지점 이름과 좌표 전체(yaw 포함)가 설정과 같다.
  기록을 줬는데 형식 오류·중복 키·자리표시 값·불일치·빈 points·모르는 지점·빠진 항목이 하나라도
  있으면 FAIL 이고 아무것도 면제하지 않는다. 기록을 주지 않으면 전과 똑같이 막는다.
  다른 검사, 경고, 현장 확인 목록은 기록이 있어도 줄지 않는다.
  이 도구는 사람이 적은 기록과 설정을 맞대어 볼 뿐이다. 현장 확인이 실제로 있었는지, 배포할 지도
  버전이 맞는지는 검증하지 못한다. 실물 구동 허가가 아니다.

판정: 오류가 하나라도 있으면 FAIL(종료 코드 1). --strict 이면 경고도 FAIL.
오류가 없어도 결과는 'OFFLINE_OK'일 뿐이고, 현장 확인 목록이 남는다.

한계: ROS 의 파라미터 파일 해석기를 쓰지 않고 PyYAML 로 읽는다. 위에 적은 차이만 따로 막았을 뿐
ROS 가 이 파일을 읽을 수 있는지, 노드가 실제로 시작하는지는 보증하지 않는다. 반대로 지나치게
막는 경우도 있다: 1.5e9 는 ROS 에서는 실수지만 PyYAML 은 문자열로 읽어(지수에 부호가 없음)
ns 값 자리에서는 FAIL 이 된다. 1500000000 이나 1.5e+9 로 적는다.

사용: python3 tools/c_link_eval/real_preflight.py [--yaml 경로] [--json] [--strict]
                                                   [--verified-points 기록.json] [--check-env]
"""

import argparse
from dataclasses import asdict
import json
import math
import os
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[2]
PKG = ROOT / 'src' / 'robot_mission'
DEFAULT_YAML = PKG / 'config' / 'mission.real.yaml'
GAZEBO_YAMLS = (PKG / 'config' / 'mission.gazebo.yaml',
                PKG / 'config' / 'mission.gazebo_demo.yaml')
NODE_SOURCE = PKG / 'robot_mission' / 'mission_node.py'

if str(PKG) not in sys.path:
    sys.path.insert(0, str(PKG))

from robot_mission import (  # noqa: E402,I100  (ROS 없음)
    a_link, dock_evidence, onboard_control, real_guard)
from robot_mission.mission_bridge import (  # noqa: E402
    locker_problem, receipt_timeout_problem, SimConfig)
import yaml  # noqa: E402,I100

# mission_node.py 의 상수와 같아야 한다 (그 파일은 rclpy를 import 하므로 읽지 않고 값만 맞춘다).
# test_real_preflight.py 가 소스와 같은지 확인한다.
GUARDED = ('handover_point', 'map_version', 'config_version')
EXPLICIT = ('loaded', 'min_battery', 'frame_timeout_ns', 'response_timeout_ns',
            'stop_timeout_ns')
FROM_A = ('battery', 'sensors_ok')
# 노드가 bool 기본값으로 선언하는 파라미터 (sim_* 는 SimConfig 기본값의 타입으로 따로 찾는다).
BOOL_KEYS = ('cctv_dispatch', 'demo_approve_once', 'cancel_all_on_unknown_goal', 'heartbeat_enable',
             'd_tcp_enable', 'use_sim_time')

PLACEHOLDER = re.compile(
    r'^\s*<.*>\s*$|\b(TODO|TBD|FIXME|XXX|CHANGEME)\b|미정|실측\s*필요|입력\s*필요',
    re.IGNORECASE)
PROVISIONAL_TAG = re.compile(r'\[C 임의|\[C 제안')
LOOPBACK = ('127.0.0.1', 'localhost', '::1')
# 현장 확인 기록(--verified-points)에 적을 수 있는 지점과 좌표 개수. C 제안, 다른 파트 미합의.
VERIFIABLE = {'point_base': 3, 'point_handover': 3, 'dock_point': 2}
RECORD_KEYS = ('map_version', 'map_frame', 'frame_verified', 'evidence', 'points')
RECORD_NOTE = ('현장 확인 기록은 사람이 적은 기록과 설정을 맞대어 본 것뿐이다. 현장 확인이 실제로 '
               '있었는지, 배포할 지도 버전이 맞는지는 이 도구가 검증하지 못한다. 실물 구동 허가가 아니다. '
               'C 제안, 다른 파트 미합의.')

# 현장(외부) 확인 항목. YAML로 확인할 수 없으므로 늘 '미확인'으로 낸다. 값은 적지 않는다.
# (담당, 항목, 근거 요청 번호)
EXTERNAL = (
    ('A', '실물에 배포할 지도와 버전 표기 확정 → sim_map_version '
          '(교실 지도 classroom.yaml·pgm 은 실측 8.45×7.75 m·배치 기반 Gazebo SLAM 지도, 높이는 미측정)',
     'C-A4'),
    ('A', '지도 map 축·원점과 실제 교실의 정합, 실제 대기점 point_base 확인', 'C-A4'),
    ('A·운영자', '실제 인계점 point_handover와 ID(sim_handover_point) 확인', 'C-A4, C-A2'),
    ('A', 'Nav2 액션 이름·map 프레임·namespace·ROS_DOMAIN_ID (실물 구성)', 'C-A4 #1, C-A5'),
    ('A', '/odom 실물 출처와 정지 판정 문턱(stop_speed_mps·stop_turn_radps·stop_hold_sec) 실측',
     'C-A1 #4, C-A4 #2'),
    ('A', '취소→결과, 결과→정지 시간 실측 → sim_response_timeout_ns·sim_stop_timeout_ns', 'C-A1 #4'),
    ('A', 'mission_watchdog 실물에서 켜기(실물 기본 꺼짐)와 /mission/heartbeat 맞물림 확인',
     'C-A3.3'),
    ('A', '/robot/status 형식(RobotStatus) 합의와 status_timeout_sec', 'C-A1 #1, #6, OPEN-07'),
    ('A', '비상정지 상태·해제 뒤 재개 규칙', 'C-A9'),
    ('A', '실제 충전 위치(dock_point·dock_radius_m) 확인과 충전 신호 의미', 'C-A6'),
    ('A', '다른 노드가 goal을 보내지 않는다는 확인(cancel_all_on_unknown_goal)', 'C-A1 #9'),
    ('B', '실물 카메라 B 관측 주기·지연 측정 → sim_frame_timeout_ns', 'C-B1 #4'),
    ('B', 'CCTV 연동: 현재 미연동(로봇 카메라만). 연동 전에는 CCTV 기반 출동 시험 없음', '—'),
    ('B·팀',
     f'온보드 판단: {onboard_control.CCTV_TOPIC} 영상이 '
     f'{onboard_control.CCTV_TIMEOUT_NS / 1e9:g} s 끊기거나 인터넷이 끊기면 모든 출동을 막고 '
     '대기점으로 돌아간다. 영상이 오지 않으면 출동하지 않는다. 토픽 이름·시간·대기점 반경은 '
     '코드 상수([C 임의], 다른 파트 미합의)이고 실물 주기를 재지 않았다', '—'),
    ('팀',
     '실물 명령 경로: cancel·auto_off 외 요청은 로봇 안에서만 실행된다 '
     '(ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST 인 ROS 서비스, loopback 에 연 d_tcp). '
     '운영 망 구성과 로봇 옆 조작 방법 확인 ([C 임의], 다른 파트 미합의)', '—'),
    ('D', 'D 화면 위치·망 구성과 TCP 전문 합의(d_tcp_*), 인증 없음 확인', 'C-D1.6'),
    ('팀', '출동 배터리 하한 sim_min_battery', 'OPEN-08'),
    ('팀', '적재 확인 수단 → sim_loaded', '협업요청'),
    ('팀', '자동 모드 재출동 제한(sim_redispatch_ns·sim_auto_cooldown_ns)', 'OPEN-08'),
    ('팀', '이 설정 파일 버전 → sim_config_version', '—'),
)


def node_parameter_names(source=NODE_SOURCE):
    """mission_node.py 가 선언하는 파라미터 이름 (소스를 읽기만 한다)."""
    text = Path(source).read_text(encoding='utf-8')
    names = set(re.findall(r"declare\('([A-Za-z0-9_]+)'", text))
    names |= {'sim_' + n for n in asdict(SimConfig())}
    names |= {'point_' + n for n in a_link.POINTS}
    names |= {'use_sim_time'}
    return names


def load_parameters(path):
    """YAML 을 읽어 (파라미터 dict, 원문 줄 목록) 을 돌려준다. 실패하면 ValueError."""
    text = Path(path).read_text(encoding='utf-8')
    try:
        doc = yaml.safe_load(text)
    except yaml.YAMLError as error:
        raise ValueError(f'YAML 해석 실패: {error}') from error
    if not isinstance(doc, dict):
        raise ValueError('YAML 최상위가 mapping 이 아니다')
    found = [(k, v) for k, v in doc.items()
             if k in ('/**', 'mission_node', '/mission_node') and isinstance(v, dict)]
    if len(found) != 1 or not isinstance(found[0][1].get('ros__parameters'), dict):
        raise ValueError("'/**' 또는 'mission_node' 아래 ros__parameters 가 정확히 하나 있어야 한다")
    return dict(found[0][1]['ros__parameters']), text.splitlines()


def provisional_keys(lines):
    """같은 줄 주석에 [C 임의]/[C 제안] 이 붙은 키 (주석 처리된 줄은 제외)."""
    out = []
    for line in lines:
        body = line.split('#', 1)
        if len(body) < 2 or not PROVISIONAL_TAG.search(body[1]):
            continue
        m = re.match(r'^\s+([A-Za-z0-9_]+)\s*:', body[0])
        if m:
            out.append(m.group(1))
    return out


def _gazebo_points(paths):
    pts = {}
    for p in paths:
        try:
            params, _ = load_parameters(p)
        except (OSError, ValueError):
            continue
        for key in ('point_base', 'point_handover', 'dock_point'):
            if params.get(key) is not None:
                pts.setdefault(key, []).append((Path(p).name, params[key]))
    return pts


def _same_point(a, b, tol=1e-6):
    """x, y 가 같으면 같은 위치로 본다 (yaw 만 바꿔 옮긴 Gazebo 좌표도 잡는다)."""
    try:
        return all(abs(float(x) - float(y)) <= tol for x, y in zip(a[:2], b[:2]))
    except (TypeError, ValueError):
        return False


def _placeholder(value):
    if isinstance(value, str):
        return bool(PLACEHOLDER.search(value))
    if isinstance(value, (list, tuple)):
        return any(_placeholder(v) for v in value)
    return False


def gazebo_duplicates(params, paths=GAZEBO_YAMLS):
    """[(키, Gazebo 설정 파일 이름)]: 좌표 x, y 가 Gazebo 설정과 같은 지점."""
    return [(key, source) for key, seen in _gazebo_points(paths).items()
            for source, value in seen
            if params.get(key) is not None and _same_point(params[key], value)]


def _coords(value, count):
    """
    정수·유한한 실수 count 개의 목록이면 그 값의 튜플, 아니면 None (bool·문자열은 수가 아니다).

    정수를 실수로 바꾸지 않는다: 큰 정수도 넘치지 않고, 튜플끼리 == 로 값을 정확히 견준다 (0 == 0.0).
    """
    if (not isinstance(value, list) or len(value) != count
            or not all(type(v) is int or (type(v) is float and math.isfinite(v)) for v in value)):
        return None
    return tuple(value)


def _unique_keys(pairs):
    out = {}
    for key, value in pairs:
        if key in out:
            raise ValueError(f'같은 키가 두 번 나온다: {key}')
        out[key] = value
    return out


def _no_constant(name):
    raise ValueError(f'{name} 은 쓸 수 없다')


def verified_points_problems(path, params):
    """
    현장 확인 기록을 읽어 (문제 목록, 설정과 맞은 지점 이름 목록) 을 돌려준다.

    문제가 하나라도 있으면 맞은 지점은 늘 [] 다 (하나도 면제하지 않는다). 파일을 읽기만 한다.
    """
    try:
        doc = json.loads(Path(path).read_text(encoding='utf-8'),
                         object_pairs_hook=_unique_keys, parse_constant=_no_constant)
    except RecursionError:
        return ['읽기 실패: 중첩이 너무 깊다'], []
    except (OSError, ValueError) as error:
        return [f'읽기 실패: {error}'], []
    if not isinstance(doc, dict):
        return ['최상위가 JSON 객체가 아니다'], []
    out = [f'모르는 항목 {k}' for k in sorted(set(doc) - set(RECORD_KEYS))]
    out += [f'{k} 항목이 없다' for k in RECORD_KEYS if k not in doc]
    for key, ours in (('map_version', params.get('sim_map_version')),
                      ('map_frame', params.get('map_frame', 'map'))):
        value = doc.get(key)
        if key not in doc:
            continue
        if not isinstance(value, str) or not value.strip() or _placeholder(value):
            out.append(f'{key} 는 비어 있지 않은 글이어야 한다(자리표시 값 불가): {value!r}')
        elif value != ours:
            out.append(f'{key} {value!r} 가 설정의 값 {ours!r} 과 다르다')
    if 'frame_verified' in doc and doc['frame_verified'] is not True:
        out.append('frame_verified 가 true 가 아니다 (지도 축·원점이 실제 교실과 맞는지 확인한 뒤 '
                   f'true 로 적는다): {doc["frame_verified"]!r}')
    evidence = doc.get('evidence')
    if 'evidence' in doc and (not isinstance(evidence, str) or not evidence.strip()
                              or _placeholder(evidence)):
        out.append(f'evidence 는 현장 확인 기록의 ID 나 경로여야 한다(빈 값·자리표시 값 불가): {evidence!r}')
    points = doc.get('points')
    if 'points' in doc and (not isinstance(points, dict) or not points):
        out.append('points 는 확인한 지점을 하나 이상 담은 객체여야 한다')
        points = {}
    for name, value in sorted((points or {}).items()):
        count = VERIFIABLE.get(name)
        if count is None:
            out.append(f'points 에 모르는 지점 {name} ({", ".join(VERIFIABLE)} 만 가능)')
            continue
        recorded = _coords(value, count)
        if recorded is None:
            out.append(f'points.{name} 은 유한한 수 {count} 개여야 한다: {value!r}')
        elif recorded != _coords(params.get(name), count):
            out.append(f'points.{name} {value!r} 가 설정의 {name} {params.get(name)!r} 과 다르다')
    return out, ([] if out else sorted(points))


def check(params, lines=(), *, gazebo_paths=GAZEBO_YAMLS, known=None, verified=(),
          environ=None):
    """
    오류·경고 목록을 돌려준다. 아무것도 쓰거나 보내지 않는다.

    verified: 현장 확인 기록과 맞은 지점 이름. 그 지점의 Gazebo 좌표 중복 오류만 내지 않는다.
    environ: 시뮬 전환 환경 변수를 볼 환경(예: os.environ). None 이면 보지 않는다.
    """
    errors, warnings = [], []
    known = node_parameter_names() if known is None else known

    for key in sorted(set(params) - known):
        errors.append(f'노드가 모르는 키 {key} (오타면 그 값은 무시되고 기본값이 쓰인다)')
    for key, value in sorted(params.items()):
        if _placeholder(value):
            errors.append(f'{key} 가 자리표시 값이다: {value!r}')

    # PyYAML 과 ROS 가 다르게 읽는 값 (ROS 해석기를 흉내 내지 않고 이 두 가지만 막는다).
    #   null: PyYAML 은 None(=안 넣음)으로 읽지만 ROS 는 문자열 'null' 을 노드에 넘긴다.
    #   정수·실수가 섞인 배열: PyYAML 은 읽지만 ROS 는 파일 해석에서 거부한다.
    defaults = asdict(SimConfig())
    bool_keys = set(BOOL_KEYS) | {'sim_' + n for n, d in defaults.items() if isinstance(d, bool)}
    for key, value in sorted(params.items()):
        if value is None and key not in bool_keys:   # bool 키는 아래 'must be true or false'
            errors.append(f'{key} 가 null 이다: ROS 는 null 을 값으로 읽지 않는다 '
                          '(키를 지우거나 값을 넣는다)')
        if isinstance(value, list) and {int, float} <= {type(v) for v in value}:
            errors.append(f'{key} 에 정수와 실수가 섞여 있다: ROS 는 원소 타입이 같은 배열만 '
                          f'읽는다 (모두 실수로 적는다), got {value!r}')
    # 토픽 이름이 비었거나 공백이 들어 있으면(가운데 포함) 노드는 구독·발행을 만들다 예외로
    # 끝난다 (StartRefused 가 아님). 그 밖의 ROS 이름 규칙은 보지 않는다.
    #   nav_action(액션 이름)도 같다. 비어 있는 nav_action 은 아래 startup_problems 가 막으므로
    #   여기서는 글자가 있는데 공백이 낀 경우만 본다 (같은 오류를 두 번 내지 않게).
    for key in sorted(k for k in params if k.endswith('_topic') and k in known):
        value = params[key]
        if value is not None and not (isinstance(value, str) and value
                                      and not any(c.isspace() for c in value)):
            errors.append(f'{key} must not be empty or contain whitespace, got {value!r}')
    value = params.get('nav_action')
    if isinstance(value, str) and value.strip() and any(c.isspace() for c in value):
        errors.append(f'nav_action must not be empty or contain whitespace, got {value!r}')

    env = params.get('env')
    if env != 'real':
        errors.append(f"env 는 'real' 이어야 한다: {env!r}")
    if params.get('heartbeat_enable', True) is not True:
        errors.append('heartbeat_enable 이 true 가 아니다: A watchdog 생존 신호를 끄면 안 된다')

    # 노드 시작 검사와 같은 코드 (mission_node.__init__ 의 순서를 따른다).
    config = {n: a_link.coerce(d, params.get('sim_' + n, d)) for n, d in defaults.items()}
    for name, default in defaults.items():   # 노드 declare() 와 같은 규칙: 'false' 문자열·1·null 거부
        if (isinstance(default, bool) and 'sim_' + name in params
                and not isinstance(config[name], bool)):
            errors.append(f'sim_{name} must be true or false, got {config[name]!r}')
    for name in ('redispatch_ns', 'auto_cooldown_ns', 'receipt_grace_ns'):
        v = config[name]
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v < 0:
            errors.append(f'sim_{name} must be a number >= 0, got {v!r}')
    # 시뮬 전용 설정: 노드(MissionNode.__init__)가 부르는 함수를 같은 순서로 그대로 부른다.
    #   sim_frame_receipt_timeout_ns 는 Gazebo 시연 전용, sim_locker_enabled 는 모의·Gazebo 전용이라
    #   env=real 에서는 거부된다. sim_load_timeout_ns 는 보관함이 꺼져 있어도 양의 정수여야 한다.
    sim_config = SimConfig(**config)
    check_env = env if env in a_link.ENVS else 'real'
    for problem in (receipt_timeout_problem(check_env, sim_config),
                    locker_problem(check_env, sim_config)):
        if problem and problem not in errors:
            errors.append(problem)
    for name in BOOL_KEYS:
        if name in params and not isinstance(params[name], bool):
            errors.append(f'{name} must be true or false, got {params[name]!r}')
    port = params.get('d_tcp_port', 8765)
    if not isinstance(port, int) or isinstance(port, bool) or not 0 <= port <= 65535:
        errors.append(f'd_tcp_port must be 0..65535, got {port!r}')
    _, dock_problem = dock_evidence.dock_of(params.get('dock_point'), params.get('dock_radius_m'))
    if dock_problem:
        errors.append(dock_problem)
    num = lambda k, d: a_link.coerce(d, params.get(k, d))  # noqa: E731
    errors += a_link.startup_problems(
        check_env,
        sim_defaults=[n for n in GUARDED if config[n] == defaults[n]],
        sim_unset=[n for n in EXPLICIT if 'sim_' + n not in params],
        points={n: params.get('point_' + n) for n in a_link.POINTS},
        map_frame=params.get('map_frame', 'map'),
        nav_action=params.get('nav_action', '/navigate_to_pose'),
        status_timeout_sec=num('status_timeout_sec', 2.0),
        stop_speed_mps=num('stop_speed_mps', 0.02), stop_hold_sec=num('stop_hold_sec', 0.5),
        stop_turn_radps=num('stop_turn_radps', 0.05),
        use_sim_time=params.get('use_sim_time', False),
        demo_approve_once=params.get('demo_approve_once', False))

    if 'db_path' not in params:
        warnings.append('db_path 미지정. 실물 실행 시 영구 DB 절대 경로 인자 필요')
    # 실물에서 더 막는 것.
    lb = config['min_battery']
    if 'sim_min_battery' in params and not (isinstance(lb, (int, float))
                                            and not isinstance(lb, bool) and 0 < lb <= 1):
        errors.append(f'sim_min_battery 는 0 초과 1 이하여야 한다: {lb!r}')
    # P3-1: 시뮬 전용 스위치·모의 입력·자동 승인. 노드(MissionNode.__init__)와 launch 가 부르는
    #   함수를 그대로 부른다. 위에서 같은 키로 이미 낸 오류는 다시 내지 않는다.
    errors += real_guard.unseen(real_guard.problems(real_guard.REAL, params, environ), errors)

    for name in ('frame_timeout_ns', 'response_timeout_ns', 'stop_timeout_ns'):
        v = config[name]
        if 'sim_' + name in params and (isinstance(v, bool) or not isinstance(v, int) or v <= 0):
            errors.append(f'sim_{name} 는 양의 정수(ns)여야 한다: {v!r}')
    for key, source in gazebo_duplicates(params, gazebo_paths):
        if key not in verified:
            errors.append(f'{key} 가 {source} 의 Gazebo 값과 같다 (실물 입력 금지, C 상세설계서 3.3)')

    # 경고: 막지는 않지만 실물 전에 정해야 하는 것.
    if params.get('cancel_all_on_unknown_goal') is True:
        warnings.append('cancel_all_on_unknown_goal=true: A 동의(C-A1 #9) 확인 필요')
    host = params.get('d_tcp_host', '127.0.0.1')
    if params.get('d_tcp_enable') is True and host not in LOOPBACK:
        warnings.append(
            f"d_tcp 를 {params.get('d_tcp_host')} 로 연다: 인증·암호화 없음, 시험망만. "
            '실물에서는 이 경로의 요청 가운데 cancel·auto_off 만 실행한다 '
            '(출동·승인·재개 등은 remote_blocked 로 거부, [C 임의])')
    if params.get('dock_point') is None:
        warnings.append('dock_point 미설정: 도킹 도착은 unset 으로만 보인다 (C-A6)')
    for key in provisional_keys(lines):
        warnings.append(f'{key}: [C 임의/제안] 잠정 값, 다른 파트 미합의')

    return errors, warnings


def report(path, *, strict=False, verified_points=None, environ=None):
    """
    점검 결과를 dict 로 돌려준다.

    verified_points: 현장 확인 기록 JSON 경로(선택). 주지 않으면 결과의 모양과 내용이 전과 같다.
    environ: 시뮬 전환 환경 변수를 볼 환경(선택, check 참고). 주지 않으면 보지 않는다.
    """
    record = None
    try:
        params, lines = load_parameters(path)
    except (OSError, ValueError) as error:
        errors, warnings = [f'읽기 실패: {error}'], []
        if verified_points is not None:
            record = {'file': str(verified_points), 'matched': [], 'gazebo_exempted': [],
                      'note': RECORD_NOTE}
    else:
        problems, matched = ([], []) if verified_points is None else \
            verified_points_problems(verified_points, params)
        errors, warnings = check(params, lines, verified=matched, environ=environ)
        errors += [f'현장 확인 기록: {problem}' for problem in problems]
        if verified_points is not None:
            exempted = sorted({key for key, _ in gazebo_duplicates(params)} & set(matched))
            record = {'file': str(verified_points), 'matched': matched,
                      'gazebo_exempted': exempted, 'note': RECORD_NOTE}
    failed = bool(errors) or (strict and bool(warnings))
    result = _result(path, failed, errors, warnings)
    if record is not None:
        result['verified_points'] = record
    return result


def _result(path, failed, errors, warnings):
    return {
        'yaml': str(path),
        'verdict': 'FAIL' if failed else 'OFFLINE_OK',
        'note': ('OFFLINE_OK 도 실물 구동 허가가 아니다. 현장 확인 항목이 모두 끝나야 한다. '
                 'C 임의, 다른 파트 미합의.'),
        'errors': errors, 'warnings': warnings,
        'external_unverified': [{'owner': o, 'item': i, 'ref': r} for o, i, r in EXTERNAL],
    }


def _print(result):
    print(f"[{result['verdict']}] {result['yaml']}")
    print(f"오류 {len(result['errors'])}건")
    for e in result['errors']:
        print(f'  ✗ {e}')
    print(f"경고 {len(result['warnings'])}건")
    for w in result['warnings']:
        print(f'  ! {w}')
    record = result.get('verified_points')
    if record is not None:
        print(f"현장 확인 기록 {record['file']}")
        print(f"  i 설정과 맞은 지점: {', '.join(record['matched']) or '없음'}")
        print(f"  i Gazebo 좌표 중복 오류를 면제한 지점: {', '.join(record['gazebo_exempted']) or '없음'}")
        print(f"  i {record['note']}")
    print(f"현장 확인(미확인) {len(result['external_unverified'])}건")
    for x in result['external_unverified']:
        print(f"  ? [{x['owner']}] {x['item']} ({x['ref']})")
    print(result['note'])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('--yaml', default=str(DEFAULT_YAML))
    ap.add_argument('--json', action='store_true')
    ap.add_argument('--strict', action='store_true', help='경고도 실패로 본다')
    ap.add_argument('--verified-points', metavar='FILE', default=None,
                    help='현장 확인 기록 JSON(선택, C 제안). 기록과 설정이 정확히 맞는 지점만 '
                         "'Gazebo 값과 같다' 오류를 면제한다. 기록에 문제가 있으면 FAIL. "
                         '형식은 파일 머리말 참고. 현장 인증이나 구동 허가가 아니다')
    ap.add_argument('--check-env', action='store_true',
                    help='이 셸의 시뮬 전환 환경 변수('
                         + ', '.join(real_guard.SIM_ENVIRON) + ')도 오류로 본다 (P3-1, C 임의)')
    args = ap.parse_args(argv)
    result = report(args.yaml, strict=args.strict, verified_points=args.verified_points,
                    environ=os.environ if args.check_env else None)
    if args.json:
        print(json.dumps(result, ensure_ascii=False, indent=1))
    else:
        _print(result)
    return 1 if result['verdict'] == 'FAIL' else 0


if __name__ == '__main__':
    sys.exit(main())
