#!/usr/bin/env python3
"""
실물(real) C 임무 노드 설정 오프라인 사전 점검 — 읽기 전용, ROS·명령·네트워크 없음.

C 임의, 다른 파트 미합의. 이 도구가 통과시켜도 실물 구동 허가가 아니다. 현장 확인 항목
(A·B·D·팀 입력)은 늘 '미확인'으로 남겨 보고하고, 값을 지어내지 않는다.

하는 일
  1) YAML을 읽기만 한다(파일을 쓰지 않음). ros__parameters를 찾는다('/**' 또는 'mission_node').
  2) 노드가 시작할 때 하는 검사(a_link.startup_problems, dock_evidence.dock_of, 타입 검사)를
     같은 코드로 다시 돌린다. ROS 없이 import 되는 순수 모듈만 쓴다.
  3) 그 위에 fail-closed 검사를 더한다: 자리표시 값(<...>, TODO, TBD, 미정 등), Gazebo 설정과
     같은 좌표(실물 입력 금지, C 상세설계서 3.3), 생존 신호 끄기, env/use_sim_time 오류,
     노드가 모르는 키(오타).
  4) 경고: [C 임의] 표시가 붙은 잠정 값, D TCP를 로컬 밖으로 열기, cancel_all 켜기 등.
  5) 외부 입력(담당 A·B·D·팀)은 YAML로 확인할 수 없으므로 목록으로만 낸다.

판정: 오류가 하나라도 있으면 FAIL(종료 코드 1). --strict 이면 경고도 FAIL.
오류가 없어도 결과는 'OFFLINE_OK'일 뿐이고, 현장 확인 목록이 남는다.

사용: python3 tools/c_link_eval/real_preflight.py [--yaml 경로] [--json] [--strict]
"""

import argparse
from dataclasses import asdict
import json
import math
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

from robot_mission import a_link, dock_evidence  # noqa: E402,I100  (ROS 없이 import 됨)
from robot_mission.mission_bridge import SimConfig  # noqa: E402
import yaml  # noqa: E402,I100

# mission_node.py 의 상수와 같아야 한다 (그 파일은 rclpy를 import 하므로 읽지 않고 값만 맞춘다).
# test_real_preflight.py 가 소스와 같은지 확인한다.
GUARDED = ('handover_point', 'map_version', 'config_version')
EXPLICIT = ('loaded', 'min_battery', 'frame_timeout_ns', 'response_timeout_ns',
            'stop_timeout_ns')
FROM_A = ('battery', 'sensors_ok')

PLACEHOLDER = re.compile(
    r'^\s*<.*>\s*$|\b(TODO|TBD|FIXME|XXX|CHANGEME)\b|미정|실측\s*필요|입력\s*필요',
    re.IGNORECASE)
PROVISIONAL_TAG = re.compile(r'\[C 임의|\[C 제안')
LOOPBACK = ('127.0.0.1', 'localhost', '::1')

# 현장(외부) 확인 항목. YAML로 확인할 수 없으므로 늘 '미확인'으로 낸다. 값은 적지 않는다.
# (담당, 항목, 근거 요청 번호)
EXTERNAL = (
    ('A', '실물 지도 파일과 해시 → sim_map_version', 'C-A4'),
    ('A', '실물 지도의 대기점 point_base 실측', 'C-A4'),
    ('A·운영자', '실물 인계점 point_handover와 ID(sim_handover_point)', 'C-A4, C-A2'),
    ('A', 'Nav2 액션 이름·map 프레임·namespace·ROS_DOMAIN_ID (실물 구성)', 'C-A4 #1, C-A5'),
    ('A', '/odom 실물 출처와 정지 판정 문턱(stop_speed_mps·stop_turn_radps·stop_hold_sec) 실측',
     'C-A1 #4, C-A4 #2'),
    ('A', '취소→결과, 결과→정지 시간 실측 → sim_response_timeout_ns·sim_stop_timeout_ns', 'C-A1 #4'),
    ('A', 'mission_watchdog 실물에서 켜기(실물 기본 꺼짐)와 /mission/heartbeat 맞물림 확인',
     'C-A3.3'),
    ('A', '/robot/status 형식(RobotStatus) 합의와 status_timeout_sec', 'C-A1 #1, #6, OPEN-07'),
    ('A', '비상정지 상태·해제 뒤 재개 규칙', 'C-A9'),
    ('A', '충전 위치(dock_point·dock_radius_m)와 충전 신호 의미', 'C-A6'),
    ('A', '다른 노드가 goal을 보내지 않는다는 확인(cancel_all_on_unknown_goal)', 'C-A1 #9'),
    ('B', '실물 카메라 B 관측 주기·지연 측정 → sim_frame_timeout_ns', 'C-B1 #4'),
    ('B', 'CCTV 연동: 현재 미연동(로봇 카메라만). 연동 전에는 CCTV 기반 출동 시험 없음', '—'),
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


def check(params, lines=(), *, gazebo_paths=GAZEBO_YAMLS, known=None):
    """오류·경고 목록과 판정을 돌려준다. 아무것도 쓰거나 보내지 않는다."""
    errors, warnings = [], []
    known = node_parameter_names() if known is None else known

    for key in sorted(set(params) - known):
        errors.append(f'노드가 모르는 키 {key} (오타면 그 값은 무시되고 기본값이 쓰인다)')
    for key, value in sorted(params.items()):
        if _placeholder(value):
            errors.append(f'{key} 가 자리표시 값이다: {value!r}')

    env = params.get('env')
    if env != 'real':
        errors.append(f"env 는 'real' 이어야 한다: {env!r}")
    if params.get('heartbeat_enable', True) is not True:
        errors.append('heartbeat_enable 이 true 가 아니다: A watchdog 생존 신호를 끄면 안 된다')

    # 노드 시작 검사와 같은 코드 (mission_node.__init__ 의 순서를 따른다).
    defaults = asdict(SimConfig())
    config = {n: a_link.coerce(d, params.get('sim_' + n, d)) for n, d in defaults.items()}
    for name in ('redispatch_ns', 'auto_cooldown_ns'):
        v = config[name]
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v < 0:
            errors.append(f'sim_{name} must be a number >= 0, got {v!r}')
    for name, default in (('demo_approve_once', False), ('cancel_all_on_unknown_goal', False),
                          ('heartbeat_enable', True), ('d_tcp_enable', False),
                          ('use_sim_time', False)):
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
        env if env in a_link.ENVS else 'real',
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

    # 실물에서 더 막는 것.
    lb = config['min_battery']
    if 'sim_min_battery' in params and not (isinstance(lb, (int, float))
                                            and not isinstance(lb, bool) and 0 < lb <= 1):
        errors.append(f'sim_min_battery 는 0 초과 1 이하여야 한다: {lb!r}')
    for name in ('frame_timeout_ns', 'response_timeout_ns', 'stop_timeout_ns'):
        v = config[name]
        if 'sim_' + name in params and (isinstance(v, bool) or not isinstance(v, int) or v <= 0):
            errors.append(f'sim_{name} 는 양의 정수(ns)여야 한다: {v!r}')
    for key, seen in _gazebo_points(gazebo_paths).items():
        for source, value in seen:
            if params.get(key) is not None and _same_point(params[key], value):
                errors.append(f'{key} 가 {source} 의 Gazebo 값과 같다 (실물 입력 금지, C 상세설계서 3.3)')

    # 경고: 막지는 않지만 실물 전에 정해야 하는 것.
    for name in FROM_A:
        if 'sim_' + name in params:
            warnings.append(f'sim_{name} 는 실물에서 쓰이지 않는다 (RobotStatus 값을 씀)')
    if params.get('cancel_all_on_unknown_goal') is True:
        warnings.append('cancel_all_on_unknown_goal=true: A 동의(C-A1 #9) 확인 필요')
    host = params.get('d_tcp_host', '127.0.0.1')
    if params.get('d_tcp_enable') is True and host not in LOOPBACK:
        warnings.append(
            f"d_tcp 를 {params.get('d_tcp_host')} 로 연다: 인증·암호화 없음, 시험망만")
    if params.get('dock_point') is None:
        warnings.append('dock_point 미설정: 도킹 도착은 unset 으로만 보인다 (C-A6)')
    for key in provisional_keys(lines):
        warnings.append(f'{key}: [C 임의/제안] 잠정 값, 다른 파트 미합의')

    return errors, warnings


def report(path, *, strict=False):
    try:
        params, lines = load_parameters(path)
    except (OSError, ValueError) as error:
        errors, warnings = [f'읽기 실패: {error}'], []
    else:
        errors, warnings = check(params, lines)
    failed = bool(errors) or (strict and bool(warnings))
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
    print(f"현장 확인(미확인) {len(result['external_unverified'])}건")
    for x in result['external_unverified']:
        print(f"  ? [{x['owner']}] {x['item']} ({x['ref']})")
    print(result['note'])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('--yaml', default=str(DEFAULT_YAML))
    ap.add_argument('--json', action='store_true')
    ap.add_argument('--strict', action='store_true', help='경고도 실패로 본다')
    args = ap.parse_args(argv)
    result = report(args.yaml, strict=args.strict)
    if args.json:
        print(json.dumps(result, ensure_ascii=False, indent=1))
    else:
        _print(result)
    return 1 if result['verdict'] == 'FAIL' else 0


if __name__ == '__main__':
    sys.exit(main())
