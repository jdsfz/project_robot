"""
C 2일차 관측 입력 재현 시험 (ROS 불필요).

fixtures/day2_observation_replay.json 의 프레임을 B v0.1
TargetObservationArray 와 같은 속성 구조의 객체로 바꾼 뒤
robot_mission.observation_intake.classify_frame 으로 판정한다.
OPEN-07 합의 전 잠정 시험이다.

실행 (저장소 루트):
    PYTHONPATH=src/robot_mission python3 -m pytest src/robot_mission/test -q
"""

import json
from pathlib import Path
import re
import sys
from types import SimpleNamespace

import pytest

from robot_mission.observation_intake import classify_frame

TEST_DIR = Path(__file__).resolve().parent
FIXTURE = TEST_DIR / 'fixtures' / 'day2_observation_replay.json'
SRC_DIR = TEST_DIR.parents[1]
MSG_DIR = SRC_DIR / 'project_robot_interfaces' / 'msg'
PERCEPTION_DIR = SRC_DIR / 'robot_perception'

REQUIRED_CODES = {
    'valid', 'expired', 'disconnected', 'stale', 'no_target',
    'invalid_position', 'temporarily_lost',
}


def to_msg(value):
    """JSON 값을 ROS 메시지처럼 속성으로 읽히는 객체로 바꾼다."""
    if isinstance(value, dict):
        return SimpleNamespace(**{k: to_msg(v) for k, v in value.items()})
    if isinstance(value, list):
        return [to_msg(v) for v in value]
    return value


def to_ns(t):
    return t['sec'] * 1_000_000_000 + t['nanosec']


def load_cases():
    return json.loads(FIXTURE.read_text(encoding='utf-8'))['cases']


CASES = load_cases()


@pytest.mark.parametrize('case', CASES, ids=[c['name'] for c in CASES])
def test_replay_case(case):
    frame = to_msg(case['frame'])
    result = classify_frame(frame, now_ns=to_ns(case['now']))
    assert isinstance(result, tuple)
    assert result == tuple(case['expected']), case['description']


def test_fixture_covers_required_codes():
    seen = {code for c in CASES for code in c['expected']}
    assert REQUIRED_CODES <= seen


def test_fixture_times_are_integer_sec_nanosec():
    def check(t):
        assert set(t) == {'sec', 'nanosec'}
        assert isinstance(t['sec'], int) and isinstance(t['nanosec'], int)
        assert 0 <= t['nanosec'] < 1_000_000_000

    for c in CASES:
        check(c['now'])
        check(c['frame']['header']['stamp'])
        for o in c['frame']['observations']:
            check(o['last_seen'])
            check(o['valid_until'])


def test_non_ok_source_frames_have_no_observations():
    for c in CASES:
        if c['frame']['source_status'] != 1:
            assert c['frame']['observations'] == []


def test_classify_does_not_mutate_frame():
    case = next(c for c in CASES if c['name'] == 'multiple_observations')
    frame = to_msg(case['frame'])
    before = repr(frame)
    classify_frame(frame, now_ns=to_ns(case['now']))
    assert repr(frame) == before


def test_identity_fields_present_and_consistent():
    for c in CASES:
        f = c['frame']
        assert f['camera_id'] and f['session_id']
        assert f['header']['frame_id'] == 'map'
        for o in f['observations']:
            assert o['observation_id'].startswith(f['session_id'] + '-t')
            assert f'-t{o["track_id"]}-' in o['observation_id']


# --- B v0.1 .msg 와 필드 구조 비교 -------------------------------------

def msg_fields(name):
    """'.msg' 파일의 필드 이름(상수 제외)을 순서대로 돌려준다."""
    fields = []
    for line in (MSG_DIR / f'{name}.msg').read_text(encoding='utf-8').splitlines():
        line = line.split('#', 1)[0].strip()
        if not line or '=' in line:
            continue
        fields.append(re.split(r'\s+', line)[1])
    return fields


@pytest.mark.skipif(not MSG_DIR.is_dir(), reason='interfaces 패키지 없음')
def test_fixture_matches_b_v01_message_shape():
    array_fields = msg_fields('TargetObservationArray')
    obs_fields = msg_fields('TargetObservation')
    ppe_fields = msg_fields('PpeState')
    for c in CASES:
        f = c['frame']
        assert list(f) == array_fields
        assert list(f['header']) == ['stamp', 'frame_id']
        for o in f['observations']:
            assert list(o) == obs_fields
            for item in ('helmet', 'vest', 'gloves'):
                assert list(o[item]) == ppe_fields
            assert list(o['position']) == ['x', 'y', 'z']
            assert list(o['bbox']) == [
                'x_offset', 'y_offset', 'height', 'width', 'do_rectify']


# --- B demo 시나리오가 정상·만료·단절을 낼 수 있는지 ---------------------

def demo_to_msg(frame, start_s=1_796_900_000.0, camera_id='fake_cctv_0'):
    """fake_observation_publisher.on_timer 와 같은 방식으로 변환 (ROS 없이)."""
    def to_time(sec):
        s, ns = divmod(int(round(sec * 1e9)), 1_000_000_000)
        return {'sec': s, 'nanosec': ns}

    def ppe(p):
        return {'state': p.state, 'confidence': p.confidence,
                'reason': p.reason}

    session_id = f'{camera_id}-s{frame.session_index}'
    observations = []
    for seq, o in enumerate(frame.observations, 1):
        observations.append({
            'observation_id': f'{session_id}-t{o.track_id}-{seq}',
            'track_id': o.track_id, 'track_state': o.track_state,
            'helmet': ppe(o.helmet), 'vest': ppe(o.vest),
            'gloves': ppe(o.gloves),
            'bbox': {'x_offset': 0, 'y_offset': 0, 'height': 0,
                     'width': 0, 'do_rectify': False},
            'position': dict(zip('xyz', map(float, o.position))),
            'position_valid': o.position_valid,
            'last_seen': to_time(start_s + o.last_seen),
            'valid_until': to_time(start_s + o.valid_until),
            'zone_event': o.zone_event, 'zone_id': o.zone_id,
        })
    msg = {
        'header': {'stamp': to_time(start_s + frame.stamp),
                   'frame_id': 'map'},
        'camera_id': camera_id, 'session_id': session_id,
        'source_status': frame.source_status,
        'observations': observations,
    }
    return to_msg(msg), to_ns(msg['header']['stamp'])


@pytest.fixture
def fake_scenarios():
    if not (PERCEPTION_DIR / 'robot_perception').is_dir():
        pytest.skip('robot_perception 패키지 없음')
    sys.path.insert(0, str(PERCEPTION_DIR))
    try:
        from robot_perception import fake_scenarios as fs
        yield fs
    finally:
        sys.path.remove(str(PERCEPTION_DIR))


# (demo 시각 t초, 촬영 시각에 평가했을 때 기대 판정)
DEMO_EXPECTED = [
    (2.0, ('valid', 'valid')),                   # 대상1·2 정상
    (10.0, ('valid', 'valid', 'valid')),          # 대상4 추가
    (20.0, ('valid', 'temporarily_lost', 'valid')),
    (25.0, ('valid', 'expired', 'valid')),        # 대상2 track_state=EXPIRED
    (39.0, ('stale',)),
    (42.0, ('disconnected',)),
    (50.0, ('valid',)),                           # 재연결 뒤 새 세션
    (57.0, ('no_target',)),
]


@pytest.mark.parametrize('t, expected', DEMO_EXPECTED,
                         ids=[f't{t:g}' for t, _ in DEMO_EXPECTED])
def test_b_demo_frames(fake_scenarios, t, expected):
    frame = fake_scenarios.demo_frame(t, 0.2, 1.0)
    msg, stamp_ns = demo_to_msg(frame)
    assert classify_frame(msg, now_ns=stamp_ns) == expected


def test_b_demo_valid_becomes_expired_after_validity(fake_scenarios):
    """B 가 TRACKED 로 보낸 관측도 valid_until 이 지나면 만료로 본다."""
    frame = fake_scenarios.demo_frame(2.0, 0.2, 1.0)
    msg, stamp_ns = demo_to_msg(frame)
    assert classify_frame(msg, now_ns=stamp_ns + 1_000_000_000) == (
        'expired', 'expired')


def test_b_demo_session_changes_after_reconnect(fake_scenarios):
    before, _ = demo_to_msg(fake_scenarios.demo_frame(30.0, 0.2, 1.0))
    after, _ = demo_to_msg(fake_scenarios.demo_frame(50.0, 0.2, 1.0))
    assert before.session_id != after.session_id


def test_future_stamp_tolerance():
    normal = next(case for case in CASES if case['name'] == 'normal')
    frame = to_msg(normal['frame'])
    stamp = to_ns(normal['frame']['header']['stamp'])
    assert classify_frame(frame, now_ns=stamp - 200_000_000) == ('valid',)
    assert classify_frame(frame, now_ns=stamp - 200_000_001) == ('future_stamp',)


@pytest.mark.parametrize('confirmed, expected', [(0, False), (1, False), (2, True)])
def test_ros_message_confirmation_gate(confirmed, expected):
    """실제 생성 메시지로 게이트를 확인한다. import 불가면 건너뛰고, 옛 스키마면 실패한다."""
    msgs = pytest.importorskip('project_robot_interfaces.msg')
    assert hasattr(msgs.PpeState(), 'confirmed_state'), (
        'PpeState.confirmed_state 없음: project_robot_interfaces를 재빌드하고 '
        'install/setup.bash를 다시 소싱하세요.')
    from robot_mission.dispatch import Inputs, Settings, unmet
    from robot_mission.fixed_mission import candidate

    frame = msgs.TargetObservationArray(camera_id='cam', session_id='s1', source_status=1)
    frame.header.frame_id = 'map'
    frame.header.stamp.sec = 100
    ob = msgs.TargetObservation(observation_id='o1', track_id=7, track_state=1,
                                position_valid=True)
    ob.last_seen.sec, ob.valid_until.sec = 100, 101
    ob.helmet.state, ob.helmet.confidence = 2, 0.9
    ob.helmet.confirmed_state = confirmed
    frame.observations.append(ob)
    now = 100_000_000_000
    found = candidate(frame, ('cam', 's1', 7), now)
    assert found is ob
    reasons = unmet(found, ('cam', 's1', 7), Inputs(), Settings(), now=now,
                    freshness_ns=1, auto=False)
    assert ('confirmed_state' not in reasons) is expected


def test_reader_log_keeps_its_lines_but_none_from_b(monkeypatch):
    """B's strings cannot add a line; the report itself stays one line per target."""
    pytest.importorskip('rclpy')
    pytest.importorskip('project_robot_interfaces.msg')
    from robot_mission import observation_intake as oi
    from robot_mission.observation_reader import ObservationReader
    logs = []
    logger = SimpleNamespace(info=logs.append, warning=logs.append)
    node = ObservationReader.__new__(ObservationReader)      # no ROS graph needed
    case = next(c for c in CASES if c['name'] == 'valid' or 'valid' in c['expected'])
    now = SimpleNamespace(nanoseconds=to_ns(case['now']))
    monkeypatch.setattr(ObservationReader, 'get_logger', lambda self: logger)
    monkeypatch.setattr(ObservationReader, 'get_clock',
                        lambda self: SimpleNamespace(now=lambda: now))
    node.silence = oi.SilenceMonitor(1)
    node.max_future_ns, node.log_every_frame = 200_000_000, True
    node.start_mono, node.nothing_reported, node.last_summary = 0, False, {}
    frame = to_msg(case['frame'])
    frame.camera_id += '\n[ERROR] cam'
    frame.session_id += '\r\x1b[2K[ERROR] ses'
    node.on_frame(frame)
    lines = logs[-1].split('\n')
    assert len(lines) == 1 + len(frame.observations) > 1
    assert lines[0].startswith('source=') and all(x.startswith('  ') for x in lines[1:])
    assert all(x.isprintable() and '\\n[ERROR] cam' in x for x in lines)
    assert '\\r\\x1b[2K[ERROR] ses' in lines[0]
    node.on_silence_timer()
    assert 'no_message_for' in logs[-1]
    node.on_frame(frame)                                     # resumed after silence
    assert any('event=source_resumed' in x for x in logs)
    assert all(x.isprintable() for text in logs for x in text.split('\n'))
