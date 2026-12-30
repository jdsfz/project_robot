"""
로봇 위치 기록 순수 로직·파일 저장 시험 (작업 49 R1~R8, ROS 불필요).

기대값 출처: _workspace/49_instruction_track_record.md
  R1 받은 값만 (보간·지어내기 없음), R2 초당 최대 2개·0.02 m·5°·5초, 주기는 단조 시계·저장은 벽시계,
  R3 끊김·pose_valid 거짓은 빈 구간, 관제 시작 전과 구분, R4 메모리 30분, R5 파일 저장 실패에서 저장만 멈춤,
  R6 보관 7일·200 MB와 값 검증, R7 조회 인자·구간·솎기(기본 2000), R8 상태 요약(파일은 이름만).
시각은 모두 인자로 준다 (sleep에 기대지 않는다). 파일 시험은 쓰기 스레드를 띄우지 않고 service()를 직접 돌린다.
"""
import ast
import contextlib
import math
import pathlib
import sqlite3

import pytest
from robot_console import track_record as tr
from robot_console.track_record import SOURCE_ODOM, SOURCE_STATUS, TrackConfig, TrackRecorder

WALL0 = 1_700_000_000.0     # 벽시계 기준 (UTC 초). 단조 시각 0에 맞춘다
GAPS = {SOURCE_ODOM: 1.0, SOURCE_STATUS: 2.0}   # 관제의 입력 단절 기한 기본값 (config/console.yaml)


def recorder(store=None, **config):
    """로봇 r1·r2를 가진 기록기를 만든다."""
    return TrackRecorder(TrackConfig(**config), ['r1', 'r2'], GAPS, store)


def feed(rec, t, x=0.0, y=0.0, yaw=0.0, source=SOURCE_ODOM, valid=None, frame='odom',
         mission=None, wall=None, robot='r1'):
    """단조 시각 t에 위치 하나를 넣는다. 벽시계는 따로 주지 않으면 WALL0 + t."""
    return rec.add(robot, source, t, WALL0 + t if wall is None else wall, (x, y, yaw), frame,
                   valid, mission)


def ms(t):
    """단조 시각 t에 해당하는 벽시계 ms."""
    return int((WALL0 + t) * 1000)


def points(result):
    """조회 결과의 모든 점을 구간 순서대로 편다."""
    return [p for s in result['segments'] for p in s['points']]


# --- R1 표본 ---------------------------------------------------------------

def test_module_does_not_import_ros_or_other_parts():
    """순수 로직 모듈은 rclpy도 다른 파트 패키지도 import하지 않는다 (R1·R10)."""
    tree = ast.parse(pathlib.Path(tr.__file__).read_text(encoding='utf-8'))
    names = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            names.update(a.name.split('.')[0] for a in node.names)
        elif isinstance(node, ast.ImportFrom):
            names.add(node.module.split('.')[0])
    assert names == {'collections', 'dataclasses', 'math', 'pathlib', 'sqlite3', 'threading',
                     'time'}


def test_sample_keeps_received_fields_as_given():
    """표본은 벽시계·좌표·좌표계·출처·pose_valid·임무 ID를 받은 그대로 담는다 (R1·R9)."""
    rec = recorder()
    feed(rec, 0.0, 1.234, -5.678, 0.321, SOURCE_STATUS, True, 'map', 'M-7')
    out = rec.query('r1')
    assert points(out) == [{'t_ms': ms(0.0), 'x': 1.234, 'y': -5.678, 'yaw': 0.321,
                            'frame_id': 'map', 'source': SOURCE_STATUS, 'pose_valid': True,
                            'mission': 'M-7', 'pair': tr.PAIR_ASSIGNED}]
    assert rec.query('r1', mission='M-7')['total_points'] == 1


def test_odom_sample_has_no_pose_valid_value():
    """Odom에는 pose_valid가 없다: 참으로 지어내지 않고 None으로 둔다 (R1·R9)."""
    rec = recorder()
    feed(rec, 0.0, 1.0)
    assert points(rec.query('r1'))[0]['pose_valid'] is None


def test_no_interpolated_points_between_received_samples():
    """받은 두 위치 사이를 채우지 않는다: 조회 점은 넣은 값과 정확히 같다 (R1)."""
    rec = recorder()
    feed(rec, 0.0, 0.0)
    feed(rec, 3.0, 9.0)      # 3초 뒤 9 m 떨어진 곳 (끊김 기한 안으로 보려고 로봇 상태 출처가 아닌 값을 바로 넣는다)
    got = [(p['t_ms'], p['x']) for p in points(rec.query('r1'))]
    assert got == [(ms(0.0), 0.0), (ms(3.0), 9.0)]


@pytest.mark.parametrize('bad', [math.nan, math.inf, -math.inf, None, 'x', True])
def test_non_numeric_pose_is_not_stored_but_counted(bad):
    """숫자가 아닌 좌표는 0으로 바꿔 넣지 않고 버린 뒤 센다 (R1)."""
    rec = recorder()
    assert feed(rec, 0.0, bad) is False
    assert rec.query('r1')['segments'] == []
    assert rec.view()['robots']['r1'] == {
        'samples': 0, 'first_ms': None, 'last_ms': None, 'rejected': 1}


def test_invalid_pose_with_non_numeric_value_is_kept_as_invalid_without_numbers():
    """pose_valid 거짓으로 온 값은 숫자가 아니어도 「무효였다」는 사실만 남긴다 (좌표는 None)."""
    rec = recorder()
    assert feed(rec, 0.0, math.nan, source=SOURCE_STATUS, valid=False, frame='map') is True
    out = rec.query('r1')
    assert out['segments'] == []
    assert out['invalid'] == [{'source': SOURCE_STATUS, 'start_ms': ms(0.0), 'end_ms': ms(0.0),
                               'rows': 1}]


def test_unknown_robot_is_ignored():
    """설정에 없는 로봇의 위치는 받지 않는다."""
    rec = recorder()
    assert feed(rec, 0.0, 1.0, robot='zz') is False
    assert rec.query('zz')['segments'] == []


def test_robots_are_recorded_separately():
    """로봇마다 따로 기록한다."""
    rec = recorder()
    feed(rec, 0.0, 1.0, robot='r1')
    feed(rec, 0.0, 2.0, robot='r2')
    assert [p['x'] for p in points(rec.query('r1'))] == [1.0]
    assert [p['x'] for p in points(rec.query('r2'))] == [2.0]


# --- R2 표본 줄이기 --------------------------------------------------------

def test_stationary_robot_keeps_one_sample_per_five_seconds():
    """가만히 있으면 5초마다 하나만 남는다: 16 Hz로 20초 → 0·5·10·15·20초의 5개 (R2)."""
    rec = recorder()
    for i in range(20 * 16 + 1):
        feed(rec, i / 16, 1.0, 2.0, 0.5)
    assert [p['t_ms'] for p in points(rec.query('r1'))] == [ms(t) for t in (0, 5, 10, 15, 20)]


def test_moving_robot_keeps_at_most_two_samples_per_second():
    """움직이면 초당 최대 2개: 16 Hz·0.1 m/s로 10초 → 0.5초 간격 21개 (R2)."""
    rec = recorder()
    for i in range(10 * 16 + 1):
        feed(rec, i / 16, 0.1 * i / 16)
    times = [p['t_ms'] for p in points(rec.query('r1'))]
    assert times == [ms(k * 0.5) for k in range(21)]


@pytest.mark.parametrize('x, yaw_deg, kept', [
    (0.019, 0.0, False),     # 0.02 m 미만
    (0.02, 0.0, True),       # 0.02 m
    (0.0, 4.9, False),       # 5° 미만
    (0.0, 5.0, True),        # 5°
    (0.0, -5.0, True),       # 반대 방향 5°
])
def test_change_thresholds_for_distance_and_turn(x, yaw_deg, kept):
    """직전에 남긴 표본에서 0.02 m 또는 5° 이상 바뀌어야 남긴다 (R2)."""
    rec = recorder()
    feed(rec, 0.0, 0.0)
    assert feed(rec, 1.0, x, 0.0, math.radians(yaw_deg)) is kept


def test_turn_is_measured_across_the_pi_boundary():
    """+179°에서 -179°는 2° 돈 것이다 (358°가 아님): 남기지 않는다."""
    rec = recorder()
    feed(rec, 0.0, 0.0, 0.0, math.radians(179.0))
    assert feed(rec, 1.0, 0.0, 0.0, math.radians(-179.0)) is False


def test_small_steps_accumulate_from_the_last_kept_sample():
    """변화는 직전에 「남긴」 표본에서 잰다: 0.01 m씩 두 번이면 두 번째에 남긴다."""
    rec = recorder()
    feed(rec, 0.0, 0.0)
    assert feed(rec, 1.0, 0.01) is False
    assert feed(rec, 2.0, 0.02) is True


def test_wall_clock_going_back_does_not_break_thinning():
    """벽시계가 1시간 뒤로 가도 주기 판단은 단조 시계로 한다: 남기는 간격이 그대로다 (R2)."""
    rec = recorder()
    for i in range(10 * 16 + 1):
        t = i / 16
        feed(rec, t, 0.1 * t, wall=WALL0 + t - (3600.0 if t >= 5.0 else 0.0))
    out = rec.query('r1')
    assert out['total_points'] == 21                     # 벽시계가 정상일 때와 같은 수
    # 저장 시각은 벽시계 그대로다 (뒤로 간 값을 고쳐 쓰지 않는다). 시각 순서가 깨진 자리에서 구간을 나눈다
    assert [s['begin_reason'] for s in out['segments']] == [tr.BRK_CLOCK_BACK, tr.BRK_START]
    assert out['segments'][0]['start_ms'] == ms(5.0 - 3600.0)


def test_wall_clock_jumping_forward_does_not_force_a_sample():
    """벽시계만 앞으로 뛰어도(단조 시각 0.25초) 5초가 지난 것으로 보지 않는다 (R2)."""
    rec = recorder()
    feed(rec, 0.0, 0.0)
    assert feed(rec, 0.25, 0.0, wall=WALL0 + 9999.0) is False


def test_thinning_values_come_from_config():
    """줄이기 값은 설정으로 바꾼다: 초당 4개·0.5 m (R2 「기본」은 설정으로 바꿀 수 있게)."""
    rec = recorder(rate_hz=4.0, min_move_m=0.5)
    feed(rec, 0.0, 0.0)
    assert feed(rec, 0.25, 0.4) is False
    assert feed(rec, 0.5, 0.5) is True
    assert feed(rec, 0.625, 1.5) is False     # 0.25초가 안 지남
    assert feed(rec, 0.75, 1.5) is True


# --- R3 끊김 ---------------------------------------------------------------

def test_input_gap_splits_the_track_into_two_segments():
    """입력이 기한(odom 1초)보다 오래 멎었다가 다시 오면 구간이 나뉜다: 앞뒤 점을 잇지 않는다 (R3)."""
    rec = recorder()
    for i in range(0, 3 * 16 + 1):
        feed(rec, i / 16, 0.1 * i / 16)
    rec.tick(5.0)
    for i in range(10 * 16, 12 * 16 + 1):
        feed(rec, i / 16, 5.0 + 0.1 * i / 16)
    out = rec.query('r1')
    assert [(s['start_ms'], s['end_ms'], s['begin_reason']) for s in out['segments']] == [
        (ms(0.0), ms(3.0), tr.BRK_START), (ms(10.0), ms(12.0), tr.BRK_INPUT_LOST)]


def test_last_sample_before_a_gap_is_kept_so_the_segment_end_is_right():
    """끊기기 직전에 받은 위치는 줄이기로 빠졌더라도 남긴다 (구간 끝 시각이 실제 마지막 수신과 같게)."""
    rec = recorder()
    feed(rec, 0.0, 0.0)
    feed(rec, 0.25, 0.3)      # 0.5초가 안 지나 남기지 않은 표본
    assert rec.query('r1')['total_points'] == 1
    rec.tick(1.2)             # 아직 기한(1초) 안: 0.95초 경과
    assert rec.query('r1')['total_points'] == 1
    rec.tick(1.3)             # 기한을 넘김
    assert [(p['t_ms'], p['x']) for p in points(rec.query('r1'))] == [
        (ms(0.0), 0.0), (ms(0.25), 0.3)]


def test_gap_limit_is_per_source():
    """끊김 기한은 출처마다 다르다: 1.5초 쉬면 odom(1초)은 끊김, 로봇 상태(2초)는 이어짐."""
    rec = recorder()
    for source in (SOURCE_ODOM, SOURCE_STATUS):
        valid = True if source == SOURCE_STATUS else None
        feed(rec, 0.0, 0.0, source=source, valid=valid)
        feed(rec, 1.5, 1.0, source=source, valid=valid)
    out = rec.query('r1')
    assert len([s for s in out['segments'] if s['source'] == SOURCE_ODOM]) == 2
    assert len([s for s in out['segments'] if s['source'] == SOURCE_STATUS]) == 1


def test_invalid_pose_makes_an_empty_span_not_points():
    """pose_valid가 거짓인 동안은 점이 없고 빈 구간으로 알린다. 앞뒤 구간을 잇지 않는다 (R3)."""
    rec = recorder()
    for i in range(0, 9 * 2 + 1):
        t = i / 2
        feed(rec, t, float(i), source=SOURCE_STATUS, valid=not 3.0 <= t < 6.0, frame='map')
    out = rec.query('r1')
    assert [(s['start_ms'], s['end_ms'], s['begin_reason']) for s in out['segments']] == [
        (ms(0.0), ms(2.5), tr.BRK_START), (ms(6.0), ms(9.0), tr.BRK_POSE_INVALID)]
    assert out['invalid'] == [
        {'source': SOURCE_STATUS, 'start_ms': ms(3.0), 'end_ms': ms(5.5), 'rows': 6}]
    assert all(p['pose_valid'] is True for p in points(out))


def test_first_segment_after_console_start_is_marked():
    """관제가 뜬 뒤 첫 구간은 「관제 시작」으로 시작한다: 입력 끊김과 구분된다 (R3)."""
    rec = recorder()
    feed(rec, 0.0, 0.0)
    out = rec.query('r1')
    assert out['segments'][0]['begin_reason'] == tr.BRK_START
    assert out['earliest_ms'] == ms(0.0)
    assert tr.BRK_START != tr.BRK_INPUT_LOST


def test_frame_change_splits_segments():
    """좌표계가 바뀌는 지점에서 구간을 나눈다 (R7): odom 좌표와 map 좌표를 한 선으로 잇지 않는다."""
    rec = recorder()
    feed(rec, 0.0, 0.0, frame='odom')
    feed(rec, 0.5, 1.0, frame='odom')
    feed(rec, 1.0, 9.0, frame='map')
    out = rec.query('r1')
    assert [(s['frame_id'], s['begin_reason'], len(s['points'])) for s in out['segments']] == [
        ('odom', tr.BRK_START, 2), ('map', tr.BRK_FRAME, 1)]


def test_sources_are_never_joined_in_one_segment():
    """출처가 다른 위치(odom·로봇 상태 전문)는 같은 구간에 섞지 않는다."""
    rec = recorder()
    feed(rec, 0.0, 0.0, source=SOURCE_ODOM)
    feed(rec, 0.0, 5.0, source=SOURCE_STATUS, valid=True, frame='map')
    out = rec.query('r1')
    assert sorted(s['source'] for s in out['segments']) == [SOURCE_ODOM, SOURCE_STATUS]
    assert [s['source'] for s in rec.query('r1', source=SOURCE_ODOM)['segments']] == [SOURCE_ODOM]


# --- R4 메모리 보관 --------------------------------------------------------

def test_memory_keeps_only_the_recent_window():
    """메모리에는 최근 구간만 둔다: 30분(기본)보다 오래된 표본은 버린다 (R4)."""
    rec = recorder()
    for minute in range(0, 61):
        feed(rec, minute * 60.0, float(minute))
        rec.tick(minute * 60.0)
    out = rec.query('r1')
    assert out['earliest_ms'] == ms(30 * 60.0)
    assert out['read_from'] == tr.MODE_MEMORY
    assert rec.view()['robots']['r1']['samples'] == 31


def test_memory_window_comes_from_config():
    """메모리 보관 시간은 설정으로 바꾼다."""
    rec = recorder(memory_min=1.0)
    for sec in range(0, 181, 10):
        feed(rec, float(sec), float(sec))
    assert rec.query('r1')['earliest_ms'] == ms(120.0)


def test_memory_window_uses_monotonic_time_not_wall_clock():
    """벽시계가 뒤로 가도 방금 받은 표본을 오래된 것으로 보고 버리지 않는다."""
    rec = recorder(memory_min=1.0)
    feed(rec, 0.0, 0.0)
    feed(rec, 10.0, 1.0, wall=WALL0 - 86400.0)
    rec.tick(11.0)
    assert rec.view()['robots']['r1']['samples'] == 2


# --- R6 설정 검증 ----------------------------------------------------------

@pytest.mark.parametrize('key, name', [
    ('rate_hz', 'track_rate_hz'), ('keepalive_sec', 'track_keepalive_sec'),
    ('memory_min', 'track_memory_min'), ('keep_days', 'track_keep_days'),
    ('max_mb', 'track_max_mb'), ('queue_max', 'track_queue_max')])
@pytest.mark.parametrize('bad', [0, -1, math.nan, math.inf, '7', None, True])
def test_bad_config_value_is_a_clear_error(key, name, bad):
    """0·음수·숫자가 아닌 값은 어느 설정이 틀렸는지 적은 오류로 거부한다 (R6)."""
    with pytest.raises(ValueError) as e:
        TrackConfig(**{key: bad})
    assert name in str(e.value)


@pytest.mark.parametrize('key', ['min_move_m', 'min_turn_deg'])
def test_change_threshold_may_be_zero_but_not_negative(key):
    """변화 한도는 0(주기마다 남김)까지 받고 음수는 거부한다."""
    TrackConfig(**{key: 0.0})
    with pytest.raises(ValueError):
        TrackConfig(**{key: -0.01})


def test_queue_max_must_be_an_integer():
    """대기열 한도는 정수여야 한다 (소수 거부)."""
    with pytest.raises(ValueError):
        TrackConfig(queue_max=10.5)


def test_defaults_match_the_instruction():
    """기본값은 지시서의 출발값과 같다: 초당 2개, 0.02 m, 5°, 5초, 30분, 7일, 200 MB, 파일 없음."""
    c = TrackConfig()
    assert (c.db_path, c.rate_hz, c.min_move_m, c.min_turn_deg, c.keepalive_sec, c.memory_min,
            c.keep_days, c.max_mb) == ('', 2.0, 0.02, 5.0, 5.0, 30.0, 7.0, 200.0)
    assert tr.DEFAULT_MAX_POINTS == 2000


def test_track_file_must_not_be_the_mission_database(tmp_path):
    """위치 기록 파일을 임무 서버 DB 경로와 같게 두면 거부한다 (관제는 그 DB에 쓰지 않는다, R10)."""
    db = tmp_path / 'mission.db'
    tr.check_db_path(str(tmp_path / 'track.db'), [str(db), ''])
    tr.check_db_path('', [str(db)])
    with pytest.raises(ValueError):
        tr.check_db_path(str(tmp_path / 'x' / '..' / 'mission.db'), ['', str(db)])


# --- R7 조회 ---------------------------------------------------------------

def filled(n=100, step=0.5):
    """0.5초 간격으로 n개를 넣은 기록기."""
    rec = recorder()
    for i in range(n):
        feed(rec, i * step, float(i))
    return rec


def test_time_range_is_start_inclusive_end_exclusive():
    """시각 범위는 시작 이상, 끝 미만이다. 응답에 조회 범위를 싣는다 (R7)."""
    out = filled().query('r1', since_ms=ms(10.0), until_ms=ms(20.0))
    assert [p['x'] for p in points(out)] == [float(i) for i in range(20, 40)]
    assert out['range'] == {'since_ms': ms(10.0), 'until_ms': ms(20.0)}
    assert out['segments'][0]['begin_reason'] == tr.BRK_RANGE   # 범위의 첫 점: 앞은 범위 밖이라 모름


def test_empty_range_and_unknown_robot_give_empty_list():
    """기록이 없는 범위와 모르는 로봇은 오류가 아니라 빈 목록이다 (R7)."""
    rec = filled()
    for out in (rec.query('r1', since_ms=1, until_ms=2), rec.query('nobody')):
        assert out['segments'] == [] and out['total_points'] == 0 and out['thinned'] is False
    assert rec.query('nobody')['earliest_ms'] is None


def test_query_by_mission_returns_only_that_mission():
    """임무 ID로 조회하면 그 임무 동안의 점만 온다. 사이에 다른 임무가 끼면 구간을 나눈다 (R7)."""
    rec = recorder()
    plan = [None] * 4 + ['M-1'] * 4 + ['M-2'] * 4 + ['M-1'] * 4 + [None] * 4
    for i, mission in enumerate(plan):
        feed(rec, i * 0.5, float(i), mission=mission)
    out = rec.query('r1', mission='M-1')
    assert [[p['x'] for p in s['points']] for s in out['segments']] == [
        [4.0, 5.0, 6.0, 7.0], [12.0, 13.0, 14.0, 15.0]]
    assert out['segments'][1]['begin_reason'] == tr.BRK_MISSION
    assert out['range'] == {'since_ms': ms(2.0), 'until_ms': ms(7.5) + 1}
    assert rec.query('r1', mission='M-9')['segments'] == []


def test_points_over_the_limit_are_thinned_evenly_and_flagged():
    """점이 최대 점 수를 넘으면 고르게 솎고 솎았다고 알린다. 구간의 첫 점·끝 점은 남는다 (R7)."""
    rows = [(1000 + i, 'r1', SOURCE_ODOM, 'odom', float(i), 0.0, 0.0, None, None, tr.PAIR_NONE,
             '')
            for i in range(5000)]
    out = tr.build_track(rows)
    xs = [p['x'] for p in points(out)]
    assert out['thinned'] is True and out['total_points'] == 5000
    assert len(xs) == out['returned_points'] <= 2000
    assert xs[0] == 0.0 and xs[-1] == 4999.0
    steps = {b - a for a, b in zip(xs[:-2], xs[1:-1])}
    assert steps == {float(out['stride'])}               # 고르게: 끝 점 앞까지 간격이 같다
    assert out['segments'][0]['total_points'] == 5000


def test_points_within_the_limit_are_not_thinned():
    """최대 점 수 이하면 그대로 보내고 솎지 않았다고 알린다."""
    out = filled(50).query('r1', max_points=50)
    assert out['thinned'] is False and out['returned_points'] == 50 and out['stride'] == 1


def test_thinning_keeps_every_segment_visible():
    """솎아도 구간이 사라지지 않는다: 구간마다 첫 점과 끝 점은 남는다."""
    rows = []
    for seg in range(10):
        for i in range(100):
            rows.append((seg * 100000 + i, 'r1', SOURCE_ODOM, 'odom', float(i), 0.0, 0.0, None,
                         None, tr.PAIR_NONE, tr.BRK_INPUT_LOST if i == 0 else ''))
    out = tr.build_track(rows, max_points=100)
    assert len(out['segments']) == 10 and out['returned_points'] <= 100
    assert all(s['points'][0]['x'] == 0.0 and s['points'][-1]['x'] == 99.0
               for s in out['segments'])


def test_more_segments_than_the_limit_is_reported_as_truncated():
    """구간 수가 최대 점 수보다 많으면 앞에서부터만 보내고 잘랐다고 알린다 (조용히 빼지 않는다)."""
    rows = [(i, 'r1', SOURCE_ODOM, 'odom', 0.0, 0.0, 0.0, None, None, tr.PAIR_NONE,
             tr.BRK_INPUT_LOST)
            for i in range(30)]
    out = tr.build_track(rows, max_points=10)
    assert out['truncated'] is True and len(out['segments']) == 10
    assert tr.build_track(rows, max_points=30)['truncated'] is False


def q(**params):
    """parse_qs 모양(값이 목록)으로 바꿔 parse_query에 넣는다."""
    return tr.parse_query({k: v if isinstance(v, list) else [v] for k, v in params.items()})


def test_query_arguments_are_parsed():
    """조회 인자: 로봇, 시각 범위 또는 임무, 출처, 최대 점 수 (기본 2000)."""
    assert q(robot='r1') == {'robot_id': 'r1', 'since_ms': None, 'until_ms': None,
                             'mission': None, 'source': None, 'max_points': 2000}
    assert q(robot='r1', since_ms='10', until_ms='20', source='odom', max_points='5') == {
        'robot_id': 'r1', 'since_ms': 10, 'until_ms': 20, 'mission': None, 'source': 'odom',
        'max_points': 5}
    assert q(robot='r2', mission='M-1')['mission'] == 'M-1'


@pytest.mark.parametrize('params, word', [
    ({}, 'robot'),
    ({'since_ms': '1'}, 'robot'),
    ({'robot': ''}, 'robot'),
    ({'robot': 'r' * 129}, 'robot'),
    ({'robot': ['r1', 'r2']}, 'robot'),
    ({'robot': 'r1', 'since_ms': '-1'}, 'since_ms'),
    ({'robot': 'r1', 'since_ms': '1.5'}, 'since_ms'),
    ({'robot': 'r1', 'until_ms': 'abc'}, 'until_ms'),
    ({'robot': 'r1', 'until_ms': '1' * 16}, 'until_ms'),
    ({'robot': 'r1', 'since_ms': '20', 'until_ms': '20'}, 'since_ms'),
    ({'robot': 'r1', 'since_ms': '30', 'until_ms': '20'}, 'since_ms'),
    ({'robot': 'r1', 'mission': 'M-1', 'since_ms': '1'}, 'mission'),
    ({'robot': 'r1', 'mission': 'M' * 129}, 'mission'),
    ({'robot': 'r1', 'source': 'gps'}, 'source'),
    ({'robot': 'r1', 'max_points': '0'}, 'max_points'),
    ({'robot': 'r1', 'max_points': '20001'}, 'max_points'),
    ({'robot': 'r1', 'max_points': 'many'}, 'max_points'),
    ({'robot': 'r1', 'limit': '5'}, 'limit'),
])
def test_bad_query_arguments_are_rejected_with_reason(params, word):
    """잘못된 조회 인자는 무엇이 틀렸는지 적은 오류다 (HTTP에서는 400, R7)."""
    with pytest.raises(ValueError) as e:
        q(**params)
    assert word in str(e.value)


# --- R8 상태 ---------------------------------------------------------------

def test_view_without_file_reports_memory_only():
    """파일 저장이 꺼져 있으면 「메모리만」이고 파일 이름이 없다. 로봇별 수·처음·끝 시각을 싣는다 (R8)."""
    rec = filled(10)
    view = rec.view()
    assert (view['mode'], view['file'], view['reason'], view['dropped']) == (
        tr.MODE_MEMORY, None, '', 0)
    assert view['robots']['r1'] == {'samples': 10, 'first_ms': ms(0.0), 'last_ms': ms(4.5),
                                    'rejected': 0}
    assert view['robots']['r2'] == {'samples': 0, 'first_ms': None, 'last_ms': None,
                                    'rejected': 0}   # 받은 적 없는 로봇: 0이 아닌 시각을 지어내지 않는다


# --- R5·R6 파일 저장 -------------------------------------------------------

def store_at(path, clock=lambda: WALL0, **config):
    """그 경로의 저장소를 스레드 없이 연다 (service()를 직접 돌린다)."""
    cfg = TrackConfig(db_path=str(path), **config)
    return tr.TrackStore(cfg, clock=clock, busy_sec=0.05).start(thread=False), cfg


def file_rows(path):
    """파일의 표본을 넣은 순서대로 읽는다."""
    with sqlite3.connect(path) as conn:
        return conn.execute('SELECT t_ms, robot, x, brk FROM track_point ORDER BY id').fetchall()


def test_samples_are_written_and_read_back_after_restart(tmp_path):
    """파일에 쓴 기록은 관제를 다시 띄운 뒤에도 조회된다. 다시 뜬 자리에서 구간이 나뉜다 (R5·R3)."""
    path = tmp_path / 'track.db'
    store, cfg = store_at(path)
    first = TrackRecorder(cfg, ['r1'], GAPS, store)
    for i in range(10):
        feed(first, i * 0.5, float(i), mission='M-1')
    store.service(0.0)
    assert first.view()['mode'] == tr.MODE_FILE and first.view()['written'] == 10
    assert first.close() is True

    store2, _ = store_at(path)
    second = TrackRecorder(cfg, ['r1'], GAPS, store2)
    for i in range(5):
        feed(second, i * 0.5, 100.0 + i, wall=WALL0 + 600.0 + i * 0.5)
    out = second.query('r1')
    assert out['read_from'] == tr.MODE_FILE and out['earliest_ms'] == ms(0.0)
    assert [(len(s['points']), s['begin_reason']) for s in out['segments']] == [
        (10, tr.BRK_START), (5, tr.BRK_START)]
    assert second.query('r1', mission='M-1')['total_points'] == 10
    assert second.view()['file_robots'] == {'r1': {'samples': 10, 'first_ms': ms(0.0)}}
    second.close()


def test_view_gives_file_name_only_not_the_directory(tmp_path):
    """상태에는 파일 이름만 나간다 (경로 전체를 내보내지 않는다, R8)."""
    store, cfg = store_at(tmp_path / 'secret_dir' / '..' / 'track.db')
    view = TrackRecorder(cfg, ['r1'], GAPS, store).view()
    assert view['file'] == 'track.db'
    assert str(tmp_path) not in repr(view)
    store.close()


def test_unwritable_path_stops_saving_but_memory_keeps_working(tmp_path):
    """쓸 수 없는 경로면 예외 없이 저장만 멈추고 사유를 알린다. 메모리 조회는 그대로다 (R5)."""
    store, cfg = store_at(tmp_path / 'no_such_dir' / 'track.db')
    rec = TrackRecorder(cfg, ['r1'], GAPS, store)
    for i in range(4):
        feed(rec, i * 0.5, float(i))
    store.service(0.0)
    view = rec.view()
    assert view['mode'] == tr.MODE_STOPPED and '열 수 없음' in view['reason']
    assert view['dropped'] == 4 and view['written'] == 0
    out = rec.query('r1')
    assert out['total_points'] == 4 and out['read_from'] == tr.MODE_MEMORY
    assert rec.close() is True
    assert not (tmp_path / 'no_such_dir').exists()       # 폴더를 멋대로 만들지 않는다


def test_broken_file_stops_saving_and_is_left_untouched(tmp_path):
    """깨진 파일이면 저장만 멈춘다. 그 파일을 고치거나 지우지 않는다 (R5)."""
    path = tmp_path / 'track.db'
    garbage = b'this is not a sqlite file' * 400
    path.write_bytes(garbage)
    store, cfg = store_at(path)
    rec = TrackRecorder(cfg, ['r1'], GAPS, store)
    feed(rec, 0.0, 1.0)
    store.service(0.0)
    view = rec.view()
    assert view['mode'] == tr.MODE_STOPPED and view['reason'] and view['dropped'] == 1
    assert rec.query('r1')['total_points'] == 1
    rec.close()
    assert path.read_bytes() == garbage


def test_other_programs_database_is_not_written(tmp_path):
    """다른 프로그램의 SQLite 파일(위치 기록 표식이 없음)에는 표를 만들지도 쓰지도 않는다 (R10)."""
    path = tmp_path / 'mission.db'
    with sqlite3.connect(path) as conn:
        conn.execute('CREATE TABLE events (seq INTEGER)')
    store, _ = store_at(path)
    assert store.view()['mode'] == tr.MODE_STOPPED and '위치 기록 파일이 아닌' in store.view()['reason']
    store.close()
    with sqlite3.connect(path) as conn:
        assert [r[0] for r in conn.execute('SELECT name FROM sqlite_master')] == ['events']


def test_file_locked_by_another_program_stops_then_resumes(tmp_path):
    """다른 프로그램이 파일을 잠그면 저장이 멈추고, 풀린 뒤 다시 열어 이어 쓴다. 빠진 자리를 표시한다 (R5)."""
    path = tmp_path / 'track.db'
    store, cfg = store_at(path)
    rec = TrackRecorder(cfg, ['r1'], GAPS, store)
    feed(rec, 0.0, 0.0)
    store.service(0.0)
    other = sqlite3.connect(path, isolation_level=None)
    try:
        other.execute('BEGIN EXCLUSIVE')
        feed(rec, 0.5, 1.0)
        store.service(1.0)
        view = rec.view()
        assert view['mode'] == tr.MODE_STOPPED and '쓰기 실패' in view['reason']
        feed(rec, 1.0, 2.0)                    # 멈춘 동안 받은 것은 파일에는 못 가고 센다
        assert rec.view()['dropped'] == 2
        other.execute('ROLLBACK')
    finally:
        other.close()
    store.service(1.5)                         # 아직 다시 열 때(30초 뒤)가 아니다
    assert rec.view()['mode'] == tr.MODE_STOPPED
    store.service(40.0)
    assert rec.view()['mode'] == tr.MODE_FILE and rec.view()['reason'] == ''
    feed(rec, 1.5, 3.0)
    store.service(41.0)
    assert rec.query('r1')['total_points'] == 4            # 메모리에는 빠진 것 없이 다 있다
    rec.close()
    assert [(x, brk) for _t, _r, x, brk in file_rows(path)] == [
        (0.0, tr.BRK_START), (3.0, tr.BRK_STORAGE_GAP)]


def test_queue_overflow_drops_and_counts(tmp_path):
    """대기열이 한도를 넘으면 버리고 버린 수를 센다. 다음에 쓰는 줄에 빠진 자리를 표시한다 (R5)."""
    path = tmp_path / 'track.db'
    store, cfg = store_at(path, queue_max=10)
    rec = TrackRecorder(cfg, ['r1'], GAPS, store)
    for i in range(25):
        feed(rec, i * 0.5, float(i))
    view = rec.view()
    assert (view['queued'], view['dropped'], view['mode']) == (10, 15, tr.MODE_FILE)
    store.service(0.0)
    feed(rec, 20.0, 99.0)
    feed(rec, 20.5, 100.0)
    store.service(1.0)
    assert rec.view()['written'] == 12 and rec.view()['queued'] == 0
    rec.close()
    rows = file_rows(path)
    assert [x for _t, _r, x, _b in rows] == [float(i) for i in range(10)] + [99.0, 100.0]
    # 끊김 뒤 다시 온 줄(99)은 입력 끊김 표식을 이미 갖고 있다: 구간이 나뉘므로 그대로 둔다
    assert rows[10][3] == tr.BRK_INPUT_LOST and rows[11][3] == ''


def test_storage_gap_mark_splits_the_segment_when_read_from_file(tmp_path):
    """파일에 못 쓴 표본이 있던 자리는 파일을 읽을 때 구간이 나뉜다 (빠진 사이를 잇지 않는다)."""
    path = tmp_path / 'track.db'
    store, cfg = store_at(path, queue_max=2)
    rec = TrackRecorder(cfg, ['r1'], GAPS, store)
    for i in range(6):
        feed(rec, i * 0.5, float(i))           # 0·1만 대기열에, 2~5는 버림
    store.service(0.0)
    feed(rec, 3.0, 6.0)
    store.service(1.0)
    rec.close()
    store2, _ = store_at(path)
    out = TrackRecorder(cfg, ['r1'], GAPS, store2).query('r1')
    assert [([p['x'] for p in s['points']], s['begin_reason']) for s in out['segments']] == [
        ([0.0, 1.0], tr.BRK_START), ([6.0], tr.BRK_STORAGE_GAP)]
    store2.close()


def test_writer_thread_flushes_remaining_samples_on_close(tmp_path):
    """쓰기 스레드로 돌 때 닫으면 대기열에 남은 것을 쓰고 끝난다 (R5 종료)."""
    path = tmp_path / 'track.db'
    cfg = TrackConfig(db_path=str(path))
    # 주기로는 쓰지 않게 길게 둔다. 시계는 표본 시각에 맞춘다 (보관 기간 정리에 걸리지 않게)
    store = tr.TrackStore(cfg, clock=lambda: WALL0, flush_sec=3600.0).start()
    rec = TrackRecorder(cfg, ['r1'], GAPS, store)
    for i in range(50):
        feed(rec, i * 0.5, float(i))
    feed(rec, 24.75, 0.0)                                  # 남기지 않은 마지막 표본: 닫을 때 남긴다
    assert rec.close(5.0) is True
    assert [x for _t, _r, x, _b in file_rows(path)] == [float(i) for i in range(50)] + [0.0]
    assert store.view()['mode'] == tr.MODE_STOPPED and store.view()['reason'] == '닫음'
    assert store.put((0,) * 11) is False                   # 닫은 뒤에는 받지 않는다


def test_put_never_blocks_on_the_file(tmp_path):
    """표본 넣기는 파일을 만지지 않는다: 파일이 잠겨 있어도 바로 돌아온다 (R5 수신 흐름을 막지 않음)."""
    path = tmp_path / 'track.db'
    store, cfg = store_at(path)
    rec = TrackRecorder(cfg, ['r1'], GAPS, store)
    other = sqlite3.connect(path, isolation_level=None)
    try:
        other.execute('BEGIN EXCLUSIVE')
        for i in range(100):
            assert feed(rec, i * 0.5, float(i)) is True    # 잠긴 동안에도 대기열에만 넣는다
        assert rec.view()['queued'] == 100
        other.execute('ROLLBACK')
    finally:
        other.close()
    rec.close()
    assert len(file_rows(path)) == 100


def test_rows_older_than_keep_days_are_deleted(tmp_path):
    """보관 기간(7일 기본)을 넘은 표본은 지운다 (R6)."""
    path = tmp_path / 'track.db'
    now = [WALL0]
    store, cfg = store_at(path, clock=lambda: now[0])
    rec = TrackRecorder(cfg, ['r1'], GAPS, store)
    day = 86400.0
    for i, age_days in enumerate((8.0, 7.5, 6.5, 1.0, 0.0)):
        feed(rec, i * 10.0, float(i), wall=WALL0 - age_days * day)
    store.service(0.0)
    assert [x for _t, _r, x, _b in file_rows(path)] == [2.0, 3.0, 4.0]
    assert store.view()['deleted'] == 2
    now[0] = WALL0 + 6.5 * day          # 6.5일 뒤: 6.5일 전 것(13일)과 1일 전 것(7.5일)이 7일을 넘는다
    store.service(1000.0)
    assert [x for _t, _r, x, _b in file_rows(path)] == [4.0]
    rec.close()


def test_keep_days_comes_from_config(tmp_path):
    """보관 기간은 설정으로 바꾼다: 1일이면 1.5일 전 것은 지운다."""
    path = tmp_path / 'track.db'
    store, cfg = store_at(path, keep_days=1.0)
    rec = TrackRecorder(cfg, ['r1'], GAPS, store)
    feed(rec, 0.0, 1.0, wall=WALL0 - 1.5 * 86400.0)
    feed(rec, 10.0, 2.0, wall=WALL0 - 0.5 * 86400.0)
    store.service(0.0)
    assert [x for _t, _r, x, _b in file_rows(path)] == [2.0]
    rec.close()


def test_size_limit_deletes_oldest_rows_first(tmp_path):
    """파일이 크기 한도를 넘으면 오래된 것부터 지워 한도 안으로 줄인다 (R6)."""
    path = tmp_path / 'track.db'
    limit_mb = 0.25
    store, cfg = store_at(path, max_mb=limit_mb, queue_max=50000)
    for i in range(20000):
        store.put((ms(i), 'r1', SOURCE_ODOM, 'odom', float(i), 0.0, 0.0, None, 'M-1',
                   tr.PAIR_ASSIGNED, ''))
    store.service(0.0)
    view = store.view()
    assert view['written'] == 20000 and view['deleted'] > 0
    assert view['file_bytes'] <= limit_mb * 1024 * 1024
    store.close()
    xs = [x for _t, _r, x, _b in file_rows(path)]
    assert xs and xs[-1] == 19999.0 and xs[0] > 0.0          # 최신은 남고 오래된 것이 빠졌다
    assert xs == [xs[0] + i for i in range(len(xs))]          # 앞에서부터만 지웠다 (중간을 비우지 않음)
    assert path.stat().st_size <= limit_mb * 1024 * 1024     # 파일도 실제로 줄었다
    assert view['file_robots']['r1'] == {'samples': len(xs), 'first_ms': ms(int(xs[0]))}


def test_another_table_in_the_same_file_does_not_stop_saving(tmp_path):
    """같은 파일에 다른 표를 더해도 위치 기록은 계속된다 (나중에 입력 수신 기록 표를 더할 수 있게)."""
    path = tmp_path / 'track.db'
    store, cfg = store_at(path)
    store.close()
    with sqlite3.connect(path) as conn:
        conn.execute('CREATE TABLE input_event (id INTEGER PRIMARY KEY, t_ms INTEGER)')
    store2, _ = store_at(path)
    rec = TrackRecorder(cfg, ['r1'], GAPS, store2)
    feed(rec, 0.0, 1.0)
    rec.close()
    assert store2.view()['written'] == 1 and len(file_rows(path)) == 1


def test_unknown_file_version_is_not_written(tmp_path):
    """모르는 형식 번호의 위치 기록 파일은 쓰지 않고 멈춘다 (새 판이 쓴 파일을 옛 판이 망치지 않게)."""
    path = tmp_path / 'track.db'
    store, _ = store_at(path)
    store.close()
    with sqlite3.connect(path) as conn:
        conn.execute('PRAGMA user_version = 99')
    store2, _ = store_at(path)
    assert store2.view()['mode'] == tr.MODE_STOPPED and '99' in store2.view()['reason']
    store2.close()


def test_query_falls_back_to_memory_when_file_cannot_be_read(tmp_path):
    """조회 중 파일을 읽지 못하면 메모리 기록만 보내고 그 사실을 알린다 (오류로 끝내지 않는다)."""
    path = tmp_path / 'track.db'
    store, cfg = store_at(path)
    rec = TrackRecorder(cfg, ['r1'], GAPS, store)
    feed(rec, 0.0, 1.0)
    store.service(0.0)
    with sqlite3.connect(path) as conn:
        conn.execute('ALTER TABLE track_point RENAME TO moved')   # 읽기 질의가 실패하게 만든다
    out = rec.query('r1')
    assert out['total_points'] == 1 and out['read_from'] == tr.MODE_MEMORY
    assert '메모리 기록만' in out['file_error']
    rec.close()


# --- 벽시계가 뒤로 갈 때 파일과 메모리 합치기 (검토 r1 M1) -------------------

def _all_points(rec):
    """조회 결과의 (시각, x)를 받은 순서대로."""
    return [(p['t_ms'], p['x']) for s in rec.query('r1')['segments'] for p in s['points']]


def _index_samples(rec):
    """목록의 표본 수 합."""
    return sum(e['samples'] for e in rec.index('r1')['robots']['r1'])


def test_clock_going_back_does_not_repeat_samples_in_query_or_index(tmp_path):
    """벽시계가 뒤로 가도(재시작 없음) 메모리에 있는 표본을 파일에서 다시 읽지 않는다 (R7, R13 d)."""
    path = tmp_path / 'track.db'
    store, cfg = store_at(path)
    rec = tr.TrackRecorder(cfg, ['r1'], GAPS, store)
    sent = []
    for i in range(60):
        wall = WALL0 + i * 0.5 - (600.0 if i >= 30 else 0.0)      # 30번째부터 10분 뒤로
        rec.add('r1', tr.SOURCE_ODOM, i * 0.5, wall, (i * 0.1, 0.0, 0.0), 'odom')
        sent.append((int(wall * 1000), i * 0.1))
    store.service(0.0)                                            # 60줄이 파일에도 들어갔다
    assert len(file_rows(path)) == 60
    got = _all_points(rec)
    assert len(got) == 60 and sorted(got) == sorted(sent)         # 받은 것만, 한 번씩
    assert _index_samples(rec) == 60
    # 구간은 시작 시각순이라 뒤로 간 구간이 먼저 나온다
    assert [s['begin_reason'] for s in rec.query('r1')['segments']] == [
        tr.BRK_CLOCK_BACK, tr.BRK_START]
    # 시각 범위로 좁혀도 겹치지 않는다 (뒤로 간 구간만)
    back = rec.query('r1', until_ms=int((WALL0 - 500.0) * 1000))
    assert back['total_points'] == 30
    index = rec.index('r1', until_ms=int((WALL0 - 500.0) * 1000))
    assert index['robots']['r1'][0]['samples'] == 30
    rec.close()


def test_clock_going_back_after_restart_does_not_repeat_samples(tmp_path):
    """관제를 다시 띄운 뒤 벽시계가 앞 실행의 기록보다 뒤로 가도 표본이 두 번 나오지 않는다 (R7, R13 d)."""
    path = tmp_path / 'track.db'
    store, cfg = store_at(path)
    first = tr.TrackRecorder(cfg, ['r1'], GAPS, store)
    for i in range(100):
        first.add('r1', tr.SOURCE_ODOM, i * 0.5, WALL0 + i * 0.5, (i * 0.1, 0.0, 0.0), 'odom')
    first.close()
    assert len(file_rows(path)) == 100
    store, cfg = store_at(path)
    second = tr.TrackRecorder(cfg, ['r1'], GAPS, store)
    assert second.query('r1')['total_points'] == 100
    second.add('r1', tr.SOURCE_ODOM, 0.0, WALL0 + 100.0, (50.0, 0.0, 0.0), 'odom')
    for i in range(1, 30):                                        # 앞 실행의 시각 범위 한가운데로 뒤로 감
        second.add('r1', tr.SOURCE_ODOM, i * 0.5, WALL0 + 20.0 + i * 0.5,
                   (60.0 + i * 0.1, 0.0, 0.0), 'odom')
    store.service(0.0)
    stored = len(file_rows(path))
    assert stored == 130
    got = _all_points(second)
    assert len(got) == stored and len(set(got)) == stored
    assert {i * 0.1 for i in range(100)} <= {x for _t, x in got}  # 앞 실행 것은 파일에서
    assert _index_samples(second) == stored
    second.close()


def test_rows_evicted_from_memory_are_read_back_from_the_file_once(tmp_path):
    """메모리 보관 시간을 넘겨 빠진 줄은 파일에서 읽고, 메모리에 남은 줄과 겹치지 않는다."""
    path = tmp_path / 'track.db'
    store, cfg = store_at(path, memory_min=1.0)
    rec = tr.TrackRecorder(cfg, ['r1'], GAPS, store)
    for i in range(10):
        rec.add('r1', tr.SOURCE_ODOM, i * 20.0, WALL0 + i * 20.0, (float(i), 0.0, 0.0), 'odom')
    rec.tick(180.0)                                               # 60초 창: 앞의 줄들이 메모리에서 빠진다
    store.service(0.0)
    assert 0 < rec.view()['robots']['r1']['samples'] < 10
    assert [x for _t, x in _all_points(rec)] == [float(i) for i in range(10)]
    assert _index_samples(rec) == 10
    rec.close()


def test_file_marks_which_run_wrote_each_row(tmp_path):
    """파일의 줄마다 쓴 실행(boot)과 순번(seq)이 있고, 실행이 다르면 boot가 다르다."""
    path = tmp_path / 'track.db'
    for _ in range(2):
        store, cfg = store_at(path)
        rec = tr.TrackRecorder(cfg, ['r1'], GAPS, store)
        for i in range(3):
            rec.add('r1', tr.SOURCE_ODOM, i * 0.5, WALL0 + i * 0.5, (float(i), 0.0, 0.0), 'odom')
        rec.close()
    with contextlib.closing(sqlite3.connect(path)) as conn:
        rows = conn.execute('SELECT boot, seq FROM track_point ORDER BY id').fetchall()
    assert [seq for _boot, seq in rows] == [1, 2, 3, 1, 2, 3]
    assert len({boot for boot, _seq in rows}) == 2 and all(boot for boot, _seq in rows)
