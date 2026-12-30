"""
위치 기록을 로봇별·임무별로 저장하고 찾는 시험 (작업 49 R13).

기대값 출처: _workspace/49_instruction_track_record.md R13
  (a) (로봇 ID, 임무 ID)로 바로 찾는다(색인). 임무가 없을 때의 표본도 「임무 없음」으로 남긴다
  (b) 임무 ID는 그 로봇에 배정된 임무만 붙인다. 짝을 모르면 「임무는 있으나 로봇 짝 모름」으로 구분한다
  (c) 임무가 바뀌는 시각에 표본을 남겨 임무별 구간의 처음·끝이 비지 않게 한다 (R2의 줄이기보다 우선)
  (d) 목록: 로봇별로 기록이 있는 임무 ID, 처음·끝 시각, 표본 수, 끊긴 구간 수. 인자로 로봇·기간
  (e) 임무 ID만 주면 그 임무의 모든 로봇을 로봇별로 묶는다
  (f) 보관 규칙으로 한 임무의 기록이 중간에서 잘리면 목록에 「일부만 남음」
가상 시계(단조 t, 벽시계 WALL0 + t)로 돌린다.
"""
import sqlite3

import pytest
from robot_console import track_record as tr
from robot_console.track_record import SOURCE_ODOM, SOURCE_STATUS, TrackConfig, TrackRecorder

WALL0 = 1_700_000_000.0
GAPS = {SOURCE_ODOM: 1.0, SOURCE_STATUS: 2.0}
DAY = 86400.0


def recorder(store=None, **config):
    """로봇 r1·r2를 가진 기록기를 만든다."""
    return TrackRecorder(TrackConfig(**config), ['r1', 'r2'], GAPS, store)


def feed(rec, t, x=0.0, mission=None, pair=None, robot='r1', source=SOURCE_ODOM, valid=None,
         wall=None):
    """단조 시각 t에 위치 하나를 넣는다. 벽시계는 따로 주지 않으면 WALL0 + t."""
    return rec.add(robot, source, t, WALL0 + t if wall is None else wall, (x, 0.0, 0.0), 'odom',
                   valid, mission, pair)


def ms(t):
    """단조 시각 t에 해당하는 벽시계 ms."""
    return int((WALL0 + t) * 1000)


def xs(result):
    """조회 결과의 x값을 구간별 목록으로."""
    return [[p['x'] for p in s['points']] for s in result['segments']]


def entries(index, robot='r1'):
    """목록에서 그 로봇의 {(임무, 짝): 항목}."""
    return {(e['mission'], e['pair']): e for e in index['robots'][robot]}


def store_at(path, clock=lambda: WALL0, **config):
    """그 경로의 저장소를 스레드 없이 연다 (service()를 직접 돌린다)."""
    cfg = TrackConfig(db_path=str(path), **config)
    return tr.TrackStore(cfg, clock=clock, busy_sec=0.05).start(thread=False), cfg


# --- (a)(b) 로봇별·임무별 --------------------------------------------------

def test_two_robots_on_different_missions_are_found_separately():
    """로봇 2대가 서로 다른 임무를 하면 (로봇, 임무)로 각자의 기록만 나온다 (R13 a)."""
    rec = recorder()
    for i in range(4):
        feed(rec, i * 0.5, float(i), 'M-1', robot='r1')
        feed(rec, i * 0.5, 10.0 + i, 'M-2', robot='r2')
    assert xs(rec.query('r1', mission='M-1')) == [[0.0, 1.0, 2.0, 3.0]]
    assert xs(rec.query('r2', mission='M-2')) == [[10.0, 11.0, 12.0, 13.0]]
    assert rec.query('r1', mission='M-2')['segments'] == []       # 남의 임무는 나오지 않는다
    assert rec.query('r2', mission='M-1')['segments'] == []
    index = rec.index()
    assert set(entries(index, 'r1')) == {('M-1', tr.PAIR_ASSIGNED)}
    assert set(entries(index, 'r2')) == {('M-2', tr.PAIR_ASSIGNED)}
    assert entries(index, 'r2')[('M-2', tr.PAIR_ASSIGNED)]['samples'] == 4


def test_samples_without_a_mission_are_kept_as_no_mission():
    """임무가 없을 때의 표본도 버리지 않고 「임무 없음」으로 남는다 (R13 a)."""
    rec = recorder()
    for i in range(3):
        feed(rec, i * 0.5, float(i))
    entry = entries(rec.index())[(None, tr.PAIR_NONE)]
    assert (entry['samples'], entry['first_ms'], entry['last_ms']) == (3, ms(0.0), ms(1.0))
    assert entry['pair_label'] == '임무 없음' and entry['partial'] is False
    assert [p['pair'] for s in rec.query('r1')['segments'] for p in s['points']] == ['none'] * 3


def test_unknown_pairing_is_kept_apart_from_assigned():
    """임무는 있으나 어느 로봇의 것인지 모르면 배정된 것과 구분해 남긴다. 추측해 붙이지 않는다 (R13 b)."""
    rec = recorder()
    for i in range(3):
        feed(rec, i * 0.5, float(i), 'M-5', tr.PAIR_UNKNOWN)
    for i in range(3, 6):
        feed(rec, i * 0.5, float(i), 'M-5', tr.PAIR_ASSIGNED)
    got = entries(rec.index())
    assert set(got) == {('M-5', tr.PAIR_UNKNOWN), ('M-5', tr.PAIR_ASSIGNED)}
    assert got[('M-5', tr.PAIR_UNKNOWN)]['pair_label'] == '임무는 있으나 로봇 짝 모름'
    assert got[('M-5', tr.PAIR_UNKNOWN)]['samples'] == 3
    out = rec.query('r1', mission='M-5')
    assert out['pairs'] == [tr.PAIR_ASSIGNED, tr.PAIR_UNKNOWN]
    # 짝 구분이 바뀌는 곳에서 구간이 나뉘고, 구간과 점이 구분을 싣는다
    assert [(s['pair'], s['begin_reason']) for s in out['segments']] == [
        (tr.PAIR_UNKNOWN, tr.BRK_START), (tr.PAIR_ASSIGNED, tr.BRK_PAIR)]
    assert {p['pair'] for p in out['segments'][0]['points']} == {tr.PAIR_UNKNOWN}
    assert xs(out) == [[0.0, 1.0, 2.0], [3.0, 4.0, 5.0]]


def test_mission_id_without_pair_argument_counts_as_assigned_and_bad_pair_is_refused():
    """짝 구분은 부르는 쪽이 정한다: 모르는 값은 거부하고, 임무가 없으면 늘 「임무 없음」이다."""
    rec = recorder()
    with pytest.raises(ValueError):
        feed(rec, 0.0, 0.0, 'M-1', 'maybe')
    with pytest.raises(ValueError):
        feed(rec, 0.0, 0.0, 'M-1', tr.PAIR_NONE)
    feed(rec, 0.0, 0.0, None, tr.PAIR_ASSIGNED)          # 임무 ID가 없으면 배정일 수 없다
    feed(rec, 0.5, 1.0, '', tr.PAIR_UNKNOWN)
    assert set(entries(rec.index())) == {(None, tr.PAIR_NONE)}


# --- (c) 임무가 바뀌는 시각 ------------------------------------------------

def test_mission_change_keeps_a_sample_even_inside_the_rate_limit():
    """임무가 바뀌면 초당 2개 한도 안이어도 앞 임무의 마지막 표본과 새 임무의 첫 표본을 남긴다 (R13 c)."""
    rec = recorder()
    feed(rec, 0.00, 0.0, 'M-1')
    assert feed(rec, 0.10, 1.0, 'M-1') is False          # R2: 한도 안이라 남기지 않는다
    assert feed(rec, 0.20, 2.0, 'M-2') is True           # 임무가 바뀌었다: 줄이기보다 우선
    assert feed(rec, 0.30, 3.0, 'M-2') is False
    assert feed(rec, 0.35, 4.0, None) is True            # 임무가 끝났다(임무 없음)도 바뀐 것이다
    got = entries(rec.index())
    first, second = got[('M-1', tr.PAIR_ASSIGNED)], got[('M-2', tr.PAIR_ASSIGNED)]
    assert (first['first_ms'], first['last_ms'], first['samples']) == (ms(0.00), ms(0.10), 2)
    assert (second['first_ms'], second['last_ms'], second['samples']) == (ms(0.20), ms(0.30), 2)
    assert got[(None, tr.PAIR_NONE)]['first_ms'] == ms(0.35)
    assert xs(rec.query('r1', mission='M-1')) == [[0.0, 1.0]]
    assert xs(rec.query('r1', mission='M-2')) == [[2.0, 3.0]]
    assert xs(rec.query('r1')) == [[0.0, 1.0, 2.0, 3.0, 4.0]]     # 받은 값만, 순서대로 (지어낸 점 없음)


def test_mission_change_is_per_robot_and_per_source():
    """한 로봇의 임무가 바뀌어도 다른 로봇·다른 출처의 줄이기는 그대로다."""
    rec = recorder()
    feed(rec, 0.0, 0.0, 'M-1', robot='r1')
    feed(rec, 0.0, 0.0, 'M-9', robot='r2')
    feed(rec, 0.1, 1.0, 'M-2', robot='r1')
    assert feed(rec, 0.1, 1.0, 'M-9', robot='r2') is False
    assert entries(rec.index(), 'r2')[('M-9', tr.PAIR_ASSIGNED)]['samples'] == 1


def test_pairing_change_also_keeps_a_sample():
    """같은 임무 ID라도 짝 구분이 바뀌면(모름 → 배정) 그 시각의 표본을 남긴다."""
    rec = recorder()
    feed(rec, 0.0, 0.0, 'M-1', tr.PAIR_UNKNOWN)
    assert feed(rec, 0.1, 1.0, 'M-1', tr.PAIR_ASSIGNED) is True


# --- (d) 목록 --------------------------------------------------------------

def test_index_counts_breaks_inside_a_mission_but_not_its_first_sample():
    """목록의 끊긴 구간 수는 그 임무 안에서 입력이 끊긴 횟수다. 임무의 첫 표본은 세지 않는다 (R13 d)."""
    rec = recorder()
    for t in (0.0, 0.5, 1.0):
        feed(rec, t, t, 'M-1')
    for t in (10.0, 10.5):                                # odom 단절 기한 1초를 넘겨 다시 옴
        feed(rec, t, t, 'M-1')
    for t in (30.0, 30.5):
        feed(rec, t, t, 'M-1')
    entry = entries(rec.index())[('M-1', tr.PAIR_ASSIGNED)]
    assert (entry['samples'], entry['breaks']) == (7, 2)
    assert (entry['first_ms'], entry['last_ms']) == (ms(0.0), ms(30.5))
    assert entry['by_source'] == {SOURCE_ODOM: {
        'samples': 7, 'first_ms': ms(0.0), 'last_ms': ms(30.5), 'invalid_samples': 0, 'breaks': 2}}


def test_index_counts_each_source_and_invalid_samples():
    """출처별로 따로 세고 위치 무효 표본 수를 알린다."""
    rec = recorder()
    feed(rec, 0.0, 0.0, 'M-1', source=SOURCE_ODOM)
    feed(rec, 0.0, 0.0, 'M-1', source=SOURCE_STATUS, valid=True)
    feed(rec, 0.5, 0.5, 'M-1', source=SOURCE_STATUS, valid=False)
    entry = entries(rec.index())[('M-1', tr.PAIR_ASSIGNED)]
    assert (entry['samples'], entry['invalid_samples'], entry['breaks']) == (3, 1, 0)
    assert entry['by_source'][SOURCE_STATUS]['samples'] == 2
    assert entry['by_source'][SOURCE_ODOM]['samples'] == 1


def test_index_takes_robot_and_time_range():
    """목록은 로봇과 기간으로 좁힌다. 모르는 로봇·기록 없는 로봇은 빈 목록이다 (R13 d)."""
    rec = recorder()
    for i in range(4):
        feed(rec, i * 0.5, float(i), 'M-1', robot='r1')
    for i in range(4, 8):
        feed(rec, i * 0.5, float(i), 'M-2', robot='r1')
    whole = rec.index()
    assert list(whole['robots']) == ['r1', 'r2'] and whole['robots']['r2'] == []
    assert [e['mission'] for e in whole['robots']['r1']] == ['M-1', 'M-2']     # 처음 시각순
    only = rec.index(robot_id='r1', since_ms=ms(2.0), until_ms=ms(3.0))
    assert list(only['robots']) == ['r1']
    assert only['range'] == {'since_ms': ms(2.0), 'until_ms': ms(3.0)}
    got = entries(only)
    assert set(got) == {('M-2', tr.PAIR_ASSIGNED)}
    assert (got[('M-2', tr.PAIR_ASSIGNED)]['samples'],
            got[('M-2', tr.PAIR_ASSIGNED)]['first_ms']) == (2, ms(2.0))
    assert rec.index(robot_id='nobody')['robots'] == {'nobody': []}


@pytest.mark.parametrize('params, expected', [
    ({}, {'robot_id': None, 'since_ms': None, 'until_ms': None}),
    ({'robot': ['r1'], 'since_ms': ['5']}, {'robot_id': 'r1', 'since_ms': 5, 'until_ms': None}),
])
def test_index_arguments_are_all_optional(params, expected):
    """목록 API의 인자는 모두 선택이다."""
    assert tr.parse_index_query(params) == expected


@pytest.mark.parametrize('params, word', [
    ({'since_ms': ['x']}, 'since_ms'),
    ({'since_ms': ['9'], 'until_ms': ['3']}, 'since_ms'),
    ({'robot': ['r1', 'r2']}, 'robot'),
    ({'robot': ['r' * 129]}, 'robot'),
    ({'mission': ['M-1']}, 'mission'),
    ({'max_points': ['5']}, 'max_points'),
])
def test_index_bad_arguments_are_refused(params, word):
    """목록 API의 잘못된 인자는 어느 인자인지 알리며 거부한다."""
    with pytest.raises(ValueError) as e:
        tr.parse_index_query(params)
    assert word in str(e.value)


# --- (e) 임무 ID만으로 -----------------------------------------------------

def test_mission_only_query_groups_every_robot_of_that_mission():
    """임무 ID만 주면 그 임무 ID가 적힌 모든 로봇을 로봇별로 묶어 준다 (R13 e)."""
    rec = recorder()
    for i in range(3):
        feed(rec, i * 0.5, float(i), 'M-1', robot='r1')
        feed(rec, i * 0.5, 10.0 + i, 'M-1', tr.PAIR_UNKNOWN, robot='r2')
    feed(rec, 5.0, 99.0, 'M-2', robot='r2')
    out = rec.query_mission('M-1')
    assert out['mission'] == 'M-1' and [r['robot'] for r in out['robots']] == ['r1', 'r2']
    assert xs(out['robots'][0]) == [[0.0, 1.0, 2.0]] and out['robots'][0]['pairs'] == ['assigned']
    assert xs(out['robots'][1]) == [[10.0, 11.0, 12.0]]
    assert out['robots'][1]['pairs'] == ['unknown']
    assert [r['robot'] for r in rec.query_mission('M-2')['robots']] == ['r2']
    assert rec.query_mission('M-none')['robots'] == []


def test_mission_only_query_applies_max_points_per_robot():
    """임무 ID만으로 찾을 때 최대 점 수는 로봇마다 따로 적용하고 솎았다고 알린다."""
    rec = recorder()
    for i in range(40):
        feed(rec, i * 0.5, float(i), 'M-1', robot='r1')
    for i in range(5):
        feed(rec, i * 0.5, float(i), 'M-1', robot='r2')
    first, second = rec.query_mission('M-1', max_points=10)['robots']
    assert first['thinned'] is True and first['returned_points'] <= 10
    assert second['thinned'] is False and second['returned_points'] == 5


def test_query_arguments_accept_mission_without_robot():
    """조회 인자: robot 없이 mission만 와도 된다. 둘 다 없으면 거부한다 (R13 e)."""
    got = tr.parse_query({'mission': ['M-1']})
    assert (got['robot_id'], got['mission']) == (None, 'M-1')
    assert tr.parse_query({'robot': ['r1'], 'mission': ['M-1']})['robot_id'] == 'r1'
    with pytest.raises(ValueError):
        tr.parse_query({'source': ['odom']})
    with pytest.raises(ValueError):
        tr.parse_query({'mission': ['M-1'], 'since_ms': ['1']})


# --- (f) 일부만 남음 -------------------------------------------------------

def test_memory_window_cutting_a_mission_marks_it_partial():
    """파일 저장이 꺼져 있을 때 메모리 보관 시간으로 임무의 앞이 잘리면 「일부만 남음」이다."""
    rec = recorder(memory_min=1.0)
    for t in (0.0, 30.0, 50.0):
        feed(rec, t, t, 'M-1')
    assert entries(rec.index())[('M-1', tr.PAIR_ASSIGNED)]['partial'] is False
    feed(rec, 70.0, 70.0, 'M-1')                          # 60초 창: 0.0의 표본이 빠진다
    entry = entries(rec.index())[('M-1', tr.PAIR_ASSIGNED)]
    assert (entry['partial'], entry['samples'], entry['first_ms']) == (True, 3, ms(30.0))
    feed(rec, 200.0, 200.0, 'M-2')                        # M-1이 모두 빠졌다: 목록에서도 사라진다
    assert set(entries(rec.index())) == {('M-2', tr.PAIR_ASSIGNED)}
    assert entries(rec.index())[('M-2', tr.PAIR_ASSIGNED)]['partial'] is False


def test_keep_days_cutting_a_mission_marks_it_partial_in_the_file(tmp_path):
    """보관 기간으로 한 임무의 기록이 중간에서 잘리면 목록에 일부만 남음으로 나온다 (R13 f)."""
    path = tmp_path / 'track.db'
    now = [WALL0]
    store, cfg = store_at(path, clock=lambda: now[0])
    rec = TrackRecorder(cfg, ['r1'], GAPS, store)
    plan = [(8.0, 'M-old'), (7.5, 'M-old'), (7.2, 'M-cut'), (6.5, 'M-cut'), (6.0, 'M-cut'),
            (1.0, 'M-new'), (0.5, 'M-new')]
    for i, (age_days, mission) in enumerate(plan):
        feed(rec, i * 10.0, float(i), mission, wall=WALL0 - age_days * DAY)
    store.service(0.0)                                    # 쓰고 보관 정리: 7일 넘은 셋을 지운다
    assert store.view()['deleted'] == 3
    rec.close()
    # 다시 띄운 관제(메모리는 비어 있다)의 목록은 파일에서 나온다
    again_store, cfg = store_at(path, clock=lambda: now[0])
    again = TrackRecorder(cfg, ['r1'], GAPS, again_store)
    index = again.index()
    assert index['read_from'] == tr.MODE_FILE
    got = entries(index)
    # 다 지워진 임무(M-old)는 목록에 없다
    assert set(got) == {('M-cut', tr.PAIR_ASSIGNED), ('M-new', tr.PAIR_ASSIGNED)}
    assert (got[('M-cut', tr.PAIR_ASSIGNED)]['partial'],
            got[('M-cut', tr.PAIR_ASSIGNED)]['samples']) == (True, 2)
    assert got[('M-new', tr.PAIR_ASSIGNED)]['partial'] is False
    # 더 지나 M-cut이 모두 지워지면 표시도 함께 사라진다
    now[0] = WALL0 + 2.0 * DAY
    again_store.service(1000.0)
    assert set(entries(again.index())) == {('M-new', tr.PAIR_ASSIGNED)}
    again.close()
    with sqlite3.connect(path) as conn:
        assert conn.execute('SELECT COUNT(*) FROM track_cut').fetchone()[0] == 0


def test_size_limit_cutting_a_mission_marks_it_partial(tmp_path):
    """크기 한도로 오래된 것을 지워 임무가 잘려도 일부만 남음으로 나온다 (R13 f)."""
    path = tmp_path / 'track.db'
    store, cfg = store_at(path, max_mb=0.25, queue_max=50000)
    for i in range(20000):
        store.put((ms(i), 'r1', SOURCE_ODOM, 'odom', float(i), 0.0, 0.0, None,
                   'M-big' if i < 19990 else 'M-last', tr.PAIR_ASSIGNED, ''))
    store.service(0.0)
    assert store.view()['deleted'] > 0
    rec = TrackRecorder(cfg, ['r1'], GAPS, store)
    got = entries(rec.index())
    assert got[('M-big', tr.PAIR_ASSIGNED)]['partial'] is True
    assert got[('M-last', tr.PAIR_ASSIGNED)] == {
        'mission': 'M-last', 'pair': tr.PAIR_ASSIGNED, 'pair_label': '이 로봇에 배정된 임무',
        'first_ms': ms(19990), 'last_ms': ms(19999), 'samples': 10, 'breaks': 0,
        'invalid_samples': 0, 'partial': False,
        'by_source': {SOURCE_ODOM: {'samples': 10, 'first_ms': ms(19990), 'last_ms': ms(19999),
                                    'invalid_samples': 0, 'breaks': 0}}}
    rec.close()


# --- (a) 파일 --------------------------------------------------------------

def test_file_has_an_index_on_robot_and_mission_and_lookups_use_it(tmp_path):
    """파일에 (로봇 ID, 임무 ID) 색인이 있고, 그 둘로 찾는 조회가 그 색인을 쓴다 (R13 a)."""
    path = tmp_path / 'track.db'
    store, _cfg = store_at(path)
    store.close()
    with sqlite3.connect(path) as conn:
        columns = [r[2] for r in conn.execute("PRAGMA index_info('track_point_robot_mission')")]
        plan = ' '.join(r[3] for r in conn.execute(
            'EXPLAIN QUERY PLAN SELECT MIN(t_ms), MAX(t_ms) FROM track_point'
            ' WHERE robot = ? AND mission = ?', ('r1', 'M-1')))
        by_mission = ' '.join(r[3] for r in conn.execute(
            'EXPLAIN QUERY PLAN SELECT DISTINCT robot FROM track_point WHERE mission = ?',
            ('M-1',)))
    assert columns[:2] == ['robot', 'mission']
    assert 'track_point_robot_mission' in plan and 'SCAN' not in plan
    assert 'INDEX' in by_mission and 'SCAN' not in by_mission


def test_file_keeps_mission_and_pairing_across_restart(tmp_path):
    """파일에 쓴 임무 ID·짝 구분·임무 없음은 관제를 다시 띄운 뒤에도 그대로 찾는다 (R13 a·b·e)."""
    path = tmp_path / 'track.db'
    store, cfg = store_at(path)
    first = TrackRecorder(cfg, ['r1', 'r2'], GAPS, store)
    for i in range(3):
        feed(first, i * 0.5, float(i), 'M-1', robot='r1')
        feed(first, i * 0.5, 10.0 + i, 'M-1', tr.PAIR_UNKNOWN, robot='r2')
    feed(first, 5.0, 50.0, None, robot='r1')
    first.close()
    with sqlite3.connect(path) as conn:
        assert conn.execute('SELECT robot, mission, pair, COUNT(*) FROM track_point'
                            ' GROUP BY robot, mission, pair ORDER BY robot, pair').fetchall() == [
            ('r1', 'M-1', 'assigned', 3), ('r1', None, 'none', 1), ('r2', 'M-1', 'unknown', 3)]
    # 로봇 목록이 달라진 관제(r2가 설정에 없음)에서도 임무 ID만으로 두 로봇이 모두 나온다
    store, cfg = store_at(path)
    second = TrackRecorder(cfg, ['r1'], GAPS, store)
    out = second.query_mission('M-1')
    assert [(r['robot'], r['pairs']) for r in out['robots']] == [
        ('r1', ['assigned']), ('r2', ['unknown'])]
    assert xs(out['robots'][1]) == [[10.0, 11.0, 12.0]]
    index = second.index()
    assert set(index['robots']) == {'r1', 'r2'}
    assert set(entries(index, 'r1')) == {('M-1', tr.PAIR_ASSIGNED), (None, tr.PAIR_NONE)}
    assert entries(index, 'r2')[('M-1', tr.PAIR_UNKNOWN)]['samples'] == 3
    second.close()


def test_index_joins_file_and_memory_without_counting_twice(tmp_path):
    """목록은 파일의 옛 기록과 메모리의 새 기록을 합쳐 세고, 겹치는 줄을 두 번 세지 않는다."""
    path = tmp_path / 'track.db'
    store, cfg = store_at(path)
    first = TrackRecorder(cfg, ['r1'], GAPS, store)
    for i in range(4):
        feed(first, i * 0.5, float(i), 'M-1')
    first.close()
    store, cfg = store_at(path)
    second = TrackRecorder(cfg, ['r1'], GAPS, store)
    for i in range(3):
        feed(second, 100.0 + i * 0.5, float(i), 'M-1')
    store.service(0.0)                                    # 새 줄이 파일에도 들어갔다 (메모리와 겹친다)
    entry = entries(second.index())[('M-1', tr.PAIR_ASSIGNED)]
    assert (entry['samples'], entry['first_ms'], entry['last_ms']) == (7, ms(0.0), ms(101.0))
    assert entry['breaks'] == 1                           # 다시 띄운 자리(console_start)가 임무 안의 끊김이다
    second.close()


def test_index_falls_back_to_memory_when_the_file_cannot_be_read(tmp_path):
    """목록을 만들다 파일을 읽지 못하면 메모리 기록으로 답하고 사유를 알린다."""
    path = tmp_path / 'track.db'
    store, cfg = store_at(path)
    rec = TrackRecorder(cfg, ['r1'], GAPS, store)
    feed(rec, 0.0, 0.0, 'M-1')
    store.service(0.0)
    path.unlink()                                         # 밖에서 파일이 사라졌다
    for extra in ('track.db-wal', 'track.db-shm'):
        (tmp_path / extra).unlink(missing_ok=True)
    index = rec.index()
    assert index['file_error'] and entries(index)[('M-1', tr.PAIR_ASSIGNED)]['samples'] == 1
    out = rec.query_mission('M-1')
    assert out['file_error'] and [r['robot'] for r in out['robots']] == ['r1']
    rec.close()
