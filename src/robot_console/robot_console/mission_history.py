"""
임무 이력 조회 (C 임무 DB 읽기 전용, ROS 불필요). 작업 18, D-13.

C의 SQLite를 `mode=ro` URI로 짧게 열어 읽고 바로 닫는다. 쓰기 문장은 하나도 없다. C 스키마는 문서가 없어
현재 C 코드(fixed_mission.py·mission_bridge.py) 기준으로 읽으며, 표·열이 달라지면 그 부분만 「읽을 수 없음」으로
두고 나머지는 보여 준다. 모르는 필드·값은 받은 그대로 둔다.

읽는 표 (C 코드 기준, C 스키마 미문서)
  events(seq, event, snapshot)          snapshot = Mission 필드 JSON. 임무 단계 전이
  d_requests(seq, now, request, data)   D 요청 감사. data = {kind, operator, mission_id, hold_id,
                                        robot_id, accepted, reasons, note}
  d_replies(request, now, key, c_reply, a_result, watch)   C 답·A 결과 (JSON 글자)

시각: C가 남긴 ns 값이다. C가 시뮬 시간(use_sim_time)으로 돌았으면 벽시계가 아니므로 바꾸지 않고 받은 값 그대로
돌려준다 (CLOCK_NOTE). d_requests.now는 mission_node.now() = ROS 시계 ns로, Mission.last_ns와 같은 기준이다.

잠금: C는 기본 저널 모드(WAL 아님)라 읽는 동안 C의 쓰기가 기다린다. 그래서 문장마다 자동 커밋으로 끝내고
(isolation_level=None) fetchall 뒤 바로 연결을 닫는다. 대기 시간은 BUSY_TIMEOUT 0.2 s이며, 넘으면
「C가 쓰는 중」으로 알리고 포기한다 (C를 기다리게 하지 않는다).
"""
from collections import namedtuple
import json
import os
import sqlite3
import time
from urllib.parse import quote

BUSY_TIMEOUT = 0.2
DEFAULT_LIMIT = 50
MAX_LIMIT = 500
MAX_MID_CHARS = 128
CLOCK_NOTE = ('ROS 시각: 임무 서버 기록 그대로(시뮬 시간일 수 있고 벽시계 아님, 실행이 다르면 비교 못 함). '
              'PC 시각: 임무 서버가 기록한 PC 벽시계(UTC)를 이 브라우저의 현지 시각으로 보임')
SCHEMA_NOTE = '임무 서버 DB 설명서: 인터페이스 문서 8.8절 (스키마 버전은 아래)'

# 전이 표에서 앞 줄과 달라진 것을 알려 줄 Mission 필드 (순서대로)
CHANGE_FIELDS = ('phase', 'point', 'goal_seq', 'return_seq', 'result', 'reason', 'mode',
                 'recovering', 'received', 'unreceived', 'cancel_sent', 'last_goal')

STATUS_TEXT = {
    'ok': '',
    'disabled': '임무 이력이 꺼져 있습니다 (mission_db_path가 빈 값). '
                '임무 서버의 DB 파일 경로를 mission_db_path에 적으세요.',
    'memory': '임무 서버 DB가 메모리(:memory:)라 읽을 수 없습니다. DB 경로 없음.',
    'no_file': 'DB 파일이 없습니다.',
    'locked': '임무 서버가 쓰는 중입니다. 잠시 뒤 다시 시도하세요 (기다리지 않고 포기했습니다).',
    'error': 'DB를 읽을 수 없습니다.',
}


class HistoryError(Exception):
    """DB 전체를 읽을 수 없을 때. status는 STATUS_TEXT의 키."""

    def __init__(self, status, detail=''):
        super().__init__(detail or STATUS_TEXT[status])
        self.status = status
        self.detail = detail


def base_result(path):
    """모든 응답에 공통인 머리: 경로·읽은 시각·기준."""
    return {'status': 'ok', 'message': '', 'db_path': path or '', 'read_wall': time.time(),
            'clock_note': CLOCK_NOTE, 'schema_note': SCHEMA_NOTE}


def failure(path, error):
    """HistoryError를 응답 머리에 담는다 (상태 문구가 든 응답)."""
    out = base_result(path)
    out['status'] = error.status
    out['message'] = STATUS_TEXT[error.status] + (f' ({error.detail})' if error.detail else '')
    return out


def _is_locked(error):
    text = str(error).lower()
    return 'locked' in text or 'busy' in text


def open_readonly(path):
    """읽기 전용으로 연다 (쓰기 문장 불가). 못 열면 HistoryError."""
    if not path:
        raise HistoryError('disabled')
    if path.strip() == ':memory:' or path.startswith('file::memory:'):
        raise HistoryError('memory')
    if not os.path.isfile(path):
        raise HistoryError('no_file', path)
    uri = 'file:' + quote(os.path.abspath(path)) + '?mode=ro'
    try:
        # isolation_level=None: 문장마다 자동 커밋이라 트랜잭션을 열어 두지 않는다.
        db = sqlite3.connect(uri, uri=True, timeout=BUSY_TIMEOUT, isolation_level=None)
        db.execute('PRAGMA query_only=ON')
        return db
    except sqlite3.Error as e:
        raise _classify(e) from e


def _classify(error):
    if _is_locked(error):
        return HistoryError('locked', str(error))
    return HistoryError('error', str(error))


def _section(db, sql, args=()):
    """
    한 표를 읽는다. 성공하면 ({'ok': True}, 행 목록), 표·열 문제면 ({'ok': False, 'reason'}, []).

    잠김은 이 부분만의 문제가 아니라 DB 전체 문제이므로 HistoryError로 올린다.
    """
    try:
        return {'ok': True}, db.execute(sql, args).fetchall()
    except sqlite3.Error as e:
        if _is_locked(e):
            raise HistoryError('locked', str(e)) from e
        return {'ok': False, 'reason': f'읽을 수 없음: {e}'}, []


def _snapshot(text):
    """Snapshot 글자를 JSON 객체로 읽어 (dict, None) 또는 (None, 이유)로 돌려준다."""
    try:
        data = json.loads(text)
    except (TypeError, ValueError) as e:
        return None, f'JSON을 읽을 수 없음: {e}'
    if not isinstance(data, dict):
        return None, f'JSON 객체가 아님: {type(data).__name__}'
    return data, None


EventRow = namedtuple('EventRow', 'seq event data why wall_ms run_id')

VERSION_TEXT = {
    0: '12-22 이전 형식(버전 0): 실제 시각·실행 구분 없음',
    1: '버전 1',
}


def columns_of(db, table):
    """표의 열 이름 집합. 표가 없거나 읽을 수 없으면 빈 집합."""
    try:
        return {row[1] for row in db.execute(f'PRAGMA table_info({table})').fetchall()}
    except sqlite3.Error as e:
        if _is_locked(e):
            raise HistoryError('locked', str(e)) from e
        return set()


def schema_info(db):
    """
    PRAGMA user_version과 새 열·표가 실제로 있는지 (인터페이스 문서 8.8절).

    버전으로 안내 문구를 정하고 (0: 이전 형식, 1: 지금, 그 위: 모르는 형식), 열은 실제로 있는지 따로 본다.
    버전 1인데 열이 없는 깨진 파일은 문구에 「열 없음」을 더하고, 읽을 수 있는 열만으로 읽는다.
    """
    try:
        version = db.execute('PRAGMA user_version').fetchone()[0]
    except sqlite3.Error as e:
        if _is_locked(e):
            raise HistoryError('locked', str(e)) from e
        version = None
    events = columns_of(db, 'events')
    runs = columns_of(db, 'runs')
    info = {'version': version, 'has_wall': 'wall_ms' in events, 'has_run': 'run_id' in events,
            'has_runs': {'id', 'env'} <= runs}
    if version is None:
        text = '스키마 버전을 읽을 수 없음'
    elif version in VERSION_TEXT:
        text = VERSION_TEXT[version]
    else:
        text = f'모르는 형식(버전 {version}): 알고 있는 열만 읽음'
    complete = info['has_wall'] and info['has_run'] and info['has_runs']
    if version is not None and version >= 1 and not complete:
        text += ' — 읽을 수 없음: 버전 1에 있어야 할 열·표(wall_ms, run_id, runs)가 없음'
    info['text'] = text
    return info


def _event_rows(db, info=None):
    """events를 읽어 (부분 상태, [EventRow])로 돌려준다. wall_ms·run_id는 열이 있을 때만 읽는다."""
    info = info or schema_info(db)
    cols = 'seq,event,snapshot'
    cols += ',wall_ms' if info['has_wall'] else ',NULL'
    cols += ',run_id' if info['has_run'] else ',NULL'
    part, rows = _section(db, f'SELECT {cols} FROM events ORDER BY seq')
    out = []
    for seq, event, text, wall_ms, run_id in rows:
        data, why = _snapshot(text)
        out.append(EventRow(seq, event, data, why, wall_ms, run_id))
    return part, out


def read_runs(db):
    """
    실행 표(runs)를 ({부분 상태}, {id: {env, wall_ms, config_version}})로 읽는다.

    표나 id·env 열이 없으면 ({'ok': False, 'reason'}, {}). 통계와 이력 상세가 함께 쓴다.
    """
    cols = columns_of(db, 'runs')
    if not {'id', 'env'} <= cols:
        return {'ok': False, 'reason': '읽을 수 없음: runs 표(id, env 열)가 없음'}, {}
    sel = 'id,env,' + ('wall_ms' if 'wall_ms' in cols else 'NULL') + ',' + (
        'config_version' if 'config_version' in cols else 'NULL')
    part, rows = _section(db, f'SELECT {sel} FROM runs')
    return part, {r[0]: {'env': r[1], 'wall_ms': r[2], 'config_version': r[3]} for r in rows}


# 끝난 단계 (임무 서버 fixed_mission.CLOSED 복사, mission_stats.CLOSED와 같은 값)
CLOSED_PHASES = ('completed', 'unreceived', 'cancelled', 'rejected')


def elapsed_of(transitions):
    """
    임무 하나의 걸린 시간 = 마지막 전이 시각 − 첫 전이 시각 (작업 24 R6). 순수 함수.

    transitions는 seq 순서의 전이 dict 목록(wall_ms·last_ns·phase 키). 돌려주는 값:
      {'ok': True, 'seconds', 'clock': 'PC'|'ROS', 'ongoing': 진행 중인지}
      {'ok': False, 'reason': 계산하지 않는 이유, 'ongoing': ...}
    모든 전이에 wall_ms가 있으면 PC 시각으로, 아니면 ROS 시각(last_ns)으로 계산한다. 전이가 1건 이하이거나 시각이
    없거나 시각이 뒤로 가면(실행이 바뀐 것) 계산하지 않는다. 진행 중은 마지막 단계가 끝난 단계가 아닌 경우다.
    """
    last_phase = transitions[-1].get('phase') if transitions else None
    ongoing = bool(transitions) and last_phase not in CLOSED_PHASES
    out = {'ok': False, 'ongoing': ongoing}
    if len(transitions) <= 1:
        return {**out, 'reason': '전이가 1건 이하'}
    walls = [ms_of(t.get('wall_ms')) for t in transitions]
    if all(w is not None for w in walls):
        seconds = (walls[-1] - walls[0]) / 1000
        if seconds < 0:
            return {**out, 'reason': 'PC 시각이 뒤로 감'}
        return {'ok': True, 'seconds': seconds, 'clock': 'PC', 'ongoing': ongoing}
    ns = [t.get('last_ns') for t in transitions]
    if not all(isinstance(v, int) and not isinstance(v, bool) and v > 0 for v in ns):
        return {**out, 'reason': '시각이 없는 전이가 있음'}
    if any(b < a for a, b in zip(ns, ns[1:])):
        return {**out, 'reason': 'ROS 시각이 뒤로 감 (실행이 바뀜)'}
    return {'ok': True, 'seconds': (ns[-1] - ns[0]) / 1e9, 'clock': 'ROS', 'ongoing': ongoing}


def ms_of(value):
    """wall_ms 값이 날짜 계산에 쓸 수 있는 정수면 그 값, 아니면 None (NULL·글자 등)."""
    return value if isinstance(value, int) and not isinstance(value, bool) else None


def _mid_of(data):
    mid = data.get('mid') if data else None
    return mid if isinstance(mid, str) else None


def parse_ms(text, name):
    """since_ms·until_ms 글자를 UTC Unix ms 정수로. 비면 None, 숫자가 아니거나 너무 길면 ValueError."""
    if text is None or text == '':
        return None
    if not text.isascii() or not text.isdigit() or len(text) > 15:
        raise ValueError(f'{name}은 UTC Unix ms(0 이상 15자리 이하 정수)여야 합니다: {text!r}')
    return int(text)


def check_range(since_ms, until_ms):
    """시작이 끝보다 크거나 같으면 ValueError (시작 이상, 끝 미만)."""
    if since_ms is not None and until_ms is not None and since_ms >= until_ms:
        raise ValueError(f'since_ms({since_ms})는 until_ms({until_ms})보다 작아야 합니다')


def list_missions(path, query='', limit=DEFAULT_LIMIT, since_ms=None, until_ms=None):
    """
    임무 목록 (최근 사건 순). mid 부분 검색(대소문자 무시)과 개수 제한.

    since_ms·until_ms는 임무가 처음 기록된 행의 wall_ms 기준(시작 이상, 끝 미만, UTC Unix ms).
    wall_ms가 없는 임무는 날짜 조건이 있으면 빼고 개수를 알린다. 버전 0 파일은 날짜 조건을 쓸 수 없어
    조건 없이 보이며 그 사실을 date_filter에 적는다. 순서는 seq 그대로이고 시각으로 정렬하지 않는다.
    """
    out = base_result(path)
    db = None
    try:
        db = open_readonly(path)
        info = schema_info(db)
        part, rows = _event_rows(db, info)
    except HistoryError as e:
        return failure(path, e)
    finally:
        if db is not None:
            db.close()
    out.update(schema_version=info['version'], schema_text=info['text'], events=part)
    groups, broken = {}, 0
    for row in rows:
        mid = _mid_of(row.data)
        if mid is None:
            broken += 1
            continue
        data = row.data
        g = groups.setdefault(mid, {'mid': mid, 'first_seq': row.seq, 'events': 0,
                                    'first_ns': None, 'last_ns': None,
                                    'first_wall_ms': row.wall_ms, 'first_run_id': row.run_id})
        g['events'] += 1
        g['last_seq'] = row.seq
        g['event'] = row.event
        g['last_wall_ms'] = row.wall_ms
        g['last_run_id'] = row.run_id
        for key in ('phase', 'result', 'reason', 'mode', 'point', 'recovering'):
            g[key] = data.get(key)
        ns = data.get('last_ns')
        if isinstance(ns, int) and not isinstance(ns, bool) and ns > 0:
            g['last_ns'] = ns if g['last_ns'] is None else max(g['last_ns'], ns)
            if g['first_ns'] is None:
                g['first_ns'] = ns
    needle = (query or '').strip().lower()
    missions = [g for g in groups.values() if needle in g['mid'].lower()]
    flt = {'since_ms': since_ms, 'until_ms': until_ms, 'applied': False, 'excluded_no_wall': 0,
           'note': ''}
    if since_ms is not None or until_ms is not None:
        if not info['has_wall']:
            flt['note'] = ('날짜 조건을 쓸 수 없음: 이 파일에는 실제 시각(wall_ms)이 없습니다 '
                           '(12-22 이전 형식). 조건 없이 보입니다.')
        else:
            flt['applied'] = True
            kept = []
            for g in missions:
                ms = ms_of(g['first_wall_ms'])
                if ms is None:
                    flt['excluded_no_wall'] += 1
                elif (since_ms is None or ms >= since_ms) and (until_ms is None or ms < until_ms):
                    kept.append(g)
            missions = kept
    missions.sort(key=lambda g: g['last_seq'], reverse=True)
    out['total'] = len(missions)
    out['missions'] = missions[:limit]
    out['date_filter'] = flt
    out['unreadable_rows'] = broken
    return out


def _changes(prev, data):
    """앞 snapshot과 달라진 CHANGE_FIELDS를 [{field, old, new}]로. 앞이 없으면 빈 목록."""
    if prev is None:
        return []
    return [{'field': f, 'old': prev.get(f), 'new': data.get(f)} for f in CHANGE_FIELDS
            if prev.get(f) != data.get(f)]


def _json_or_raw(text):
    """JSON 글자는 읽은 값으로, 아니면 받은 글자 그대로."""
    if text is None:
        return None
    try:
        return json.loads(text)
    except (TypeError, ValueError):
        return text


def _requests(db, mid):
    """mid에 걸린 D 요청과 그 C 답·A 결과. (부분 상태, 목록)."""
    cols = columns_of(db, 'd_requests')
    part, rows = _section(
        db, 'SELECT seq,now,request,data,' + ('wall_ms' if 'wall_ms' in cols else 'NULL') + ','
        + ('run_id' if 'run_id' in cols else 'NULL') + ' FROM d_requests ORDER BY seq')
    replies = {}
    rpart, rrows = _section(db, 'SELECT request,c_reply,a_result FROM d_replies')
    for request, c_reply, a_result in rrows:
        replies[request] = (_json_or_raw(c_reply), _json_or_raw(a_result))
    out = []
    for seq, now, request, text, wall_ms, run_id in rows:
        data = _json_or_raw(text)
        if not isinstance(data, dict):
            continue    # 임무와 연결할 수 없다 (mission_id 없음)
        if data.get('mission_id') != mid:
            continue
        c_reply, a_result = replies.get(request, (None, None))
        out.append({'seq': seq, 'now': now, 'wall_ms': wall_ms, 'run_id': run_id,
                    'request': request, 'kind': data.get('kind'),
                    'operator': data.get('operator'), 'accepted': data.get('accepted'),
                    'reasons': data.get('reasons'), 'hold_id': data.get('hold_id'),
                    'robot_id': data.get('robot_id'), 'c_reply': c_reply, 'a_result': a_result})
    if part['ok'] and not rpart['ok']:
        part = {'ok': True, 'note': '임무 서버 답·로봇 결과: ' + rpart['reason']}
    return part, out


def mission_detail(path, mid):
    """
    임무 하나의 시간순 전이와 관련 요청. DB에 그 임무가 없으면 응답에 not_found=True.

    events 자체를 못 읽으면 transitions 부분만 「읽을 수 없음」이고, 요청 부분은 따로 읽는다.
    """
    out = base_result(path)
    db = None
    try:
        db = open_readonly(path)
        info = schema_info(db)
        part, rows = _event_rows(db, info)
        rpart, requests = _requests(db, mid)
        runs_part, runs = read_runs(db) if info['has_runs'] else ({'ok': False, 'reason': ''}, {})
    except HistoryError as e:
        return failure(path, e)
    finally:
        if db is not None:
            db.close()
    transitions, prev, bad = [], None, 0
    for row in rows:
        seq, event, data = row.seq, row.event, row.data
        if data is None:
            # mid를 알 수 없는 줄은 어느 임무 것인지 모른다. 개수만 알린다.
            bad += 1
            continue
        if _mid_of(data) != mid:
            continue
        transitions.append({
            'seq': seq, 'event': event, 'wall_ms': row.wall_ms, 'run_id': row.run_id,
            'phase': data.get('phase'), 'point': data.get('point'),
            'goal_seq': data.get('goal_seq'), 'return_seq': data.get('return_seq'),
            'last_goal': data.get('last_goal'), 'result': data.get('result'),
            'result_ns': data.get('result_ns'), 'ended_ns': data.get('ended_ns'),
            'reason': data.get('reason'), 'mode': data.get('mode'),
            'recovering': data.get('recovering'), 'last_ns': data.get('last_ns'),
            'changes': _changes(prev, data)})
        prev = data
    out.update(schema_version=info['version'], schema_text=info['text'])
    out['mid'] = mid
    out['transitions_status'] = part
    out['transitions'] = transitions
    out['unreadable_rows'] = bad
    out['requests_status'] = rpart
    out['requests'] = requests
    out['elapsed'] = elapsed_of(transitions)
    used = {t['run_id'] for t in transitions if t['run_id'] is not None}
    out['runs'] = {rid: runs[rid] for rid in used if rid in runs} if runs_part['ok'] else {}
    out['not_found'] = bool(part['ok'] and not transitions and bad == 0)
    return out


def parse_limit(text):
    """Limit 글자를 1..MAX_LIMIT 정수로 읽는다. 아니면 ValueError."""
    if text is None or text == '':
        return DEFAULT_LIMIT
    if not text.isascii() or not text.isdigit():
        raise ValueError(f'limit은 1 이상의 정수여야 합니다: {text!r}')
    value = int(text)
    if not 1 <= value <= MAX_LIMIT:
        raise ValueError(f'limit은 1~{MAX_LIMIT}이어야 합니다: {value}')
    return value


def check_mid(text):
    """Mid 글자를 검사해 돌려준다. 비었거나 너무 길면 ValueError."""
    if not text:
        raise ValueError('mid가 없습니다')
    if len(text) > MAX_MID_CHARS:
        raise ValueError(f'mid가 너무 깁니다 ({len(text)} > {MAX_MID_CHARS})')
    return text
