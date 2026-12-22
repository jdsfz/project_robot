"""
임무 이력 조회 시험 (작업 18, D-13): 임시 SQLite에 임무 서버와 같은 표를 만들어 읽기 전용 조회를 확인한다.

events·approvals·dispatch_log는 임무 서버의 실제 Controller가 만든 표를 쓴다 (robot_mission을 가져올 수 있을 때).
가져올 수 없으면 아래 복사본을 쓴다. 복사 출처: robot_mission/fixed_mission.py Controller.__init__,
robot_mission/mission_bridge.py (d_requests·d_replies, 임무 서버 임시 스키마·미문서).
"""
from dataclasses import asdict
from http.client import HTTPConnection
from http.server import ThreadingHTTPServer
import json
import sqlite3
import threading

import pytest

from robot_console import mission_history as mh
from robot_console.web_api import make_handler

try:
    from robot_mission.fixed_mission import Controller, Mission
except ImportError:   # pragma: no cover - robot_mission 없이 시험할 때
    Controller = Mission = None

BRIDGE_DDL = """
CREATE TABLE IF NOT EXISTS d_requests(seq INTEGER PRIMARY KEY AUTOINCREMENT, now INTEGER,
    request TEXT, data TEXT);
CREATE TABLE IF NOT EXISTS d_replies(request TEXT PRIMARY KEY, now INTEGER, key TEXT,
    c_reply TEXT, a_result TEXT, watch TEXT);
"""
COPY_DDL = """
CREATE TABLE IF NOT EXISTS approvals(mid TEXT PRIMARY KEY, obs TEXT UNIQUE);
CREATE TABLE IF NOT EXISTS events(seq INTEGER PRIMARY KEY, event TEXT, snapshot TEXT);
CREATE TABLE IF NOT EXISTS dispatch_log(seq INTEGER PRIMARY KEY, kind TEXT, now INTEGER,
    request TEXT UNIQUE, data TEXT);
"""


def snap(mid, **fields):
    """Mission 필드 JSON 글자. 임무 서버가 쓰는 것과 같은 asdict 형태."""
    if Mission is not None:
        return json.dumps(asdict(Mission(mid=mid, target=(1.0, 2.0), session='s', **fields)))
    return json.dumps({'mid': mid, 'target': [1.0, 2.0], 'session': 's', **fields})


def make_db(path):
    """임무 서버와 같은 표를 만들고 돌려준다 (쓰기 연결)."""
    if Controller is not None:
        controller = Controller(str(path), freshness_ns=100_000_000)
        db = controller.db
    else:
        db = sqlite3.connect(str(path), isolation_level=None)
        db.executescript(COPY_DDL)
    db.executescript(BRIDGE_DDL)
    return db


def add_event(db, event, mid, **fields):
    """events에 한 줄 (임무 서버 _record와 같은 문장)."""
    db.execute('INSERT INTO events(event,snapshot) VALUES (?,?)', (event, snap(mid, **fields)))


def add_request(db, request, mid, kind='approve', operator='홍길동', c_reply=None, a_result=None,
                now=5_000_000_000):
    """d_requests·d_replies에 한 요청."""
    data = {'kind': kind, 'operator': operator, 'mission_id': mid, 'hold_id': '', 'robot_id': 'r1',
            'accepted': True, 'reasons': [], 'note': 'x'}
    db.execute('INSERT INTO d_requests(now,request,data) VALUES (?,?,?)',
               (now, request, json.dumps(data)))
    db.execute('INSERT INTO d_replies(request,now,key,c_reply,a_result,watch) '
               'VALUES (?,?,?,?,?,?)',
               (request, now, 'k', json.dumps(c_reply) if c_reply is not None else None,
                json.dumps(a_result) if a_result is not None else None, None))


@pytest.fixture
def db_path(tmp_path):
    """임무 두 개(M1: 목표 교체 포함)와 요청이 든 DB 경로."""
    path = tmp_path / 'mission.db'
    db = make_db(path)
    add_event(db, 'receive', 'M-001', phase='pending', last_ns=1_000_000_000)
    add_event(db, 'claim', 'M-001', phase='navigating', last_ns=2_000_000_000, claim_ns=2,
              point='handover', mode='auto')
    add_event(db, 'replace', 'M-001', phase='navigating', last_ns=3_000_000_000, goal_seq=1,
              reason='target_moved', result='canceled', last_goal='M-001/handover')
    add_event(db, 'result', 'M-001', phase='waiting_for_pickup', last_ns=4_000_000_000, goal_seq=1,
              result='succeeded')
    add_event(db, 'receive', 'M-002', phase='pending', last_ns=9_000_000_000)
    add_request(db, 'r-1', 'M-001', c_reply={'accepted': True, 'detail': 'ok'},
                a_result={'ok': True, 'detail': 'done', 'goal_id': 'M-001/handover'})
    add_request(db, 'r-2', 'M-002', kind='cancel', operator='김')
    db.close()
    return str(path)


def test_list_missions_summarizes_each_mission(db_path):
    out = mh.list_missions(db_path)
    assert out['status'] == 'ok'
    assert out['schema_note'] == mh.SCHEMA_NOTE and out['clock_note'] == mh.CLOCK_NOTE
    assert [m['mid'] for m in out['missions']] == ['M-002', 'M-001']   # 최근 사건 순
    m1 = out['missions'][1]
    assert (m1['events'], m1['phase'], m1['result'], m1['mode']) == (4, 'waiting_for_pickup',
                                                                        'succeeded', 'operator')
    assert (m1['first_ns'], m1['last_ns']) == (1_000_000_000, 4_000_000_000)   # ns를 그대로


def test_list_query_and_limit(db_path):
    assert [m['mid'] for m in mh.list_missions(db_path, 'm-001')['missions']] == ['M-001']
    out = mh.list_missions(db_path, '', 1)
    assert len(out['missions']) == 1 and out['total'] == 2


def test_detail_has_ordered_transitions_with_changes(db_path):
    out = mh.mission_detail(db_path, 'M-001')
    assert [t['event'] for t in out['transitions']] == ['receive', 'claim', 'replace', 'result']
    assert out['transitions'][0]['changes'] == []
    replace_row = out['transitions'][2]
    fields = {c['field']: (c['old'], c['new']) for c in replace_row['changes']}
    assert fields['goal_seq'] == (0, 1) and fields['reason'] == ('', 'target_moved')
    assert fields['result'] == ('', 'canceled')
    assert replace_row['last_goal'] == 'M-001/handover'   # 교체된 목표


def test_detail_links_requests_with_replies(db_path):
    out = mh.mission_detail(db_path, 'M-001')
    assert [r['request'] for r in out['requests']] == ['r-1']   # M-002의 요청은 섞이지 않는다
    r = out['requests'][0]
    assert (r['kind'], r['operator'], r['now']) == ('approve', '홍길동', 5_000_000_000)
    assert r['c_reply']['accepted'] is True and r['a_result']['goal_id'] == 'M-001/handover'


def test_detail_unknown_mission_is_not_found(db_path):
    assert mh.mission_detail(db_path, 'nope')['not_found'] is True
    assert mh.mission_detail(db_path, 'M-001')['not_found'] is False


@pytest.mark.parametrize('path,status', [('', 'disabled'), (':memory:', 'memory')])
def test_no_path_states(path, status):
    for out in (mh.list_missions(path), mh.mission_detail(path, 'M')):
        assert out['status'] == status and out['message']


def test_missing_file(tmp_path):
    out = mh.list_missions(str(tmp_path / 'none.db'))
    assert out['status'] == 'no_file'
    assert not (tmp_path / 'none.db').exists()   # 읽다가 파일을 만들지 않는다


def test_missing_tables_only_that_part_unreadable(tmp_path):
    path = tmp_path / 'm.db'
    db = sqlite3.connect(str(path), isolation_level=None)
    db.execute('CREATE TABLE events(seq INTEGER PRIMARY KEY, event TEXT, snapshot TEXT)')
    db.execute('INSERT INTO events(event,snapshot) VALUES (?,?)', ('receive', snap('M-9')))
    db.close()
    out = mh.mission_detail(str(path), 'M-9')
    assert out['status'] == 'ok' and len(out['transitions']) == 1   # 전이는 보인다
    assert out['requests_status']['ok'] is False and '읽을 수 없음' in out['requests_status']['reason']
    # 요청 표가 없다고 임무를 없는 것으로 판정하지 않는다
    assert out['not_found'] is False


def test_missing_events_table(tmp_path):
    path = tmp_path / 'm.db'
    db = sqlite3.connect(str(path), isolation_level=None)
    db.execute('CREATE TABLE d_requests(seq INTEGER PRIMARY KEY, now INTEGER, request TEXT, '
               'data TEXT)')
    db.close()
    out = mh.list_missions(str(path))
    assert out['events']['ok'] is False and out['missions'] == []
    detail = mh.mission_detail(str(path), 'M')
    assert detail['transitions_status']['ok'] is False and detail['not_found'] is False


def test_broken_json_row_is_counted_not_fatal(db_path):
    db = sqlite3.connect(db_path, isolation_level=None)
    db.execute('INSERT INTO events(event,snapshot) VALUES (?,?)', ('x', '{깨짐'))
    db.execute("INSERT INTO d_requests(now,request,data) VALUES (1,'r-9','not json')")
    db.close()
    out = mh.list_missions(db_path)
    assert out['unreadable_rows'] == 1 and len(out['missions']) == 2
    detail = mh.mission_detail(db_path, 'M-001')
    assert detail['unreadable_rows'] == 1 and len(detail['transitions']) == 4
    assert [r['request'] for r in detail['requests']] == ['r-1']


def test_unknown_values_are_passed_through(tmp_path):
    path = tmp_path / 'm.db'
    db = make_db(path)
    add_event(db, 'newevent', 'M-7', phase='brand_new_phase', reason='???')
    db.execute('INSERT INTO d_requests(now,request,data) VALUES (1,?,?)',
               ('r-7', json.dumps({'mission_id': 'M-7', 'kind': 'future_kind'})))
    db.execute("INSERT INTO d_replies(request,c_reply) VALUES ('r-7','평문 답')")
    db.close()
    out = mh.mission_detail(str(path), 'M-7')
    assert out['transitions'][0]['phase'] == 'brand_new_phase'
    assert out['requests'][0]['kind'] == 'future_kind' and out['requests'][0]['c_reply'] == '평문 답'


def test_locked_database_gives_up_quickly(db_path, monkeypatch):
    """다른 연결이 쓰기 잠금 중이면 기다리지 않고 locked로 알린다."""
    import time
    writer = sqlite3.connect(db_path, isolation_level=None)
    writer.execute('BEGIN EXCLUSIVE')
    try:
        start = time.monotonic()
        out = mh.list_missions(db_path)
        assert out['status'] == 'locked' and out['message']
        assert time.monotonic() - start < 1.5
        assert mh.mission_detail(db_path, 'M-001')['status'] == 'locked'
    finally:
        writer.execute('ROLLBACK')
        writer.close()


def test_read_does_not_block_writer(db_path):
    """조회 직후 임무 서버 쪽 쓰기가 바로 된다 (트랜잭션을 남기지 않는다)."""
    mh.list_missions(db_path)
    mh.mission_detail(db_path, 'M-001')
    writer = sqlite3.connect(db_path, isolation_level=None, timeout=0)
    writer.execute('INSERT INTO events(event,snapshot) VALUES (?,?)', ('later', snap('M-003')))
    writer.close()


def test_connection_is_read_only(db_path):
    db = mh.open_readonly(db_path)
    try:
        for sql in ("INSERT INTO events(event,snapshot) VALUES ('x','{}')",
                    'DELETE FROM events', 'CREATE TABLE t(a)'):
            with pytest.raises(sqlite3.Error):
                db.execute(sql)
        assert db.in_transaction is False
    finally:
        db.close()
    check = sqlite3.connect(db_path)
    assert check.execute('SELECT count(*) FROM events').fetchone()[0] == 5
    check.close()


def test_parse_limit_and_check_mid():
    assert mh.parse_limit(None) == mh.DEFAULT_LIMIT and mh.parse_limit('7') == 7
    for bad in ('0', '-1', 'x', '501', '1.5', '٣'):
        with pytest.raises(ValueError):
            mh.parse_limit(bad)
    assert mh.check_mid('M-1') == 'M-1'
    for bad in ('', 'x' * 129):
        with pytest.raises(ValueError):
            mh.check_mid(bad)


class HistoryNode:
    """임무 이력 경로만 있는 가짜 노드."""

    body_read_timeout = 0.5
    max_body_bytes = 4096

    def __init__(self, path):
        self.path = path

    def history_missions(self, query, limit, since_ms=None, until_ms=None):
        """목록."""
        return mh.list_missions(self.path, query, limit, since_ms, until_ms)

    def history_mission(self, mid):
        """상세."""
        return mh.mission_detail(self.path, mid)


def _get(path, url):
    server = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(HistoryNode(path)))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        conn = HTTPConnection('127.0.0.1', server.server_address[1], timeout=3)
        conn.request('GET', url)
        resp = conn.getresponse()
        return resp.status, json.loads(resp.read())
    finally:
        server.shutdown()
        server.server_close()


def test_http_history_codes(db_path):
    status, body = _get(db_path, '/api/history/missions?q=m-00&limit=10')
    assert status == 200 and body['total'] == 2
    assert _get(db_path, '/api/history/missions?limit=0')[0] == 400
    assert _get(db_path, '/api/history/missions?limit=abc')[0] == 400
    assert _get(db_path, '/api/history/mission')[0] == 400
    assert _get(db_path, '/api/history/mission?mid=' + 'x' * 200)[0] == 400
    assert _get(db_path, '/api/history/mission?mid=nope')[0] == 404
    status, body = _get(db_path, '/api/history/mission?mid=M-001')
    assert status == 200 and len(body['transitions']) == 4


def test_http_history_disabled_is_200_with_status():
    status, body = _get('', '/api/history/missions')
    assert status == 200 and body['status'] == 'disabled' and body['message']
    status, body = _get('', '/api/history/mission?mid=M-1')
    assert status == 200 and body['status'] == 'disabled'


def test_page_reads_history_only_on_open_or_refresh():
    """화면은 탭을 열 때·버튼을 누를 때만 이력을 읽고, 0.5 s 상태 조회에는 싣지 않는다."""
    from pathlib import Path
    page = (Path(__file__).resolve().parents[1] / 'web' / 'index.html').read_text('utf-8')
    assert 'data-tab="missions"' in page
    poll = page[page.index('async function poll'):]
    assert '/api/history' not in poll.split('\n}\n', 1)[0]
    assert page.count("fetchJson('/api/history") + page.count("histRead('/api/history") >= 2


def test_controller_import_for_real_schema():
    """실제 임무 서버 표로 시험 중인지 알린다 (가져올 수 없으면 복사본)."""
    if Controller is None:
        pytest.skip('robot_mission을 가져올 수 없어 복사한 표를 씀')
