"""
임무 통계 시험 (작업 20, D-14): 실제 임무 서버 Controller가 만든 표(없으면 복사본)에 임무를 섞어 센다.

DB를 만드는 도구는 test_mission_history와 같은 것을 쓴다.
"""
from http.client import HTTPConnection
from http.server import ThreadingHTTPServer
import json
import sqlite3
import threading

import pytest

from robot_console import mission_history as mh
from robot_console import mission_stats as ms
from robot_console.web_api import make_handler
from test_mission_history import add_event, make_db


@pytest.fixture
def db_path(tmp_path):
    """끝남 4종·진행 중·잠김 2종·모르는 단계가 섞인 DB."""
    path = tmp_path / 'mission.db'
    db = make_db(path)
    # A: 비상 정지가 한 번 나왔지만 회복해 완료
    add_event(db, 'receive', 'A', phase='pending', last_ns=1)
    add_event(db, 'stopped', 'A', phase='moving', reason='estop', last_ns=2)
    add_event(db, 'resume', 'A', phase='moving', reason='', last_ns=3)
    add_event(db, 'result', 'A', phase='completed', result='success', last_ns=4)
    add_event(db, 'receive', 'B', phase='unreceived', reason='receipt_timeout', last_ns=5)
    add_event(db, 'cancel', 'C', phase='cancelled', reason='estop', last_ns=6)
    add_event(db, 'receive', 'D', phase='rejected', reason='goal_rejected', last_ns=7)
    add_event(db, 'receive', 'E', phase='moving', last_ns=8)                         # 진행 중
    add_event(db, 'fail', 'F', phase='failed', recovering=True, reason='return_failed')
    add_event(db, 'stopped', 'G', phase='moving', recovering=True, reason='estop')   # 잠김
    add_event(db, 'x', 'H', phase='brand_new', reason='???', last_ns=9)              # 모르는 값
    db.close()
    return str(path)


def test_counts_and_classes(db_path):
    out = ms.stats_of(db_path)
    assert out['status'] == 'ok'
    assert (out['total'], out['ended'], out['open'], out['locked']) == (8, 4, 2, 2)
    assert out['results'] == {'completed': 1, 'unreceived': 1, 'cancelled': 1, 'rejected': 1}
    assert out['unreceived'] == 1


def test_failed_phase_is_locked_not_closed(db_path):
    """C 코드에서 failed는 복구 잠금이다 (CLOSED에 없음)."""
    rows = {m['mid']: m for m in ms.stats_of(db_path)['missions']}
    assert rows['F']['outcome'] == ms.OUTCOME_LOCKED
    assert rows['G']['outcome'] == ms.OUTCOME_LOCKED     # recovering 이면 어떤 단계여도 잠김
    assert rows['E']['outcome'] == ms.OUTCOME_OPEN and rows['H']['outcome'] == ms.OUTCOME_OPEN


def test_success_rate_excludes_open_and_locked(db_path):
    out = ms.stats_of(db_path)
    assert out['success_rate'] == pytest.approx(1 / 4)    # 완료 1 / 끝난 4, 미수령은 성공 아님


def test_no_ended_missions_no_rate(tmp_path):
    db = make_db(tmp_path / 'm.db')
    add_event(db, 'x', 'E', phase='moving')
    db.close()
    out = ms.stats_of(str(tmp_path / 'm.db'))
    assert out['ended'] == 0 and out['success_rate'] is None


def test_failure_reasons_final_and_seen(db_path):
    out = ms.stats_of(db_path)
    final = out['final_reasons']
    # 완료가 아닌 임무의 마지막 사유 (빈 값이면 단계)
    assert final['receipt_timeout'] == 1 and final['goal_rejected'] == 1
    assert final['estop'] == 2                # C(취소), G(잠김)
    assert final['return_failed'] == 1 and final['???'] == 1
    assert final['moving'] == 1               # E는 사유가 비어 단계
    assert 'completed' not in final
    # 한 번이라도 나온 사유: A는 estop 뒤 완료
    assert out['seen_reasons']['estop'] == {'missions': 3, 'completed': 1}


def test_unknown_non_string_reason_is_kept_as_text(tmp_path):
    db = make_db(tmp_path / 'm.db')
    add_event(db, 'x', 'H', phase='weird', reason={'a': 1})
    db.close()
    out = ms.stats_of(str(tmp_path / 'm.db'))
    assert out['final_reasons'] == {'{"a": 1}': 1}


def test_same_values_as_history_list(db_path):
    """같은 DB의 같은 임무는 이력 목록과 통계가 같은 단계·결과·사유를 보인다 (DAT-01)."""
    listed = {m['mid']: m for m in mh.list_missions(db_path)['missions']}
    stats = {m['mid']: m for m in ms.stats_of(db_path)['missions']}
    assert listed.keys() == stats.keys()
    for mid, m in listed.items():
        assert (m['phase'], m['result'], m['reason']) == (
            stats[mid]['phase'], stats[mid]['result'], stats[mid]['reason'])


def test_unreadable_parts_and_states(tmp_path, db_path):
    assert ms.stats_all([])['status'] == 'disabled'
    assert ms.stats_all([''])['status'] == 'disabled'
    assert ms.stats_of(str(tmp_path / 'none.db'))['status'] == 'no_file'
    assert ms.stats_of(':memory:')['status'] == 'memory'
    bare = tmp_path / 'bare.db'
    sqlite3.connect(str(bare)).close()
    out = ms.stats_of(str(bare))
    assert out['events']['ok'] is False and out['total'] == 0
    db = sqlite3.connect(db_path, isolation_level=None)
    db.execute('INSERT INTO events(event,snapshot) VALUES (?,?)', ('x', '{깨짐'))
    db.close()
    assert ms.stats_of(db_path)['unreadable_rows'] == 1 and ms.stats_of(db_path)['total'] == 8


def test_locked_database_gives_up(db_path):
    writer = sqlite3.connect(db_path, isolation_level=None)
    writer.execute('BEGIN EXCLUSIVE')
    try:
        assert ms.stats_of(db_path)['status'] == 'locked'
    finally:
        writer.execute('ROLLBACK')
        writer.close()


def test_read_leaves_writer_unblocked(db_path):
    ms.stats_of(db_path)
    writer = sqlite3.connect(db_path, isolation_level=None, timeout=0)
    writer.execute("INSERT INTO events(event,snapshot) VALUES ('x', '{}')")
    writer.close()


def test_each_database_is_counted_separately(tmp_path, db_path):
    other = make_db(tmp_path / 'other.db')
    add_event(other, 'receive', 'Z', phase='completed')
    other.close()
    out = ms.stats_all([db_path, str(tmp_path / 'other.db'), db_path])   # 같은 경로는 한 번
    assert [d['total'] for d in out['databases']] == [8, 1]
    assert out['databases'][1]['success_rate'] == 1.0


class StatsNode:
    """통계 경로만 있는 가짜 노드."""

    body_read_timeout = 0.5
    max_body_bytes = 4096

    def __init__(self, paths):
        self.paths = paths

    def history_stats(self):
        """통계."""
        return ms.stats_all(self.paths)


def _get(paths, url):
    server = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(StatsNode(paths)))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        conn = HTTPConnection('127.0.0.1', server.server_address[1], timeout=3)
        conn.request('GET', url)
        resp = conn.getresponse()
        return resp.status, json.loads(resp.read())
    finally:
        server.shutdown()
        server.server_close()


def test_http_stats(db_path):
    status, body = _get([db_path], '/api/history/stats')
    assert status == 200 and body['databases'][0]['total'] == 8
    status, body = _get([''], '/api/history/stats')
    assert status == 200 and body['status'] == 'disabled' and body['message']


def test_page_has_stats_view_without_verdict_words():
    from pathlib import Path
    page = (Path(__file__).resolve().parents[1] / 'web' / 'index.html').read_text('utf-8')
    assert 'data-hist-view="stats"' in page and "'/api/history/stats'" in page
    # 「목표·합격선 미정」 안내는 있어도 되지만 합격·불합격 판정 문구는 없다 (작업 24: 안내 문구를 접지 않고 보임)
    assert '합격' not in page.replace('합격선', '') and '불합격' not in page
    assert 'api/history/stats' not in page[page.index('async function poll'):].split('\n}\n', 1)[0]
