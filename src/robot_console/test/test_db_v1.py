"""
임무 DB 버전 1 시험 (작업 21): wall_ms·run_id·runs, 날짜 검색, 실행별 통계, 버전 0·모르는 버전·깨진 파일.

버전 1 파일은 실제 임무 서버 Controller(env·run_id를 주고 열기)가 만든다. 행의 wall_ms·run_id는 시험이
값을 정해 넣는다 (인터페이스 문서 8.8절).
"""
from http.client import HTTPConnection
from http.server import ThreadingHTTPServer
import json
import sqlite3
import threading

import pytest

from robot_console import mission_history as mh
from robot_console import mission_stats as ms
from robot_console.console_state import reason_label, REASON_LABELS
from robot_console.web_api import make_handler
from test_mission_history import add_event, add_request, BRIDGE_DDL, COPY_DDL, snap

try:
    from robot_mission import mission_db
    from robot_mission.fixed_mission import Controller
except ImportError:   # pragma: no cover
    Controller = mission_db = None

pytestmark = pytest.mark.skipif(Controller is None, reason='robot_mission을 가져올 수 없음')

DAY = 86_400_000
T0 = 1_766_000_000_000          # 어떤 날의 UTC ms (경계 계산용 기준)


def stamped(db, event, mid, wall_ms, run_id, **fields):
    """wall_ms·run_id를 정해 events에 한 줄 (임무 서버 _record가 채우는 두 열과 같은 열)."""
    db.execute('INSERT INTO events(event,snapshot,wall_ms,run_id) VALUES (?,?,?,?)',
               (event, snap(mid, **fields), wall_ms, run_id))


def open_run(path, env, run_id, config_version='cfg-1'):
    """C를 한 번 시작한 것처럼 Controller를 열고 쓰기 연결을 돌려준다 (runs에 한 행이 더해짐)."""
    return Controller(str(path), freshness_ns=100_000_000, env=env, run_id=run_id,
                      config_version=config_version).db


@pytest.fixture
def v1_path(tmp_path):
    """실행 둘(gazebo, mock). M1은 두 실행에 걸치고, 옛 행(NULL)·모르는 실행 ID 임무도 있다."""
    path = tmp_path / 'v1.db'
    db = open_run(path, 'gazebo', 'run-gazebo')
    stamped(db, 'receive', 'M1', T0, 'run-gazebo', phase='pending', last_ns=1)
    stamped(db, 'stopped', 'M1', T0 + 1000, 'run-gazebo', phase='moving', reason='estop')
    db.close()
    db = open_run(path, 'mock', 'run-mock')
    stamped(db, 'result', 'M1', T0 + 2000, 'run-mock', phase='completed', result='success')
    # M2는 M1보다 시계가 앞선 시각을 갖지만 seq는 뒤 (순서는 seq로 본다)
    stamped(db, 'receive', 'M2', T0 - DAY, 'run-mock', phase='completed')
    stamped(db, 'receive', 'M3', T0 + DAY, 'run-mock', phase='moving', recovering=True,
            reason='estop')
    stamped(db, 'receive', 'M4', None, None, phase='cancelled', reason='operator')   # 옛 행
    stamped(db, 'receive', 'M5', T0 + 3000, 'ghost', phase='rejected')               # runs에 없음
    db.execute(mission_db.D_REQUESTS)          # 임무 서버가 첫 요청 때 만드는 표 (새 열 포함)
    db.executescript(BRIDGE_DDL)               # d_replies (d_requests는 이미 있음)
    add_request(db, 'r-1', 'M1', c_reply={'accepted': True})
    db.execute('UPDATE d_requests SET wall_ms=?, run_id=?', (T0 + 500, 'run-gazebo'))
    db.close()
    return str(path)


@pytest.fixture
def v0_path(tmp_path):
    """12-22 이전 형식 (새 열·runs 없음, user_version 0)."""
    path = tmp_path / 'v0.db'
    db = sqlite3.connect(str(path), isolation_level=None)
    db.executescript(COPY_DDL)
    add_event(db, 'receive', 'O1', phase='completed', last_ns=10)
    add_event(db, 'receive', 'O2', phase='moving', last_ns=20)
    db.close()
    return str(path)


def test_version_is_read_for_v1_and_v0(v1_path, v0_path):
    new, old = mh.list_missions(v1_path), mh.list_missions(v0_path)
    assert new['schema_version'] == 1 and '버전 1' in new['schema_text']
    assert old['schema_version'] == 0 and '12-22 이전' in old['schema_text']
    assert '실제 시각' in old['schema_text'] and '실행 구분 없음' in old['schema_text']
    assert mh.mission_detail(v1_path, 'M1')['schema_version'] == 1
    assert ms.stats_of(v0_path)['schema_version'] == 0


def test_unknown_future_version_is_shown_and_read(v1_path):
    db = sqlite3.connect(v1_path, isolation_level=None)
    db.execute('PRAGMA user_version=99')
    db.close()
    out = mh.list_missions(v1_path)
    assert out['schema_version'] == 99 and '모르는 형식(버전 99)' in out['schema_text']
    assert len(out['missions']) == 5                       # 알고 있는 열로 읽을 수 있으면 읽는다
    assert ms.stats_of(v1_path)['total'] == 5


def test_broken_version_1_file_reports_missing_parts(tmp_path):
    path = tmp_path / 'broken.db'
    db = sqlite3.connect(str(path), isolation_level=None)
    db.executescript(COPY_DDL)                              # wall_ms·run_id·runs 없음
    add_event(db, 'receive', 'B1', phase='completed')
    db.execute('PRAGMA user_version=1')
    db.close()
    out = mh.list_missions(str(path))
    assert '읽을 수 없음' in out['schema_text'] and len(out['missions']) == 1
    stats = ms.stats_of(str(path))
    assert stats['total'] == 1 and stats['by_env'] == [] and stats['groups_status']['ok'] is False


def test_v1_without_runs_table_degrades_to_unknown_env(v1_path):
    db = sqlite3.connect(v1_path, isolation_level=None)
    db.execute('DROP TABLE runs')
    db.close()
    stats = ms.stats_of(v1_path)
    assert stats['total'] == 5 and stats['by_env'] == []
    assert '읽을 수 없음' in stats['schema_text']


def test_wall_times_listed_and_order_is_seq(v1_path):
    out = mh.list_missions(v1_path)
    by = {m['mid']: m for m in out['missions']}
    assert by['M1']['first_wall_ms'] == T0 and by['M1']['first_run_id'] == 'run-gazebo'
    assert by['M1']['last_run_id'] == 'run-mock'
    assert by['M4']['first_wall_ms'] is None
    # 목록은 마지막 seq 순 (시각 순이 아님): M2가 시각은 가장 이르지만 M1 뒤 seq
    assert [m['mid'] for m in out['missions']] == ['M5', 'M4', 'M3', 'M2', 'M1']
    detail = mh.mission_detail(v1_path, 'M1')
    seqs = [t['seq'] for t in detail['transitions']]
    assert seqs == sorted(seqs)
    # 두 번째 실행이 열려 있던 M1을 이어받으며 임무 서버가 restart 행을 쓴다 (새 실행의 실제 시각)
    rows = detail['transitions']
    assert [t['event'] for t in rows] == ['receive', 'stopped', 'restart', 'result']
    assert [t['wall_ms'] for t in rows if t['event'] != 'restart'] == [T0, T0 + 1000, T0 + 2000]
    assert [t['run_id'] for t in rows] == ['run-gazebo', 'run-gazebo', 'run-mock', 'run-mock']
    req = detail['requests'][0]
    assert req['wall_ms'] == T0 + 500 and req['run_id'] == 'run-gazebo'


def test_date_filter_bounds_and_null_exclusion(v1_path):
    # 처음 기록 wall_ms: M1 T0, M2 T0-DAY, M3 T0+DAY, M4 NULL, M5 T0+3000
    def mids(**kw):
        out = mh.list_missions(v1_path, **kw)
        return sorted(m['mid'] for m in out['missions']), out['date_filter']

    got, flt = mids(since_ms=T0, until_ms=T0 + DAY)
    assert got == ['M1', 'M5'] and flt['applied'] and flt['excluded_no_wall'] == 1   # 시작 이상, 끝 미만
    assert mids(since_ms=T0 + DAY)[0] == ['M3']
    assert mids(until_ms=T0)[0] == ['M2']
    got, flt = mids()
    assert len(got) == 5 and flt['applied'] is False and flt['excluded_no_wall'] == 0
    assert mh.list_missions(v1_path, since_ms=T0, until_ms=T0 + 1)['total'] == 1


def test_date_filter_unavailable_for_version_0(v0_path):
    out = mh.list_missions(v0_path, since_ms=T0)
    flt = out['date_filter']
    assert flt['applied'] is False and '날짜 조건을 쓸 수 없음' in flt['note']
    assert len(out['missions']) == 2                        # 조건 없이 보임


def test_v0_history_and_stats_unchanged(v0_path):
    detail = mh.mission_detail(v0_path, 'O1')
    first = detail['transitions'][0]
    assert first['wall_ms'] is None and first['run_id'] is None
    stats = ms.stats_of(v0_path)
    assert (stats['total'], stats['ended'], stats['open']) == (2, 1, 1)
    assert stats['by_env'] == [] and stats['grouping_note'] == ms.GROUPING_NOTE_V0
    assert '버전 0' in stats['grouping_note']


def test_stats_group_by_first_run_env(v1_path):
    out = ms.stats_of(v1_path)
    assert out['grouping_note'] == ms.GROUPING_NOTE_V1 and out['groups_status'] == {'ok': True}
    envs = {g['env']: g for g in out['by_env']}
    # M1은 gazebo에서 처음 기록돼 두 실행에 걸쳐도 gazebo로만 센다
    assert set(envs) == {'gazebo', 'mock', ms.UNKNOWN_ENV}
    assert envs['gazebo']['total'] == 1 and envs['gazebo']['completed'] == 1
    assert envs['gazebo']['success_rate'] == 1.0
    assert envs['gazebo']['seen_reasons']['estop'] == {'missions': 1, 'completed': 1}
    assert (envs['mock']['total'], envs['mock']['locked'], envs['mock']['completed']) == (2, 1, 1)
    assert envs[ms.UNKNOWN_ENV]['total'] == 2               # M4(NULL), M5(runs에 없는 ID)
    assert sum(g['total'] for g in out['by_env']) == out['total'] == 5   # 전체 합계와 같다


def test_stats_group_by_run_has_run_info(v1_path):
    out = ms.stats_of(v1_path)
    runs = {g['run_id']: g for g in out['by_run']}
    assert set(runs) == {'run-gazebo', 'run-mock', None}
    g = runs['run-gazebo']
    assert g['env'] == 'gazebo' and g['config_version'] == 'cfg-1'
    assert isinstance(g['wall_ms'], int)
    assert runs[None]['env'] == ms.UNKNOWN_ENV and runs[None]['total'] == 2
    assert sum(r['total'] for r in out['by_run']) == 5


def test_no_env_inferred_from_file_name(tmp_path):
    """파일 이름이 mock·real이어도 runs가 없으면 환경 미상이다."""
    path = tmp_path / 'gazebo_real.db'
    db = sqlite3.connect(str(path), isolation_level=None)
    db.executescript(COPY_DDL)
    add_event(db, 'x', 'N1', phase='completed')
    db.close()
    assert ms.stats_of(str(path))['by_env'] == []


class Node:
    """이력 경로만 있는 가짜 노드."""

    body_read_timeout = 0.5
    max_body_bytes = 4096

    def __init__(self, path):
        self.path = path

    def history_missions(self, query, limit, since_ms=None, until_ms=None):
        """목록."""
        return mh.list_missions(self.path, query, limit, since_ms, until_ms)


def _get(path, url):
    server = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(Node(path)))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        conn = HTTPConnection('127.0.0.1', server.server_address[1], timeout=3)
        conn.request('GET', url)
        resp = conn.getresponse()
        return resp.status, json.loads(resp.read())
    finally:
        server.shutdown()
        server.server_close()


def test_http_date_params(v1_path):
    status, body = _get(v1_path, f'/api/history/missions?since_ms={T0}&until_ms={T0 + DAY}')
    assert status == 200 and body['total'] == 2 and body['date_filter']['excluded_no_wall'] == 1
    for bad in ('since_ms=abc', 'since_ms=-1', 'until_ms=1.5', 'since_ms=' + '9' * 16,
                f'since_ms={T0}&until_ms={T0}', f'since_ms={T0 + 1}&until_ms={T0}'):
        assert _get(v1_path, '/api/history/missions?' + bad)[0] == 400, bad
    assert _get(v1_path, '/api/history/missions?since_ms=&until_ms=')[0] == 200   # 빈 값은 조건 없음


def test_d_disconnected_label():
    text = REASON_LABELS['d_disconnected']
    assert text == '관제 연결이 10초 넘게 끊겨 자동 모드가 꺼짐'
    assert reason_label('d_disconnected') == text


def test_page_labels_pc_time_and_has_date_inputs():
    from pathlib import Path
    page = (Path(__file__).resolve().parents[1] / 'web' / 'index.html').read_text('utf-8')
    for needle in ('PC 시각', 'ROS 시각', '시각 없음', 'hist-from', 'since_ms', '실행별'):
        assert needle in page
    assert '합격' not in page.replace('합격선', '')   # 「합격선 미정」 안내만 허용 (작업 24)


def test_off_reason_is_shown_without_seeing_it_turn_off():
    """새로 띄운 관제(켜짐을 본 적 없음)도 C의 auto_off_reasons를 문구로 보인다 (작업 21 V7, D1)."""
    import pathlib
    import shutil
    import subprocess
    if shutil.which('node') is None:
        pytest.skip('node 없음')
    html = pathlib.Path(__file__).resolve().parents[1] / 'web' / 'index.html'
    js = r"""
const src = require('fs').readFileSync(process.argv[1], 'utf8');
const pick = (name) => {
  const i = src.indexOf('function ' + name + '(');
  let d = 0, j = src.indexOf('{', i);
  for (let k = j; ; k++) {
    if (src[k] === '{') d++;
    if (src[k] === '}' && --d === 0) { j = k + 1; break; }
  }
  return src.slice(i, j);
};
const esc = (v) => String(v ?? '').replace(/[&<>"']/g, '_');
const hms = (t) => 'HMS';
const ui = {s: {reason_labels: {d_disconnected: '관제 연결이 10초 넘게 끊겨 자동 모드가 꺼짐'}}};
eval(pick('reasonText') + pick('offReasonHtml'));
const mk = (status, value) => ({status, value, last_received: 1});
console.log(JSON.stringify({
  shown: offReasonHtml(mk('ok', {auto_off_reasons: ['d_disconnected']}), false, null),
  stale: offReasonHtml(mk('stale', {auto_off_reasons: ['d_disconnected']}), false, null),
  unknown: offReasonHtml(mk('ok', {auto_off_reasons: ['weird_code']}), false, null),
  on: offReasonHtml(mk('ok', {auto_off_reasons: ['d_disconnected']}), true, null),
  none: offReasonHtml(mk('ok', {auto_off_reasons: []}), false, null),
  missing: offReasonHtml(mk('ok', {}), false, null),
  unknownMode: offReasonHtml(mk('ok', {auto_off_reasons: ['x']}), null, null),
  dup: offReasonHtml(mk('ok', {auto_off_reasons: ['d_disconnected']}), false, {wall: 1}),
}));
"""
    out = json.loads(subprocess.run(['node', '-e', js, str(html)], capture_output=True, text=True,
                                    check=True).stdout)
    assert '관제 연결이 10초 넘게 끊겨 자동 모드가 꺼짐' in out['shown']
    assert '꺼진 사유' in out['shown'] and '단절' not in out['shown']
    assert '단절' in out['stale'] and '관제 연결이 10초' in out['stale']   # 마지막 값임을 밝힘
    assert 'weird_code' in out['unknown']                                   # 모르는 코드는 그대로
    assert out['on'] == out['none'] == out['missing'] == out['unknownMode'] == out['dup'] == ''
