"""
임무 통계·이력 화면 정리 시험 (작업 24): 값은 그대로이고 배치만 바뀌었는지, 걸린 시간 계산, 빈 열 숨김, 접기 유지.

화면 함수는 index.html의 해당 구간을 node로 불러 DOM 없이 실행한다 (다른 화면 시험과 같은 방식).
"""
import json
import pathlib
import re
import shutil
import sqlite3
import subprocess

import pytest

from robot_console import mission_history as mh
from robot_console import mission_stats as ms
from robot_console.console_state import all_reason_labels
from test_mission_history import add_event, COPY_DDL, make_db

HTML = pathlib.Path(__file__).resolve().parents[1] / 'web' / 'index.html'
PART = re.compile(r'(?<![A-Za-z0-9_\-.#$/])[ABCD](?![A-Za-z0-9_\-])')
SEC = 1_000_000_000


def tr(phase='moving', wall=None, ns=None, **kw):
    """전이 dict (elapsed_of가 보는 키만)."""
    return dict({'phase': phase, 'wall_ms': wall, 'last_ns': ns}, **kw)


# ---------------------------------------------------------------- 걸린 시간 (순수 함수)
def test_elapsed_needs_two_transitions():
    for rows in ([], [tr(ns=SEC)]):
        out = mh.elapsed_of(rows)
        assert out['ok'] is False and '1건 이하' in out['reason']


def test_elapsed_uses_pc_clock_when_every_transition_has_it():
    rows = [tr(wall=1_000_000, ns=SEC), tr(wall=1_005_500, ns=2 * SEC),
            tr('completed', wall=1_437_000, ns=3 * SEC)]
    out = mh.elapsed_of(rows)
    assert out == {'ok': True, 'seconds': 437.0, 'clock': 'PC', 'ongoing': False}


def test_elapsed_falls_back_to_ros_when_any_pc_time_is_missing():
    rows = [tr(wall=1_000, ns=89 * SEC), tr(wall=None, ns=300 * SEC), tr(wall=2_000, ns=526 * SEC)]
    out = mh.elapsed_of(rows)
    assert (out['ok'], out['clock'], out['seconds']) == (True, 'ROS', 437.0)
    assert out['ongoing'] is True                       # 마지막 단계 moving: 진행 중


def test_elapsed_not_computed_without_times_or_when_ros_goes_back():
    assert 'ROS 시각이 뒤로' in mh.elapsed_of([tr(ns=5 * SEC), tr(ns=2 * SEC)])['reason']
    zigzag = [tr(ns=1 * SEC), tr(ns=9 * SEC), tr(ns=3 * SEC)]
    assert 'ROS 시각이 뒤로' in mh.elapsed_of(zigzag)['reason']
    assert '시각이 없는' in mh.elapsed_of([tr(ns=None), tr(ns=2 * SEC)])['reason']
    assert '시각이 없는' in mh.elapsed_of([tr(ns=0), tr(ns=2 * SEC)])['reason']
    assert 'PC 시각이 뒤로' in mh.elapsed_of([tr(wall=9000), tr(wall=1000)])['reason']
    assert mh.elapsed_of([tr(ns=5 * SEC), tr(ns=5 * SEC)])['seconds'] == 0.0   # 같은 값은 0 s (뒤로 아님)


@pytest.mark.parametrize('phase,ongoing', [
    ('completed', False), ('unreceived', False), ('cancelled', False), ('rejected', False),
    ('moving', True), ('operator_wait', True), ('failed', True), ('brand_new', True)])
def test_elapsed_ongoing_follows_closed_phases(phase, ongoing):
    out = mh.elapsed_of([tr(ns=SEC), tr(phase, ns=2 * SEC)])
    assert out['ongoing'] is ongoing


def test_mission_detail_carries_elapsed_and_runs(tmp_path):
    path = tmp_path / 'm.db'
    db = make_db(path)
    add_event(db, 'a', 'M1', phase='pending', last_ns=10 * SEC)
    add_event(db, 'b', 'M1', phase='completed', last_ns=25 * SEC)
    db.close()
    out = mh.mission_detail(str(path), 'M1')
    elapsed = out['elapsed']
    assert (elapsed['ok'], elapsed['seconds'], elapsed['clock']) == (True, 15.0, 'ROS')
    assert out['elapsed']['ongoing'] is False and out['runs'] == {}     # 실행 id 없음


# ---------------------------------------------------------------- 화면 함수 (node)
pytestmark_node = pytest.mark.skipif(shutil.which('node') is None, reason='node 없음')

JS_HEAD = r"""
const src = require('fs').readFileSync(process.argv[1], 'utf8');
const labels = JSON.parse(process.argv[2]);
const cases = JSON.parse(process.argv[3]);
const pick = (name) => {
  const i = src.indexOf('function ' + name + '(');
  let d = 0, j = src.indexOf('{', i);
  for (let k = j; ; k++) {
    if (src[k] === '{') d++;
    if (src[k] === '}' && --d === 0) { j = k + 1; break; }
  }
  return src.slice(i, j);
};
const M = {'&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;'};
const esc = (v) => String(v ?? '').replace(/[&<>"']/g, (c) => M[c]);
const hms = () => 'HMS';
const secs = (v) => String(v);
const ui = {s: {reason_labels: labels}};
const listeners = [];
const document = {addEventListener: (type, fn) => listeners.push([type, fn]), activeElement: null};
const navigator = {};
const $ = () => ({innerHTML: ''});
const fetchJson = () => null;
eval(pick('reasonText') + pick('reasonCell'));
// 임무 이력·통계 구간 전체 (작업 18~24)
const a = src.indexOf('// ---- 임무 이력 (작업 18');
const b = src.indexOf('// ---- 로봇 카드 (F10) ----');
eval(src.slice(a, b));
const run = (name, ...args) => eval(name)(...args);
"""


def node_run(body, cases=None):
    js = JS_HEAD + body
    out = subprocess.run(['node', '-e', js, str(HTML), json.dumps(all_reason_labels()),
                          json.dumps(cases or {})], capture_output=True, text=True, check=True)
    return json.loads(out.stdout)


def show(expr, cases=None):
    """JS 식(객체)을 계산해 JSON으로 돌려준다."""
    return node_run('console.log(JSON.stringify(' + expr + '));', cases)


def text_of(html):
    return re.sub(r'\s+', ' ', re.sub(r'<[^>]+>', ' ', html)).strip()


def pairs(html):
    """숫자 묶음의 (이름, 값) 목록 — 화면에 보이는 글자만."""
    found = re.findall(r'<div class="k">(.*?)</div>(?:<div class="v[^"]*">(.*?)</div>)', html)
    return [(k, text_of(v)) for k, v in found]


def stats_fixture(tmp_path):
    """끝남·진행 중·잠김·미수령이 섞인 버전 1 DB 하나(실행 둘)."""
    path = tmp_path / 'm.db'
    db = make_db(path)
    for mid, phase, reason in (('A', 'completed', ''), ('B', 'unreceived', 'receipt_timeout'),
                               ('C', 'cancelled', 'estop'), ('D', 'moving', ''),
                               ('E', 'failed', 'return_failed')):
        add_event(db, 'x', mid, phase=phase, reason=reason, recovering=(phase == 'failed'),
                  last_ns=SEC)
    db.close()
    return str(path)


@pytestmark_node
def test_stats_grid_shows_the_same_numbers_as_the_data(tmp_path):
    data = ms.stats_all([stats_fixture(tmp_path)])
    d = data['databases'][0]
    out = show('{html: statsHtml(cases.data)}', {'data': data})
    got = dict(pairs(out['html']))
    assert got['전체 임무'] == f"{d['total']} 건" and got['끝남'] == str(d['ended'])
    assert got['진행 중'] == str(d['open']) and got['잠김'] == str(d['locked'])
    assert got['미수령 (따로 셈)'] == str(d['unreceived'])
    assert got['성공률'] == f"{d['success_rate'] * 100:.1f} %"
    # 사유 표: 같은 사유·같은 건수 (문구는 문구표를 거침)
    text = text_of(out['html'])
    for code, n in d['final_reasons'].items():
        label = all_reason_labels().get(code, code)
        assert re.search(re.escape(label) + r' ' + str(n) + r'\b', text), (code, n)
    for key, value in d['seen_reasons'].items():
        label = all_reason_labels().get(key, key)
        assert f"{label} {value['missions']} {value['completed']}" in text
    assert '성공률 = 완료 ÷ 끝난 임무' in text and '목표·합격선 미정' in text    # 접지 않는 한 줄
    assert not PART.search(text)


@pytestmark_node
def test_rate_not_computed_is_shown_faint_and_never_mixed_with_zero():
    base = {'total': 1, 'ended': 0, 'open': 1, 'locked': 0, 'unreceived': 0, 'completed': 0,
            'results': {}, 'final_reasons': {}, 'seen_reasons': {}}
    out = show('{none: tallyGrid(cases.none), zero: tallyGrid(cases.zero), '
               'miss: metric("x", undefined, "")}',
               {'none': dict(base, success_rate=None),
                'zero': dict(base, ended=2, completed=0, success_rate=0.0)})
    assert dict(pairs(out['none']))['성공률'] == '계산 안 함'
    assert 'v none">계산 안 함' in out['none'] and '끝난 임무가 없어 계산하지 않음' in out['none']
    assert dict(pairs(out['zero']))['성공률'] == '0.0 %'        # 계산한 0 %는 「계산 안 함」이 아님
    assert 'v none' not in out['zero'].split('성공률')[1].split('미수령')[0]
    assert '값 없음' in out['miss'] and '>0<' not in out['miss']


@pytestmark_node
def test_pc_column_hidden_only_when_every_row_lacks_it():
    rows_none = [{'wall_ms': None}, {'wall_ms': None}]
    rows_some = [{'wall_ms': None}, {'wall_ms': 1_766_000_000_000}]
    out = show('{none: noWallAtAll(cases.n), some: noWallAtAll(cases.s), empty: noWallAtAll([])}',
               {'n': rows_none, 's': rows_some})
    assert out == {'none': True, 'some': False, 'empty': False}


def detail_data(wall_all=False, wall_some=False):
    rows = []
    for i, (phase, ns) in enumerate((('pending', 10), ('moving', 20), ('operator_wait', 30)), 1):
        wall = None
        if wall_all or (wall_some and i == 2):
            wall = 1_766_000_000_000 + i * 1000
        rows.append({'seq': i, 'event': 'e', 'wall_ms': wall, 'run_id': None, 'phase': phase,
                     'point': 'handover', 'goal_seq': 0, 'return_seq': 0, 'result': '',
                     'reason': 'estop' if i == 3 else '', 'last_ns': ns * SEC, 'recovering': False,
                     'changes': []})
    mid = 'demo-0123456789abcdef0123456789abcdef'
    return {'status': 'ok', 'mid': mid, 'db_path': '/x/y/mission.db',
            'schema_version': 0, 'schema_text': '12-22 이전 형식(버전 0)', 'schema_note': 'n',
            'clock_note': 'ROS 시각: 설명', 'read_wall': 1.0, 'transitions_status': {'ok': True},
            'transitions': rows, 'unreadable_rows': 0, 'requests_status': {'ok': True},
            'requests': [], 'elapsed': mh.elapsed_of(rows), 'runs': {}}


@pytestmark_node
def test_detail_header_numbers_reason_and_hidden_pc_column():
    out = show('{none: histDetailHtml(cases.none), some: histDetailHtml(cases.some), '
               'all: histDetailHtml(cases.all)}',
               {'none': detail_data(), 'some': detail_data(wall_some=True),
                'all': detail_data(wall_all=True)})
    none, some, full = out['none'], out['some'], out['all']
    transitions = none.split('관련 요청 (조작자')[0]                             # 전이 표만 (요청 표는 행이 없음)
    assert '<th>PC 시각</th>' not in transitions and 'PC 시각 기록 없음' in none  # 모든 행에 없음: 열 숨김
    assert none.count('PC 시각 기록 없음') == 1
    assert '<th>PC 시각</th>' in some and '시각 없음' in some                    # 한 행이라도 있으면 열 유지
    assert 'PC 시각 기록 없음' not in some and 'PC 시각 기록 없음' not in full
    got = dict(pairs(none))
    assert got['전이'] == '3 건' and got['걸린 시간 (ROS)'] == '20.0 s · 진행 중'
    assert got['관련 요청'] == '0'
    assert 'title="demo-0123456789abcdef0123456789abcdef"' in none
    assert 'demo-01234…' in none                                                  # 가운데를 줄임
    assert 'data-copy="demo-0123456789abcdef0123456789abcdef"' in none
    assert '마지막 사유' in none and all_reason_labels()['estop'] in none
    assert '운영자 대기' in none                                                  # 마지막 단계 알약
    assert dict(pairs(full))['걸린 시간 (PC)'] == '2.0 s · 진행 중'               # PC 시각이 모두 있으면 PC로
    assert not PART.search(text_of(none))


@pytestmark_node
def test_detail_without_reason_has_no_last_reason_line_and_unusable_elapsed_is_not_computed():
    data = detail_data()
    for t in data['transitions']:
        t['reason'] = ''
    data['transitions'] = data['transitions'][:1]
    data['elapsed'] = mh.elapsed_of(data['transitions'])
    data['requests_status'] = {'ok': False, 'reason': '읽을 수 없음: d_requests'}
    out = show('{html: histDetailHtml(cases.d)}', {'d': data})
    html = out['html']
    assert '마지막 사유' not in html
    got = dict(pairs(html))
    assert got['걸린 시간'] == '계산 안 함' and '전이가 1건 이하' in html
    assert got['관련 요청'] == '값 없음'                                          # 읽지 못한 것은 0이 아님


@pytestmark_node
def test_fold_state_survives_rerender_and_keeps_full_text():
    out = node_run("""
const d = cases.d;
ui.hist.fold = {};
const closed = histDetailHtml(d);
const handler = listeners.find((x) => x[0] === 'toggle')[1];
handler({target: {dataset: {fold: 'clock'}, open: true}});
const opened = histDetailHtml(d);
handler({target: {dataset: {fold: 'clock'}, open: false}});
console.log(JSON.stringify({closed, opened, after: histDetailHtml(d)}));
""", {'d': detail_data()})
    assert '<details class="hs-fold" data-fold="clock">' in out['closed']       # 기본은 접힘
    assert '<details class="hs-fold" data-fold="clock" open>' in out['opened']  # 다시 그려도 펼친 채
    assert 'data-fold="clock" open' not in out['after']
    assert 'ROS 시각: 설명' in out['closed']                                   # 문구는 접혀 있어도 그대로 들어 있음


@pytestmark_node
def test_stats_head_foot_and_fold_for_each_database(tmp_path):
    old = tmp_path / 'old.db'
    db = sqlite3.connect(str(old), isolation_level=None)
    db.executescript(COPY_DDL)
    add_event(db, 'x', 'O1', phase='moving')
    db.close()
    data = ms.stats_all([str(old), stats_fixture(tmp_path)])
    out = node_run('ui.hist.fold = {}; console.log(JSON.stringify({html: statsHtml(cases.d)}));',
                   {'d': data})
    html = out['html']
    assert 'DB 1 / 2' in html and 'DB 2 / 2' in html
    assert '버전 0 · 실행 구분 없음' in html                                       # 형식 알림 알약
    assert html.count('class="hs-foot"') == 2 and html.count('읽기 전용') == 2
    assert 'data-fold="stats0"' in html and 'data-fold="stats1"' in html           # DB마다 따로 접음
    assert 'title="' + str(old) + '"' in html                                      # 전체 경로는 title
    assert '실행·환경별로 셈' in html or '한 묶음으로 셈' in html
    assert 'DB 경로' in html
    assert '성공률 = 완료(completed)' in html            # 세는 방법 설명은 접힌 칸 안에 문구 그대로
    assert not PART.search(text_of(html))


def test_page_has_no_verdict_words_and_no_old_info_box():
    page = HTML.read_text('utf-8')
    assert '불합격' not in page and '합격' not in page.replace('합격선', '')
    assert 'class="hist-head"' not in page                                       # 맨 위 DB 설명 상자는 없앰
