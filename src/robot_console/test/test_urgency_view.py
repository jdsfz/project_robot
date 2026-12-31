"""
급한 것 먼저 보이기 시험 (작업 53 R1~R6): 기한 막대·남은 시간, 목록 순서, 로봇별 입력 격자, 바뀐 것 강조.

기대값 출처: _workspace/53_instruction_urgency_view.md의 요구 표. 기한 값(3초·10초)은 config/console.yaml의
c_reply_timeout·a_reply_timeout 잠정값이다. 화면 함수는 index.html에서 꺼내 node로 돌린다 (ROS는 쓰지 않는다).
실제 브라우저에서의 모양·넘침·강조 중 배치·클릭 유지는 캡처와 측정으로 확인한다 (notes).
"""
import json
import pathlib
import re
import shutil
import subprocess

import pytest
from test_redraw_guard import JS as GUARD_JS

HTML = pathlib.Path(__file__).resolve().parents[1] / 'web' / 'index.html'
needs_node = pytest.mark.skipif(shutil.which('node') is None, reason='node 없음')

JS = r"""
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
const line = (re) => src.match(re)[0];
// 가짜 화면: 강조 대상 요소와 움직임 줄이기 설정
const page = {els: [], calm: false};
const mkEl = (fl) => ({dataset: {fl}, runs: [],
                       animate(frames, opt) { this.runs.push({frames, opt}); }});
globalThis.document = {querySelectorAll: () => page.els};
globalThis.matchMedia = () => ({matches: page.calm});
globalThis.getComputedStyle = () => ({getPropertyValue: () => ' #123456 '});
const ui = {};
eval(line(/const esc = .*;/) + line(/const secs = .*;/)
     + line(/const DUE_BAR_SPAN = [^;]*;/) + line(/const DUE_NEAR = [^;]*;/)
     + line(/const FLASH_MS = [^;]*;/) + line(/ui\.urg = .*;/)
     + 'const relayWhy = () => "";'
     + ['requestDue', 'attentionDue', 'dueHtml', 'noDueHtml', 'attentionId', 'attentionOrder',
        'freshKeys', 'markChanges', 'attentionAgo', 'inputCell', 'inputRowSum'].map(pick).join('')
     + ';globalThis.f = {requestDue, attentionDue, dueHtml, noDueHtml, attentionId,'
     + ' attentionOrder, freshKeys, markChanges, attentionAgo, inputCell, inputRowSum,'
     + ' FLASH_MS};');
const cases = JSON.parse(process.argv[2]);
const text = (h) => h.replace(/<[^>]*>/g, ' ').replace(/\s+/g, ' ').trim();
const out = {due: {}, bar: {}, order: {}, cell: {}, sum: {}};
for (const [k, [s, r]] of Object.entries(cases.due)) {
  const d = f.requestDue(s, r), h = f.dueHtml(d);
  const w = [...h.matchAll(/class="(din|dov|dtk)" style="([^"]*)"/g)].map((m) => [m[1], m[2]]);
  out.due[k] = d && {limit: d.limit, left: +d.left.toFixed(2), what: d.what};
  out.bar[k] = {text: text(h), parts: Object.fromEntries(w),
                state: (h.match(/class="dueb (\w+)"/) || [])[1] || null};
}
out.none = Object.fromEntries(Object.entries(cases.none).map(([k, [s, it]]) =>
  [k, text(f.noDueHtml(it, f.attentionAgo(s, it)))]));
// 순서: 같은 항목들을 0.5초씩 10번(5초) 다시 그려도 자리가 그대로인지 본다
const anchors = new Map();
const ids = (s) => f.attentionOrder(s, s.attention, anchors).map((r) => r.id);
const seq = cases.order.map(ids);
out.order = {first: seq[0], changes: seq.filter((x) => x.join() !== seq[0].join()).length,
             anchors: anchors.size};
// 항목이 사라지면 기억도 지운다
ids({...cases.order[0], attention: []});
out.order.afterEmpty = anchors.size;
for (const [k, inp] of Object.entries(cases.cell)) {
  const h = f.inputCell('r1', 'odom', inp);
  const m = (re) => (h.match(re) || [])[1];
  out.cell[k] = {cls: m(/class="gi (\w+)"/), text: text(h), fl: m(/data-fl="([^"]*)"/),
                 title: m(/title="([^"]*)"/)};
}
for (const [k, list] of Object.entries(cases.sum)) out.sum[k] = text(f.inputRowSum(list));
// 강조: 조회 순서대로 markChanges를 부르고, 그때마다 화면에 있는 요소 가운데 강조가 걸린 것을 적는다
out.flash = {};
for (const [k, steps] of Object.entries(cases.flash)) {
  Object.assign(ui.urg, {seen: null, cells: null, flash: new Map(), done: new WeakSet()});
  page.calm = k === 'calm';
  out.flash[k] = steps.map(([now, s, shown, keep]) => {
    if (!keep) page.els = shown.map(mkEl);
    f.markChanges(s, now);
    return page.els.filter((e) => e.runs.length).map((e) => ({
      fl: e.dataset.fl, n: e.runs.length, ms: e.runs[0].opt.duration,
      iter: e.runs[0].opt.iterations || 1, same: JSON.stringify(e.runs[0].frames[0])
        === JSON.stringify(e.runs[0].frames[1]), keys: Object.keys(e.runs[0].frames[0]).sort()}));
  });
}
out.flashMs = f.FLASH_MS;
console.log(JSON.stringify(out));
"""

T = {'c': 3.0, 'a': 10.0}   # config/console.yaml c_reply_timeout·a_reply_timeout (잠정값)


def req(rid, stage, sent=None, c=None):
    """요청 하나 (/api/state requests 항목에서 화면이 쓰는 키만)."""
    return {'request_id': rid, 'stage': stage, 'sent_elapsed_s': sent, 'c_elapsed_s': c}


def state(requests=(), attention=(), now=1000.0, timeouts=T, robots=None):
    """화면이 받는 상태에서 이 시험이 쓰는 부분."""
    robots = robots or {}
    return {'server_time': now, 'reply_timeouts': timeouts, 'requests': list(requests),
            'attention': list(attention), 'robot_order': list(robots),
            'robots': {k: {'inputs': v} for k, v in robots.items()}}


def att_req(rid, kind, stage, elapsed):
    """요청에서 나온 확인 필요 항목."""
    return {'kind': kind, 'request_id': rid, 'stage': stage, 'elapsed_s': elapsed}


def order_states():
    """항목 5개가 0.5초씩 흐르는 11번의 조회. 서버가 주는 순서는 일부러 급한 순서와 다르게 둔다."""
    out = []
    for i in range(11):
        dt = 0.5 * i
        requests = [req('q-over-c', 'no_c_reply', sent=5.0 + dt),
                    req('q-over-a', 'no_a_reply', sent=40.0 + dt, c=30.0 + dt),
                    req('q-left-a2', 'c_accepted', sent=3.0 + dt, c=2.0 + dt),
                    req('q-left-a1', 'c_accepted', sent=5.0 + dt, c=4.5 + dt)]
        attention = [
            {'kind': 'input_stale', 'robot_id': 'r2', 'elapsed_s': 7.0 + dt, 'inputs': ['odom']},
            {'kind': 'mission_hold', 'hold_id': 'h1', 'since': 900.0},
            att_req('q-left-a2', 'request_waiting_a', 'c_accepted', 2.0 + dt),
            att_req('q-over-c', 'request_unconfirmed', 'no_c_reply', 5.0 + dt),
            att_req('q-left-a1', 'request_waiting_a', 'c_accepted', 4.5 + dt),
            att_req('q-over-a', 'request_unconfirmed', 'no_a_reply', 30.0 + dt),
        ]
        out.append(state(requests, attention, now=1000.0 + dt))
    return out


OK = {'status': 'ok', 'age_s': 0.2, 'timeout_s': 2.0}
STALE = {'status': 'stale', 'age_s': 12.4, 'timeout_s': 2.0}
NEVER = {'status': 'never', 'age_s': None, 'timeout_s': 2.0}
OFF = {'status': 'never', 'age_s': None, 'enabled': False}


def flash_cases():
    """강조 장면: (지금 시각 ms, 상태, 화면에 있는 강조 대상 이름, 요소를 그대로 둘지)."""
    hold = {'kind': 'mission_hold', 'hold_id': 'h1', 'since': 900.0}
    stale = {'kind': 'input_stale', 'robot_id': 'r1', 'elapsed_s': 3.0, 'inputs': ['odom']}
    a_ok = {'r1': {'odom': OK, 'camera': NEVER}}
    a_bad = {'r1': {'odom': STALE, 'camera': NEVER}}
    cell, card, old = 'cell:r1|odom', 'att:stale:r1', 'att:hold:h1'
    return {
        # 처음 화면을 열 때 이미 있던 항목·단절은 강조하지 않는다
        'initial': [(0, state(attention=[hold, stale], robots=a_bad), [old, card, cell], False)],
        # 정상 → 단절: 새 항목과 방금 끊긴 칸만 한 번. 다음 조회(같은 요소)에서 다시 걸지 않는다.
        # 통째로 다시 그려져 요소가 바뀌면 남은 시간만큼만 잇는다. 시간이 지나면 끝.
        'new': [(0, state(attention=[hold], robots=a_ok), [old, cell], False),
                (500, state(attention=[hold, stale], robots=a_bad), [old, card, cell], False),
                (1000, state(attention=[hold, stale], robots=a_bad), [], True),
                (1500, state(attention=[hold, stale], robots=a_bad), [old, card, cell], False),
                (2500, state(attention=[hold, stale], robots=a_bad), [old, card, cell], False)],
        # 단절 → 정상(풀림)은 강조하지 않는다
        'cleared': [(0, state(attention=[stale], robots=a_bad), [card, cell], False),
                    (500, state(attention=[], robots=a_ok), [cell], False)],
        # 움직임 줄이기 설정: 흐려지는 움직임 없이 같은 테두리만 잠깐
        'calm': [(0, state(attention=[], robots=a_ok), [cell], False),
                 (500, state(attention=[stale], robots=a_bad), [card, cell], False)],
    }


CASES = {
    'due': {
        # R1: 임무 서버 응답 대기(기한 3초) — 기한 전·근처·넘김
        'c_before': [state(), req('q1', 'requested', sent=1.2)],
        'c_near': [state(), req('q1', 'requested', sent=2.6)],
        'c_over': [state(), req('q1', 'no_c_reply', sent=5.1)],
        'c_over_small': [state(), req('q1', 'no_c_reply', sent=3.6)],
        # R1: 로봇 확인 대기(기한 10초) — 수락 뒤 경과로 잰다
        'a_before': [state(), req('q2', 'c_accepted', sent=4.0, c=3.0)],
        'a_over': [state(), req('q2', 'no_a_reply', sent=40.0, c=30.0)],
        # 넘긴 양이 막대 끝을 넘으면 끝에서 멈춘다
        'a_far': [state(), req('q2', 'no_a_reply', sent=400.0, c=300.0)],
        # R2: 기한을 지어내지 않는다 — 끝난 요청, 기한 값 없음, 경과 없음
        'done': [state(), req('q3', 'a_confirmed', sent=4.0, c=3.0)],
        'no_limit': [state(timeouts={}), req('q4', 'requested', sent=1.0)],
        'no_elapsed': [state(), req('q5', 'requested')],
    },
    'none': {
        'hold': [state(), {'kind': 'mission_hold', 'hold_id': 'h1', 'since': 958.0}],
        'hold_unknown': [state(), {'kind': 'mission_hold', 'hold_id': 'h1', 'since': None}],
        'stale': [state(), {'kind': 'input_stale', 'robot_id': 'r1', 'elapsed_s': 12.4}],
        'lock': [state(), {'kind': 'mission_recovering', 'mission_id': 'm1', 'elapsed_s': None}],
    },
    'order': order_states(),
    'cell': {'ok': OK, 'stale': STALE, 'never': NEVER, 'off': OFF, 'missing': None},
    'sum': {'all_ok': [OK] * 5, 'one_bad': [OK, OK, STALE, OK, OK],
            'mixed': [OK, STALE, NEVER, OFF, STALE], 'none_yet': [NEVER] * 5},
    'flash': flash_cases(),
}


@pytest.fixture(scope='module')
def view():
    """화면 함수를 node로 돌린 결과."""
    if shutil.which('node') is None:
        pytest.skip('node 없음')
    done = subprocess.run(['node', '-e', JS, str(HTML), json.dumps(CASES)],
                          capture_output=True, text=True, timeout=30)
    assert done.returncode == 0, done.stderr
    return json.loads(done.stdout)


def pct(value):
    """막대 style의 'width:12.3%'에서 숫자를 꺼낸다."""
    return {k: float(v) for k, v in re.findall(r'(left|width):([\d.]+)%', value)}


@needs_node
def test_due_uses_only_received_values(view):
    """R1·R2: 기한은 받은 기한 값과 서버가 잰 경과로만 만든다. 하나라도 없으면 막대가 없다."""
    due = view['due']
    assert due['c_before'] == {'limit': 3.0, 'left': 1.8, 'what': '임무 서버 응답'}
    assert due['c_over'] == {'limit': 3.0, 'left': -2.1, 'what': '임무 서버 응답'}
    assert due['a_before'] == {'limit': 10.0, 'left': 7.0, 'what': '로봇 확인'}
    assert due['a_over'] == {'limit': 10.0, 'left': -20.0, 'what': '로봇 확인'}
    for key in ('done', 'no_limit', 'no_elapsed'):
        assert due[key] is None
        assert view['bar'][key] == {'text': '', 'parts': {}, 'state': None}


@needs_node
def test_bar_shows_elapsed_against_limit(view):
    """R1: 막대는 기한 대비 지난 시간이고, 눈금은 기한 자리(전체의 2/3)에 늘 있다."""
    bar = view['bar']
    assert bar['c_before']['state'] == 'in' and bar['c_near']['state'] == 'near'
    tick = pct(bar['c_before']['parts']['dtk'])['left']
    assert tick == pytest.approx(66.7, abs=0.05)
    width = pct(bar['c_before']['parts']['din'])['width']
    assert width == pytest.approx(1.2 / 3.0 * tick, abs=0.06)
    assert pct(bar['c_before']['parts']['dov'])['width'] == 0.0
    assert pct(bar['a_before']['parts']['din'])['width'] == pytest.approx(0.3 * tick, abs=0.06)
    for key in bar:
        if bar[key]['parts']:
            assert pct(bar[key]['parts']['dtk'])['left'] == tick


@needs_node
def test_bar_overrun_is_a_separate_part_with_word(view):
    """R1: 기한을 넘기면 넘긴 만큼을 눈금 뒤 다른 부분으로 그리고 「초과」 글자를 함께 적는다."""
    bar = view['bar']
    over = bar['c_over']
    assert over['state'] == 'over' and '초과' in over['text']
    assert pct(over['parts']['din'])['width'] == pytest.approx(66.7, abs=0.05)
    got = pct(over['parts']['dov'])
    assert got['left'] == pytest.approx(66.7, abs=0.05)
    assert got['width'] == pytest.approx(33.3, abs=0.05)   # 2.1초 넘김은 막대 끝(기한의 1.5배)에서 멈춘다
    small = pct(bar['c_over_small']['parts']['dov'])
    assert small['width'] == pytest.approx(0.6 / 3.0 * 66.67, abs=0.06)
    # 많이 넘겨도 막대 밖으로 나가지 않는다
    far = pct(bar['a_far']['parts']['dov'])
    assert far['left'] + far['width'] <= 100.0
    assert '초과' not in bar['c_before']['text']


@needs_node
def test_left_or_over_time_in_same_place(view):
    """R3: 남은 시간·넘긴 시간을 같은 자리에 적고, 기한 값이 잠정값임을 함께 적는다."""
    bar = view['bar']
    assert bar['c_before']['text'] == '◔ 1.8s 남음 임무 서버 응답 기한 3.0s · 잠정값'
    assert bar['c_near']['text'].startswith('◔ 0.4s 남음 · 곧 기한')
    assert bar['c_over']['text'] == '⚠ 2.1s 넘김 · 초과 임무 서버 응답 기한 3.0s · 잠정값'
    assert bar['a_over']['text'] == '⚠ 20.0s 넘김 · 초과 로봇 확인 기한 10.0s · 잠정값'


@needs_node
def test_items_without_limit_show_elapsed_only(view):
    """R2: 기한이 없는 항목은 막대 없이 지난 시간만 적는다. 모르는 시각은 0으로 채우지 않는다."""
    none = view['none']
    assert none['hold'] == '⏱ 42.0s 지남 기한 없음'
    assert none['hold_unknown'] == '⏱ 시작 시각 제공 안 됨 기한 없음'
    assert none['stale'] == '⏱ 마지막 수신 뒤 12.4s 기한 없음'
    assert none['lock'] == '⏱ 시작 시각 제공 안 됨 기한 없음'
    html = HTML.read_text(encoding='utf-8')
    body = html[html.index('function noDueHtml('):html.index('function attentionId(')]
    assert 'dueb' not in body


@needs_node
def test_order_overdue_then_left_then_no_limit(view):
    """R3: 기한 넘긴 것(많이 넘긴 순) → 남은 것(적게 남은 순) → 기한 없는 것(오래된 순)."""
    assert view['order']['first'] == [
        'req:q-over-a:a',     # 20초 넘김
        'req:q-over-c:c',     # 2초 넘김
        'req:q-left-a1:a',    # 5.5초 남음
        'req:q-left-a2:a',    # 8초 남음
        'hold:h1',            # 기한 없음, 100초 전부터
        'stale:r2',           # 기한 없음, 7초 전부터
    ]


@needs_node
def test_order_does_not_move_over_five_seconds(view):
    """R3: 같은 항목들이면 0.5초마다 다시 그려도 자리가 바뀌지 않는다. 사라진 항목의 기억은 지운다."""
    assert view['order']['changes'] == 0
    assert view['order']['anchors'] == 6 and view['order']['afterEmpty'] == 0


@needs_node
def test_grid_cell_meaning(view):
    """R4: 칸은 기호와 글자로 뜻을 적는다 — 정상 ✓ 경과, 단절 ✕ 경과, 수신 전 —, 꺼 둠."""
    cell = view['cell']
    assert (cell['ok']['cls'], cell['ok']['text']) == ('ok', '✓ 0.2s')
    assert (cell['stale']['cls'], cell['stale']['text']) == ('bad', '✕ 단절 12.4s')
    assert cell['stale']['title'].startswith('단절: ') and cell['ok']['title'].startswith('정상: ')
    assert (cell['never']['cls'], cell['never']['text']) == ('nv', '— 수신 전')
    assert (cell['off']['cls'], cell['off']['text']) == ('off', '○ 꺼 둠')
    assert (cell['missing']['cls'], cell['missing']['text']) == ('nv', '? 값 없음')
    assert cell['stale']['fl'] == 'cell:r1|odom'
    assert '잠정값' in cell['ok']['title'] and '단절 아님' in cell['never']['title']


@needs_node
def test_grid_row_summary(view):
    """R4: 줄 끝에 「정상 n / m」과 단절 수. 수신 전은 단절로 세지 않고, 꺼 둔 입력은 분모에서 뺀다."""
    assert view['sum'] == {
        'all_ok': '정상 5 / 5',
        'one_bad': '정상 4 / 5 · ✕ 단절 1',
        'mixed': '정상 1 / 4 · ✕ 단절 2 · 수신 전 1',
        'none_yet': '정상 0 / 5 · 수신 전 5',
    }


def test_grid_style_has_no_hatching():
    """R4: 빗금(반복 줄무늬)을 쓰지 않고, 수신 전 칸은 점선 테두리다."""
    html = HTML.read_text(encoding='utf-8')
    css = html[html.index('/* ---- 급한 것 먼저 (작업 53)'):html.index('</style>')]
    urgency = css[:css.index('@media (prefers-reduced-motion:reduce) { .dueb i')]
    assert 'repeating-linear-gradient' not in urgency and 'linear-gradient' not in urgency
    assert '.gi.nv { border:1px dashed' in urgency
    assert '.gi.bad { background:var(--bad); color:var(--on-bad)' in urgency


@needs_node
def test_flash_skips_what_was_there_at_first_load(view):
    """R6: 화면을 처음 열 때 이미 있던 항목·단절 칸은 강조하지 않는다."""
    assert view['flash']['initial'] == [[]]


@needs_node
def test_flash_once_for_new_item_and_new_stale_cell(view):
    """R6: 새 항목과 방금 단절된 칸만 한 번(1~2초, 반복 없음) 강조한다."""
    steps = view['flash']['new']
    assert steps[0] == []
    assert sorted(x['fl'] for x in steps[1]) == ['att:stale:r1', 'cell:r1|odom']
    assert 1000 <= view['flashMs'] <= 2000
    for run in steps[1]:
        assert run == {'fl': run['fl'], 'n': 1, 'ms': view['flashMs'], 'iter': 1, 'same': False,
                       'keys': ['outline', 'outlineOffset']}
    # 같은 요소에 다시 걸지 않는다
    assert [x['n'] for x in steps[2]] == [1, 1]
    # 요소가 새로 그려지면 남은 시간만큼만 잇는다
    assert sorted((x['fl'], x['ms']) for x in steps[3]) == [
        ('att:stale:r1', view['flashMs'] - 1000), ('cell:r1|odom', view['flashMs'] - 1000)]
    # 시간이 지나면 더 강조하지 않는다
    assert steps[4] == []


@needs_node
def test_flash_not_for_cleared_input(view):
    """R6: 단절이 풀린 것은 강조하지 않는다."""
    assert view['flash']['cleared'] == [[], []]


@needs_node
def test_flash_without_motion_when_reduced(view):
    """R6: 움직임 줄이기 설정이면 흐려지는 움직임 없이 같은 테두리만 잠깐 둔다."""
    runs = view['flash']['calm'][1]
    assert len(runs) == 2 and all(x['same'] is True and x['iter'] == 1 for x in runs)


def test_flash_does_not_change_layout_properties():
    """R6: 강조는 테두리(outline)만 쓰고 클래스·크기를 바꾸지 않는다 (배치가 밀리지 않는다)."""
    html = HTML.read_text(encoding='utf-8')
    body = html[html.index('function markChanges('):html.index('function renderLeft(')]
    assert 'classList' not in body and 'innerHTML' not in body and '.style.' not in body
    assert 'outline' in body and 'iterations' not in body


@needs_node
def test_bar_update_does_not_rewrite_area():
    """R1·R7: 막대 길이(style)와 남은 시간 글자만 바뀌면 그 값만 고치고 버튼은 같은 요소로 남는다."""
    extra = r"""
  a = area('a53');
  const bar = (w, t) => '<div class="urg"><div class="dueb in"><i class="din" style="width:' + w
    + '%"></i></div><b>' + t + '</b></div><button data-ask="approve" data-robot="r1">승인</button>';
  a.innerHTML = bar('10.0', '2.5s 남음');
  const btn53 = a.childNodes[1]; c0 = snap();
  a.innerHTML = bar('21.1', '2.0s 남음');
  out.bar53 = {writes: count.html - c0.html, kept: a.childNodes[1] === btn53, html: a.innerHTML};
  // 막대의 상태(class)가 바뀌면 통째로 다시 쓴다
  c0 = snap();
  a.innerHTML = bar('21.1', '2.0s 남음').replace('dueb in', 'dueb over');
  out.bar53cls = {writes: count.html - c0.html};
  console.log(JSON.stringify(out));
"""
    marker = '  console.log(JSON.stringify(out));\n'
    assert GUARD_JS.count(marker) == 1
    done = subprocess.run(['node', '-e', GUARD_JS.replace(marker, extra), str(HTML)],
                          capture_output=True, text=True, timeout=30)
    assert done.returncode == 0, done.stderr
    got = json.loads(done.stdout)
    assert got['bar53']['writes'] == 0 and got['bar53']['kept'] is True
    assert 'width:21.1%' in got['bar53']['html'] and '2.0s 남음' in got['bar53']['html']
    assert got['bar53cls'] == {'writes': 1}


def test_page_wires_urgency_view():
    """R1·R3·R4·R6: 화면이 요청 카드에 막대를, 목록에 순서를, 표에 격자 칸을, 그리기 뒤에 강조를 건다."""
    html = HTML.read_text(encoding='utf-8')
    assert '${dueHtml(requestDue(s, r))}' in html
    assert 'attentionOrder(s, att, ui.urg.anchors).filter(' in html
    assert '<td class="gc">${inputCell(rid, n, I[n])}</td>' in html
    assert 'renderInputs(s);\n  markChanges(s, performance.now());' in html
    # 구분 단추는 그대로 (전체/승인/미확인/단절)
    assert 'ATT_GROUP[row.it.kind] === ui.attFilter' in html
