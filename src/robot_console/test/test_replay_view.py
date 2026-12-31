"""
지나온 길과 되감기 화면 시험 (작업 50 R1~R8).

기대값 출처: _workspace/50_instruction_replay_view.md의 요구 표와, 작업 49가 정한 /api/track 응답 뜻
(구간은 begin_reason으로 끊긴 사유를 알리고, 이어 받은 첫 구간은 range_start다).
화면 코드(index.html)에서 순수 함수를 꺼내 node에서 돌린다. 시각 표기는 TZ=UTC로 고정한다.
마우스로 띠를 끄는 동작과 넘침·가림은 여기서 시험할 수 없어 _workspace/repro/50_*.sh 측정으로 확인한다 (notes).
"""
import json
import os
import pathlib
import re
import shutil
import subprocess

import pytest

HTML = pathlib.Path(__file__).resolve().parents[1] / 'web' / 'index.html'
PAGE = HTML.read_text(encoding='utf-8')
# 길·되감기 상태(trail·replay 객체)를 읽거나 쓰는 코드
STATE_USE = r'\b(?:replay|trail)\s*[.\[]'
needs_node = pytest.mark.skipif(shutil.which('node') is None, reason='node 없음')

PRELUDE = r"""
const src = require('fs').readFileSync(process.argv[1], 'utf8');
const pick = (name) => {
  let i = src.indexOf('function ' + name + '(');
  if (i < 0) throw new Error('함수 없음: ' + name);
  let d = 0, j = src.indexOf('{', src.indexOf(')', i)), end = j;
  for (let k = j; ; k++) {
    if (src[k] === '{') d++;
    if (src[k] === '}' && --d === 0) { end = k + 1; break; }
  }
  if (src.slice(i - 6, i) === 'async ') i -= 6;
  return src.slice(i, end);
};
// 한 줄짜리 const 정의를 그대로 꺼낸다
const line = (name) => {
  const m = src.match(new RegExp('^const ' + name + ' = .*;$', 'm'));
  if (!m) throw new Error('정의 없음: ' + name);
  return m[0];
};
eval([line('esc'), line('pad2'), line('hms'), line('deg'), line('hmsMs'),
  line('polyPoints')].join('\n')
  .replace(/^const /gm, 'var '));
eval(src.match(/^const TRACK_REASONS = \{[\s\S]*?\};$/m)[0].replace(/^const /, 'var '));
eval(line('RP_RING_MIN_PX').replace(/^const /, 'var '));
eval(line('RP_ID_DIRS').replace(/^const /, 'var '));
eval(line('RP_ID_BLOCKED').replace(/^const /, 'var '));
eval(line('RP_ID_OWN_RATIO').replace(/^const /, 'var '));
for (const f of ['replayMarkScale', 'rpIdGrade', 'rpIdPick', 'rpLinkNeeded', 'rpLinkLine',
  'dayHms', 'trailSource', 'trackEmpty', 'trackMerge',
  'trackShown', 'trackAt',
  'trackBars',
  'missionMarks', 'trackNotes', 'notesHtml', 'trailSvg', 'replayMarkSvg', 'tagWidth',
    'replayItems',
  'replayItemHtml', 'replayLanesHtml']) eval(pick(f).replace(/^function (\w+)/,
    'var $1 = function'));
const pts = (t0, n, step, x0, mission) => Array.from({length: n}, (_, i) =>
  ({t_ms: t0 + i * step, x: (x0 || 0) + i, y: 0, yaw: 0,
    mission: mission === undefined ? null : mission}));
const seg = (t0, n, o) => { const p = pts(t0, n, 500, (o || {}).x0, (o || {}).mission);
  return Object.assign({source: 'robot_status', frame_id: 'map', begin_reason: 'console_start',
    start_ms: t0,
    end_ms: p[p.length - 1].t_ms, points: p, total_points: n}, o && o.set); };
const resp = (segments, o) => Object.assign({source: 'robot_status', segments, invalid: [],
  earliest_ms: null,
  total_points: segments.reduce((n, g) => n + g.points.length, 0),
  returned_points: segments.reduce((n, g) => n + g.points.length, 0), thinned: false,
    truncated: false,
  file_error: '', read_from: 'memory'}, o);
const P = (x, y) => [x * 10, -y * 10];
const out = {};
"""


def run(body):
    """화면 함수를 꺼내 둔 node에서 body를 돌리고 out을 돌려준다."""
    env = dict(os.environ, TZ='UTC')
    script = PRELUDE + body + '\nconsole.log(JSON.stringify(out));'
    res = subprocess.run(['node', '-e', script, str(HTML)],
                         capture_output=True, text=True, timeout=30, env=env)
    assert res.returncode == 0, res.stderr
    return json.loads(res.stdout)


def func(name):
    """화면 코드에서 함수 하나의 본문 글을 꺼낸다."""
    start = PAGE.index(f'function {name}(')
    depth, k = 0, PAGE.index('{', PAGE.index(')', start))
    while True:
        if PAGE[k] == '{':
            depth += 1
        elif PAGE[k] == '}':
            depth -= 1
            if depth == 0:
                return PAGE[start:k + 1]
        k += 1


# ---------------------------------------------------------------- R2 출처
@needs_node
def test_trail_source_default_follows_live_marker():
    """고르지 않으면 지도가 있을 때 robot_status, 없을 때 odom이고 고른 값은 그대로 쓴다 (R2)."""
    got = run("""
out.map = trailSource(null, true); out.nomap = trailSource(null, false);
out.pick = [trailSource('odom', true), trailSource('robot_status', false)];
  out.bad = trailSource('tf', true);
""")
    assert got == {'map': 'robot_status', 'nomap': 'odom', 'pick': ['odom', 'robot_status'],
                   'bad': 'robot_status'}


def test_sources_shown_on_screen_and_never_mixed():
    """출처 단추 둘이 화면에 있고, 조회는 늘 출처 하나를 지정해 보낸다 (R2: 섞어 잇지 않는다)."""
    assert 'data-trail-src="robot_status"' in PAGE and 'data-trail-src="odom"' in PAGE
    for name in ('trailFetch', 'replayLoad'):
        body = func(name)
        assert body.count("trackGet('/api/track'") == body.count('source: src') >= 1, name


# ---------------------------------------------------------------- R1·R7 이어 받기
@needs_node
def test_merge_appends_range_start_to_last_segment():
    """이어 받은 첫 구간(range_start)은 앞 구간에 붙고 점이 겹치지 않는다 (R7)."""
    got = run("""
let d = trackMerge(null, resp([seg(1000, 3)]), 0);
d = trackMerge(d, resp([seg(2500, 2, {x0: 3, set: {begin_reason: 'range_start'}})]), 0);
out.n = d.segments.length; out.t = d.segments[0].points.map((p) => p.t_ms);
out.end = d.segments[0].end_ms; out.last = d.lastMs; out.count = d.count;
  out.reason = d.segments[0].begin_reason;
""")
    assert got == {'n': 1, 't': [1000, 1500, 2000, 2500, 3000], 'end': 3000, 'last': 3000,
                   'count': 5,
                   'reason': 'console_start'}


@needs_node
def test_merge_keeps_breaks_as_separate_segments():
    """끊긴 사유가 있는 구간, 출처·좌표계가 다른 구간은 붙이지 않는다 (R1: 구간 사이는 잇지 않는다)."""
    got = run("""
const base = () => trackMerge(null, resp([seg(1000, 3)]), 0);
const n = (g) => trackMerge(base(), resp([g]), 0).segments.length;
out.lost = n(seg(9000, 2, {set: {begin_reason: 'input_lost'}}));
out.frame = n(seg(2500, 2, {set: {begin_reason: 'range_start', frame_id: 'odom'}}));
out.source = n(seg(2500, 2, {set: {begin_reason: 'range_start', source: 'odom'}}));
out.two = trackMerge(base(), resp([seg(2500, 2, {set: {begin_reason: 'range_start'}}),
  seg(9000, 2, {set: {begin_reason: 'input_lost'}})]), 0).segments.map((g) => g.points.length);
""")
    assert got == {'lost': 2, 'frame': 2, 'source': 2, 'two': [5, 2]}


@needs_node
def test_merge_does_not_bridge_over_invalid_pose():
    """지난 조회가 위치 무효 표본으로 끝났으면 그 뒤 첫 구간을 앞 구간에 잇지 않는다 (R1)."""
    got = run("""
let d = trackMerge(null, resp([seg(1000, 3)]), 0);
d = trackMerge(d, resp([], {invalid: [{source: 'robot_status', start_ms: 2500, end_ms: 3500,
  rows: 3}]}), 0);
out.tail = d.tailInvalid; out.last = d.lastMs;
d = trackMerge(d, resp([seg(4000, 2, {set: {begin_reason: 'range_start'}})]), 0);
out.n = d.segments.length; out.reason = d.segments[1].begin_reason; out.tail2 = d.tailInvalid;
out.bad = d.invalid.reduce((n, b) => n + b.rows, 0);
""")
    assert got == {'tail': True, 'last': 3500, 'n': 2, 'reason': 'pose_invalid', 'tail2': False,
                   'bad': 3}


@needs_node
def test_merge_drops_points_older_than_window():
    """그리는 구간보다 오래된 점은 버리고, 빈 구간은 없앤다."""
    got = run("""
let d = trackMerge(null, resp([seg(1000, 3), seg(9000, 3,
  {set: {begin_reason: 'input_lost'}})]), 0);
d = trackMerge(d, resp([]), 9500);
out.seg = d.segments.map((g) => [g.start_ms, g.points.length]); out.count = d.count;
  out.last = d.lastMs;
""")
    assert got == {'seg': [[9500, 2]], 'count': 2, 'last': 10000}


@needs_node
def test_trail_fetch_requests():
    """이어 받기 요청의 since_ms와 조회 실패 뒤의 상태를 확인한다 (R6·R7)."""
    body = PRELUDE + """
eval(pick('trackGet')); eval(pick('trailFetch')); eval(pick('hasMapOf'));
var TRACK_UI = {windowMs: 600000, refreshMs: 60000, maxPoints: 2000};
var trail = {pick: null, robots: {}, rev: 0};
var trackNowMs = (s) => Math.round(s.server_time * 1000);
const urls = []; const replies = [];
var fetchJson = async (url) => { urls.push(url); const data = replies.shift();
  if (data === 'fail') { const e = new Error('x'); e.name = 'AbortError'; throw e; }
  return {ok: true, status: 200, data}; };
const state = (sec) => ({server_time: sec, robot_order: ['r1'], shared: {map: {status: 'ok',
  value: {valid: true}}}});
const snap = [];
const step = (sec, data) => { replies.push(data); return trailFetch(state(sec)).then(() => {
  const d = trail.robots.r1; snap.push([d.error, d.count, d.segments.length]); }); };
step(1002, resp([seg(1000000, 3)]))
  .then(() => step(1004, resp([seg(1001500, 2, {x0: 3, set: {begin_reason: 'range_start'}})])))
  .then(() => step(1006, 'fail'))
  .then(() => step(1008, resp([seg(1000000, 9)])))
  .then(() => step(1010, resp([])))
  .then(() => step(1069, resp([seg(1000000, 9)])))
  .then(() => console.log(JSON.stringify({urls, snap})));
"""
    res = subprocess.run(['node', '-e', body, str(HTML)], capture_output=True, text=True,
                         timeout=30, env=dict(os.environ, TZ='UTC'))
    assert res.returncode == 0, res.stderr
    got = json.loads(res.stdout)
    since = [int(re.search(r'since_ms=(-?\d+)', u).group(1)) for u in got['urls']]
    # 처음: 지금(1002초) - 10분. 다음: 마지막 표본(1001000) + 1. 셋째(실패한 조회)도 이어 받기였다.
    # 실패 뒤: 다시 전체. 그 뒤: 이어 받기.
    # 마지막(1069초): 전체를 받은 지(1008초) 60초가 넘어 다시 전체
    assert since == [1002000 - 600000, 1001001, 1002001, 1008000 - 600000, 1004001,
                     1069000 - 600000]
    for u in got['urls']:
        assert 'source=robot_status' in u and 'robot=r1' in u and 'max_points=2000' in u
    # 실패하면 받아 둔 길(5점)은 그대로 두고 실패만 적는다. 빈 길로 바꾸지 않는다
    assert got['snap'] == [['', 3, 1], ['', 5, 1], ['응답 없음', 5, 1], ['', 9, 1], ['', 9, 1],
                           ['', 9, 1]]


def test_state_poll_does_not_fetch_track():
    """0.5초 상태 조회(poll·render)는 길을 받지 않는다 (R7)."""
    for name in ('poll', 'render'):
        assert '/api/track' not in func(name) and 'trailFetch' not in func(name), name
    assert 'setTimeout(trailTick, TRACK_UI.intervalMs)' in func('trailTick')


# ---------------------------------------------------------------- R1 그리기
@needs_node
def test_trail_svg_one_line_per_segment_with_names():
    """구간마다 선 하나(구간 사이는 잇지 않음), 시작점에 「이름 시각」을 적는다 (R1, 색만으로 가르지 않는다)."""
    got = run("""
const svg = trailSvg([{name: 'R1', color: 'var(--r1)', segments: [seg(1000, 3), seg(60000, 2,
  {x0: 9}), seg(90000, 1)]},
  {name: 'R<2>', color: 'var(--r2)', segments: [seg(1000, 2)]}], P, 5, 2);
out.lines = svg.match(/<polyline[^>]*>/g);
  out.labels = svg.match(/<text[^>]*>[^<]*/g).map((x) => x.replace(/<text[^>]*>/, ''));
out.starts = (svg.match(/class="tr-start"/g) || []).length;
  out.scale = (svg.match(/scale\\(2.000\\)/g) || []).length;
out.few = (trailSvg([{name: 'R1', color: 'c', segments: [seg(1000, 2), seg(5000, 2), seg(9000,
  2)]}], P, 1, 1).match(/<text/g) || []).length;
""")
    assert len(got['lines']) == 3          # 점 하나짜리 구간은 선이 없다
    assert 'points="0.0,0.0 10.0,0.0 20.0,0.0"' in got['lines'][0]
    assert 'points="90.0,0.0 100.0,0.0"' in got['lines'][1]      # 앞 구간의 끝(20,0)에서 이어지지 않는다
    assert 'stroke:var(--r1)' in got['lines'][0] and 'stroke:var(--r2)' in got['lines'][2]
    assert got['labels'] == ['R1 00:00:01', 'R1 00:01:00', 'R1 00:01:30', 'R&lt;2&gt; 00:00:01']
    assert got['starts'] == 4 and got['scale'] == 4 and got['few'] == 1


@needs_node
def test_segments_in_other_frame_are_hidden_and_counted():
    """좌표계가 지도 기준과 다른 구간은 그리지 않고 수를 센다 (R1). 기준이 없으면 첫 구간의 것을 쓴다."""
    got = run("""
const segs = [seg(1000, 2), seg(5000, 2, {set: {frame_id: 'odom'}}), seg(9000, 2,
  {set: {frame_id: 'odom'}})];
const a = trackShown(segs, 'map'); out.a = [a.frame, a.shown.length, a.hidden];
const b = trackShown(segs, null); out.b = [b.frame, b.shown.length, b.hidden];
const c = trackShown(segs, 'odom'); out.c = [c.shown.length, c.hidden];
out.note = notesHtml(trackNotes(trackMerge(null, resp(segs), null), {name: 'R1',
  src: 'robot_status', hidden: a.hidden, frame: 'map', today: 0}));
""")
    assert got['a'] == ['map', 1, {'odom': 2}] and got['b'] == ['map', 1, {'odom': 2}]
    assert got['c'] == [2, {'map': 1}]
    assert 'R1 구간 2개는 좌표계(odom)가 지도 기준(map)과 달라 그리지 않음' in got['note']


def test_invalid_pose_samples_never_reach_the_line():
    """위치 무효 표본은 응답의 invalid 묶음에만 있고, 길은 segments의 점으로만 그린다 (R1)."""
    assert 'invalid' not in func('trailSvg') and 'invalid' not in func('replayMarkSvg')
    assert '위치 무효 표본 ${bad}개는 길에 넣지 않음' in func('trackNotes')


# ---------------------------------------------------------------- R3 되감기
@needs_node
def test_track_at_uses_received_sample_without_interpolation():
    """고른 시각의 위치는 그 시각 이전 가장 가까운 표본이다. 사이를 채워 넣지 않는다 (R3, 받은 값만)."""
    got = run("""
const segs = [seg(1000, 3), seg(20000, 2, {x0: 50})];
const at = (t) => { const h = trackAt(segs, t, 6000);
  return h ? [h.point.t_ms, h.point.x] : null; };
out.before = at(999); out.exact = at(1000); out.between = at(1499); out.end = at(2000);
out.hold = at(8000); out.gap = at(8001); out.next = at(20000); out.after = at(26501);
out.cut = (() => { const h = trackAt([seg(1000, 3), seg(4000, 2, {x0: 50})], 4100, 6000);
  return [h.point.t_ms, h.point.x]; })();
out.heldToNext = (() => { const h = trackAt([seg(1000, 3), seg(4000, 2, {x0: 50})], 3999, 6000);
  return [h.point.t_ms, h.point.x]; })();
""")
    assert got == {'before': None, 'exact': [1000, 0], 'between': [1000, 0], 'end': [2000, 2],
                   'hold': [2000, 2], 'gap': None, 'next': [20000, 50], 'after': None,
                   'cut': [4000, 50], 'heldToNext': [2000, 2]}


@needs_node
def test_timeline_bars_leave_gaps_and_mark_mission_changes():
    """띠에는 기록이 있는 구간만 막대로 놓이고(끊긴 구간은 빈 칸), 임무가 바뀐 시각에 눈금이 선다 (R3)."""
    got = run("""
const segs = [seg(0, 5, {mission: null}), seg(6000, 3, {mission: 'M-1'})];
segs[1].points[2].mission = 'M-2';
out.bars = trackBars(segs, 0, 10000).map((b) => [b.left, b.width]);
out.clip = trackBars(segs, 1000, 6500).map((b) => [Math.round(b.left), Math.round(b.width)]);
out.marks = missionMarks(segs);
const html = replayLanesHtml([{name: 'R1', color: 'var(--r1)', segments: segs, count: 8},
  {name: 'R2', color: 'var(--r2)', segments: [], count: 0}], 0, 10000, 0);
out.nbar = (html.match(/class="rp-bar"/g) || []).length;
  out.ntick = (html.match(/class="rp-tick"/g) || []).length;
out.cnt = html.match(/<span class="rp-cnt">[^<]*/g).map((x) => x.slice(21));
out.tick = /left:60.00%[^>]*title="00:00:06 임무 바뀜: 없음 → M-1"/.test(html);
out.reason = html.includes('관제 시작');
""")
    assert got['bars'] == [[0, 20], [60, 10]]          # 2초~6초는 빈 칸
    assert got['clip'] == [[0, 18], [91, 9]]
    assert got['marks'] == [{'t_ms': 6000, 'mission': 'M-1', 'from': None},
                            {'t_ms': 7000, 'mission': 'M-2', 'from': 'M-1'}]
    assert got['nbar'] == 2 and got['ntick'] == 2 and got['tick'] and got['reason']
    assert got['cnt'] == ['8점 · 빈 칸 1', '기록 없음']


def test_replay_controls_exist():
    """시간 띠, 재생·멈춤, 배속 1배와 빠른 것, 「지금으로」가 화면에 있다 (R3·R4)."""
    for needle in ('id="rp-range"', 'data-replay="play"', 'data-replay-speed="1"',
                   'data-replay="live"', 'data-replay="list"', 'data-replay="open"',
                   'id="rp-lanes"', 'id="replay-badge"'):
        assert needle in PAGE, needle
    speeds = [int(x) for x in re.findall(r'data-replay-speed="(\d+)"', PAGE)]
    assert speeds[0] == 1 and max(speeds) > 1


# ---------------------------------------------------------------- R4 지금과 과거
@needs_node
def test_replay_marker_differs_from_live_marker_in_shape():
    """되감기 표식은 빈 고리와 점선 이름표이고, 「기록 시각」(표본을 받은 시각)을 적는다 (R4: 색만으로 가르지 않는다)."""
    got = run("""
const hit = {point: {t_ms: 43390000, x: 1, y: 2, yaw: 0}};
out.svg = replayMarkSvg({name: 'R1', color: 'var(--r1)'}, hit, P, false, 1);
out.iso = replayMarkSvg({name: 'R1', color: 'var(--r1)'}, hit, P, true, 1).includes('ry="8.0"');
""")
    svg = got['svg']
    assert '<ellipse class="rp-ring"' in svg and '<line class="rp-dir"' in svg
    assert 'rp-tagbox' in svg
    assert '<polygon' not in svg and '<path' not in svg      # 실시간 표식(채운 세모)과 다른 모양
    assert '>R1 기록 12:03:10<' in svg and got['iso']
    css = PAGE[:PAGE.index('</style>')]
    assert re.search(r'#map-replay \.rp-tagbox \{[^}]*stroke-dasharray', css)
    assert re.search(r'#pane-map\.replaying::after \{[^}]*dashed', css)


def test_replay_ring_carries_robot_name_outside_the_tag():
    """로봇 이름은 이름표 밖, 고리에 붙은 글로도 있다. 이름표가 감춰져도 고리를 색만으로 가르지 않는다 (r1 M1)."""
    got = run("""
const hit = {point: {t_ms: 43390000, x: 1, y: 2, yaw: 0}};
out.plan = replayMarkSvg({name: 'R2', color: 'var(--r2)'}, hit, P, false, 2, 1);
out.iso = replayMarkSvg({name: 'R2', color: 'var(--r2)'}, hit, P, true, 2, 1);
out.noScale = replayMarkSvg({name: 'R2', color: 'var(--r2)'}, hit, P, false, 2);
""")
    num = r'([-\d.]+)'
    for svg, ry in ((got['plan'], 14), (got['iso'], 8), (got['noScale'], 14)):
        ring = re.search(
            rf'<ellipse class="rp-ring"[^>]* cx="{num}" cy="{num}" rx="14.0" ry="{ry}.0"', svg)
        name = re.search(
            r'<text class="rp-id" data-spots="([^"]+)" transform="([^"]+)">R2</text>', svg)
        assert ring and name
        assert name.start() < svg.index('<g class="rp-tag"')          # 이름표 묶음 밖
        cx, cy = float(ring.group(1)), float(ring.group(2))
        texts = name.group(1).split('|')
        assert name.group(2) == texts[0]                               # 기본 자리는 위
        at = rf'translate\({num} {num}\) scale\(2\.000\)'
        spots = [tuple(float(v) for v in re.fullmatch(at, t).groups()) for t in texts]
        # 고리에 맞닿은 여덟 방향(위·아래·오른쪽·왼쪽·대각선 넷), 그다음은 글자 한 줄(32)씩
        # 더 떨어진 같은 순서로 5단계. 좌표는 글자 밑줄이라 가운데보다 9 아래다
        dirs = [(0, -1), (0, 1), (1, 0), (-1, 0),
                (0.75, -0.75), (-0.75, -0.75), (0.75, 0.75), (-0.75, 0.75)]
        want = []
        for far in (0, 32, 64, 96, 128):
            want += [(cx + ux * (14 + 24 + far), cy + uy * (ry + 17 + far) + 9)
                     for ux, uy in dirs]
        assert len(spots) == len(want)
        for (x, y), (wx, wy) in zip(spots, want):
            assert abs(x - wx) < 0.11 and abs(y - wy) < 0.11
    css = PAGE[:PAGE.index('</style>')]
    assert re.search(r'#map-replay \.rp-id \{[^}]*fill:var\(--mp-ink\)', css)
    # 감추는 규칙은 이름표(rp-tag)에만 있다
    assert not re.search(r'\.rp-id[^{]*\{[^}]*(display:none|visibility:hidden)', css)


def test_replay_ring_and_name_stay_readable_on_small_map():
    """지도가 작게 그려져도 고리 반지름 5px, 이름 글자 10px 아래로 줄지 않는다. 클 때는 그대로다 (r1 M1, 작은 지도 창)."""
    got = run("""
out.big = replayMarkScale(1, 1.07);
out.mid = replayMarkScale(1.3, 0.56);
out.mini = replayMarkScale(3, 0.08);
out.unknown = replayMarkScale(1.5, 0);
const hit = {point: {t_ms: 43390000, x: 1, y: 2, yaw: 0}};
out.svg = replayMarkSvg({name: 'R1', color: 'var(--r1)'}, hit, P, false, 3, 0.08);
""")
    assert got['big'] == {'ring': 1, 'id': 1}
    assert got['mid']['ring'] == 1 and abs(got['mid']['id'] * 12 * 0.56 - 10) < 1e-6
    assert abs(got['mini']['ring'] * 14 * 0.08 - 5) < 1e-6
    assert abs(got['mini']['id'] * 12 * 0.08 - 10) < 1e-6
    assert got['unknown'] == {'ring': 1, 'id': 1.5}
    assert 'rx="62.5" ry="62.5"' in got['svg'] and 'scale(10.417)">R1</text>' in got['svg']


def test_ring_name_is_never_hidden_and_tags_avoid_it():
    """고리 이름은 고리 둘레의 빈 자리로만 옮기고 감추지 않는다. 이름표는 이름 자리를 피한다 (r1 M1)."""
    body = func('settleReplayTags')
    ids = body[body.index('ids.forEach((e)'):body.index('for (const g of tags)')]
    assert 'e.dataset.spots' in ids and 'rpIdPick(spots.length, grade)' in ids
    assert 'taken.push(rect(e))' in ids and 'hard.push(rect(e))' in ids
    # 모두 막혀도 위에 둔다
    assert 'if (at < 0) at = 0;' in ids and "e.setAttribute('transform', spots[at]);" in ids
    assert 'visibility' not in ids and 'hidden' not in ids
    # 감추는 것은 잇는 선뿐이다(이름 자신의 style은 건드리지 않는다)
    assert 'e.style' not in ids and "link.style.display = ln ? '' : 'none';" in ids
    # 이름표가 없는 작은 창에서도 이름 자리를 잡는다
    assert 'if (!ids.length && !tags.length) return;' in body


def test_ring_name_prefers_spot_nearest_to_its_own_ring():
    """다른 로봇의 고리가 더 가까운 자리는 뒤로 미룬다. 그런 자리밖에 없을 때만 고른다 (r2 M2)."""
    got = run("""
out.grades = [rpIdGrade(false, false, true), rpIdGrade(false, false, false),
  rpIdGrade(false, true, true), rpIdGrade(false, true, false),
  rpIdGrade(true, false, true), rpIdGrade(true, true, false)];
const choose = (g) => rpIdPick(g.length, (i) => g[i]);
out.first = choose([0, 0, 0]);
out.skipOther = choose([1, 1, 4, 0, 0]);     // 0·1은 비었지만 다른 고리가 더 가깝다
out.onlyOther = choose([4, 4, 1, 1]);        // 자기 고리 쪽 빈 자리가 없다
out.overLive = choose([4, 3, 2, 3]);         // 빈 자리가 없으면 실시간 이름표 상자 위(자기 고리 쪽)
out.freeBeatsOwn = choose([2, 1]);           // 겹치는 자기 쪽 자리보다 빈 자리(선으로 잇는다)
out.none = choose([4, 4]);                   // 놓을 수 없는 자리뿐
""")
    assert got['grades'] == [0, 1, 2, 3, 4, 4]
    del got['grades']
    assert got == {'first': 0, 'skipOther': 3, 'onlyOther': 2, 'overLive': 2,
                   'freeBeatsOwn': 1, 'none': -1}
    # 자기 고리 쪽: 다른 고리까지 거리의 0.75배 이하일 때만
    assert 'const RP_ID_OWN_RATIO = 0.75;' in PAGE


def test_detached_ring_name_is_linked_to_its_ring():
    """고리에서 떨어졌거나 다른 고리가 더 가까운 이름은 자기 고리와 선으로 잇는다 (r2 M2)."""
    got = run("""
out.need = [rpLinkNeeded(0, true), rpLinkNeeded(7, true), rpLinkNeeded(8, true),
  rpLinkNeeded(0, false)];
out.right = rpLinkLine(100, 50, 14, 8, 160, 50);
out.down = rpLinkLine(100, 50, 14, 8, 100, 90);
out.inside = rpLinkLine(100, 50, 14, 8, 105, 52);
const svg = replayMarkSvg({name: 'R2', color: 'var(--r2)'},
  {point: {t_ms: 43390000, x: 1, y: 2, yaw: 0}}, P, false, 2, 1);
out.order = [svg.indexOf('class="rp-ring"'), svg.indexOf('class="rp-link"'),
  svg.indexOf('class="rp-id"')];
out.link = svg.match(/<line class="rp-link"[^>]*>/)[0];
""")
    assert got['need'] == [False, False, True, True]
    assert got['right'] == [114, 50, 160, 50]          # 고리 테두리에서 이름 가운데까지
    assert got['down'] == [100, 58, 100, 90]
    assert got['inside'] is None
    a, b, c = got['order']
    assert 0 <= a < b < c                              # 선은 이름 글자 밑에 깔린다
    assert 'stroke:var(--r2)' in got['link'] and 'display:none' in got['link']
    body = func('settleReplayTags')
    assert ('rings.every((r) => r.el === ring || '
            'far(i, mine) <= RP_ID_OWN_RATIO * far(i, r.at))') in body
    assert 'rpLinkNeeded(at, own(at))' in body
    # 표식(이름 포함)은 모든 로봇의 길 위에 그린다
    draw = func('drawReplay')
    assert 'marks.push(replayMarkSvg(' in draw
    assert "$('map-replay').innerHTML = out.join('') + marks.join('');" in draw
    # 선은 표식들 밑으로 옮겨 다른 이름의 글자를 덮지 않는다
    assert 'under.appendChild(e.previousElementSibling)' in body
    assert "insertBefore(under, svg.querySelector('#map-replay > g.rp-mark'))" in body
    css = PAGE[:PAGE.index('</style>')]
    assert re.search(r'#map-replay \.rp-link \{[^}]*stroke-width:2\.5', css)


def test_replay_title_format():
    """되감기 중에는 「기록 보기 · 시각」을 조작 칸과 지도 위 두 곳에 적는다 (R4)."""
    body = func('replayShow')
    assert "$('rp-title').textContent = `기록 보기 · ${at}`" in body
    assert "$('replay-badge').innerHTML = `기록 보기 · ${esc(at)}<span class=\"rp-more\">" in body
    assert "$('replay-badge').hidden = !replay.open" in body


def test_live_paths_do_not_read_replay_state():
    """실시간 표시·요청·비상 정지는 되감기 상태를 읽지 않는다 (R4: 늦지 않고, 대상은 늘 실시간)."""
    for name in ('render', 'poll', 'renderTop', 'renderEstop', 'renderLeft', 'renderFleet',
                 'renderSteps', 'sendEstop', 'openDialog', 'send', 'applyStage'):
        body = func(name)
        assert not re.search(STATE_USE, body), name
    # 지도 그리기는 길의 범위와 이름표가 피할 상자만 받는다. 실시간 표식의 값·모양은 되감기와 무관하다
    body = func('renderMap')
    assert not re.search(STATE_USE, body)
    assert body.count('trackExtent(') == 1 and body.count('drawTrack()') == 1


def test_replay_clicks_are_handled_apart_from_requests():
    """되감기 단추는 #replay 안의 것만 따로 받는다. 요청·비상 정지 단추의 처리 코드는 그대로다 (R4·R8)."""
    assert "e.target.closest('#replay button')" in PAGE
    block = PAGE[PAGE.index('id="replay"'):PAGE.index('id="steps"')]
    assert 'data-ask' not in block and 'data-estop' not in block
    # 단추는 정적 요소다: 길이 늘어나도 innerHTML로 다시 만들지 않는다 (목록 항목만 예외)
    assert block.count('<button') == 10
    for name in ('renderTrailBar', 'replayShow'):
        assert '<button' not in func(name), name


# ---------------------------------------------------------------- R5 지난 임무
@needs_node
def test_mission_list_items():
    """목록 항목에 처음·끝 시각, 표본 수, 끊긴 구간 수, 「일부만 남음」, 짝 구분을 적는다 (R5)."""
    got = run("""
const entry = (o) => Object.assign({mission: 'M-1', pair: 'assigned',
  pair_label: '이 로봇에 배정된 임무', first_ms: 1000,
  last_ms: 61000, samples: 40, breaks: 2, invalid_samples: 0, partial: false,
    by_source: {odom: {samples: 30}, robot_status: {samples: 10}}}, o);
const items = replayItems({robots: {r1: [entry({}), entry({mission: null, pair: 'none',
  pair_label: '임무 없음', last_ms: 99000})],
  r2: [entry({mission: 'M-9', pair: 'unknown', pair_label: '임무는 있으나 로봇 짝 모름', partial: true,
    last_ms: 80000, invalid_samples: 4})]}},
  {r1: 'R1'});
out.order = items.map((e) => [e.name, e.mission]);
out.html = items.map((e, i) => replayItemHtml(e, i, 0, 'robot_status'));
out.empty = replayItems(null, {}).length + replayItems({robots: {}}, {}).length;
""")
    assert got['order'] == [['R1', None], ['r2', 'M-9'], ['R1', 'M-1']]      # 최근에 끝난 것부터
    none, unknown, assigned = got['html']
    assert '임무 없음' in none and 'data-replay-pick="0"' in none
    assert '00:00:01 ~ 00:01:01' in assigned and '표본 40(robot_status 10) · 끊긴 구간 2' in assigned
    assert '이 로봇에 배정된 임무' in assigned and '일부만 남음' not in assigned
    assert '<span class="unk">배정이 확인되지 않은 기록 (임무는 있으나 로봇 짝 모름)</span>' in unknown
    assert '<span class="part">일부만 남음</span>' in unknown and '위치 무효 4' in unknown
    assert got['empty'] == 0


def test_mission_pick_asks_for_every_robot_of_that_mission():
    """임무 ID가 있는 항목은 로봇을 지정하지 않고 조회해 그 ID가 적힌 로봇을 모두 받는다 (R5)."""
    body = func('replayLoad')
    assert ("trackGet('/api/track', {mission: pick.mission, source: src, "
            'max_points: TRACK_UI.maxPoints})') in body
    assert 'for (const r of resp.robots) robots[r.robot]' in body
    assert "pairs.includes('unknown')" in func('drawReplay')


# ---------------------------------------------------------------- R6 없는 것은 없다고
@needs_node
def test_notes_say_what_is_missing():
    """기록 없음, 보관 시간 밖, 파일 오류, 조회 실패, 줄여 받은 것을 각각 글로 알린다 (R6)."""
    got = run("""
const ctx = (o) => Object.assign({name: 'R1', src: 'odom', sinceMs: 1000, mode: 'memory',
  memoryMin: 30, keepDays: 7, hidden: {}, frame: 'map', today: 0}, o);
const text = (d, c) => trackNotes(d, ctx(c)).map((n) => [n.warn, n.name + ' ' + n.text]);
out.none = text(trackMerge(null, resp([]), null));
out.noneEarlier = text(trackMerge(null, resp([], {earliest_ms: 500}), null));
out.outside = text(trackMerge(null, resp([seg(5000, 2)], {earliest_ms: 5000}), null));
out.outsideFile = text(trackMerge(null, resp([seg(5000, 2)], {earliest_ms: 5000}), null),
  {mode: 'file'});
out.outsideStopped = text(trackMerge(null, resp([seg(5000, 2)], {earliest_ms: 5000}), null),
  {mode: 'stopped'});
out.inside = text(trackMerge(null, resp([seg(5000, 2)], {earliest_ms: 900}), null));
out.fileError = text(trackMerge(null, resp([seg(1000, 2)],
  {file_error: '읽기 실패: disk I/O error'}), null));
out.failed = text(Object.assign(trackMerge(null, resp([seg(1000, 2)]), null),
  {error: 'HTTP 500'}));
out.failedEmpty = text(Object.assign(trackEmpty('odom', 0), {error: '응답 없음'}));
out.thin = text(trackMerge(null, resp([seg(1000, 2)], {total_points: 9000,
  returned_points: 2000, thinned: true}), null));
out.cut = text(trackMerge(null, resp([seg(1000, 2)], {truncated: true}), null));
out.bad = text(trackMerge(null, resp([seg(1000, 2)], {invalid: [{start_ms: 1, end_ms: 2,
  rows: 4}, {start_ms: 3, end_ms: 4, rows: 2}]}), null));
out.grouped = notesHtml([{warn: false, name: 'R1', text: 'x 없음'}, {warn: true, name: 'R2',
  text: '<y>'}, {warn: false, name: 'R2', text: 'x 없음'}]);
""")
    assert got['none'] == [[True, 'R1 이 구간에 odom 기록 없음(멈춰 있었다는 뜻이 아님) · 남은 기록이 없음']]
    assert got['noneEarlier'] == [
        [True, 'R1 이 구간에 odom 기록 없음(멈춰 있었다는 뜻이 아님) · 남은 기록은 00:00:00부터']]
    assert got['outside'] == [
        [False, 'R1 00:00:05 이전 기록 없음(받기 전이거나 메모리 보관 시간 30분 밖 · 파일 저장 꺼짐)']]
    assert got['outsideFile'] == [[False, 'R1 00:00:05 이전 기록 없음(받기 전이거나 보관 기간 7일·용량 한도로 지워짐)']]
    # 파일 저장이 실패해 멈춘 것을 「꺼짐」이라고 적지 않는다
    assert got['outsideStopped'] == [
        [False, 'R1 00:00:05 이전 기록 없음(받기 전이거나 메모리 보관 시간 30분 밖 · 파일 저장 멈춤)']]
    assert got['inside'] == []
    assert got['fileError'] == [[True, 'R1 기록 파일 오류 — 읽기 실패: disk I/O error']]
    assert got['failed'] == [[True, 'R1 기록 조회 실패(HTTP 500) — 00:00:01까지 받은 것만 보임']]
    assert got['failedEmpty'] == [[True, 'R1 기록 조회 실패(응답 없음)']]      # 「기록 없음」이라고 하지 않는다
    assert got['thin'] == [[False, 'R1 점 9000개 가운데 2000개만 받음(고르게 줄임)']]
    assert got['cut'] == [[True, 'R1 구간이 너무 많아 뒤쪽 구간은 받지 못함']]
    assert got['bad'] == [[True, 'R1 위치 무효 표본 6개는 길에 넣지 않음']]
    assert got['grouped'] == '<b>R2 &lt;y&gt;</b> · R1·R2 x 없음'


def test_storage_state_is_written_out():
    """파일 저장 꺼짐·저장 멈춤·서버가 기록을 알려 주지 않음을 줄에 적는다 (R6)."""
    body = func('renderTrailBar')
    assert '기록 파일 저장 멈춤' in body and 'tr.mode_label' in body
    # 되감기 중에는 보는 기록의 이름과 출처를 첫 줄 맨 앞에 적는다 (R2)
    assert 'parts.unshift(`${esc(replay.label)} · 출처' in body
    assert '이 관제 서버는 위치 기록을 알려 주지 않음' in body
    assert '길을 그리지 않음 (꺼짐)' in body
    body = func('drawReplay')
    assert '기록 목록 조회 실패' in body and '남은 기록 없음' in body
    assert "파일 저장 ${tr.mode === 'stopped' ? '멈춤' : '꺼짐'} — 메모리 보관 시간" in body


# ---------------------------------------------------------------- R8 배치·설정
@needs_node
def test_badge_spot_prefers_long_text_then_hides():
    """지도 칸 알림은 긴 글 자리부터 보고, 빈 자리가 없으면 다른 것을 가리지 않고 감춘다 (R8)."""
    got = run(r"""
eval(line('BADGE_SPOTS').replace(/^const /, 'var '));
eval(pick('badgeSpot').replace(/^function (\w+)/, 'var $1 = function'));
out.spots = BADGE_SPOTS;
out.first = badgeSpot(BADGE_SPOTS, () => true);
out.third = badgeSpot(BADGE_SPOTS, (c) => c === 'short bl' || c === 'short tr');
out.none = badgeSpot(BADGE_SPOTS, () => false);
""")
    assert got['spots'][0] == '' and got['spots'][-1] == 'none'
    assert got['first'] == ''
    assert got['third'] == 'short bl'
    assert got['none'] == 'none'
    # 감출 때도 자리를 차지하지 않게 visibility로 감추고, 과거 표시는 칸 테두리와 조작 칸에 남는다
    assert '.rp-badge.none { visibility:hidden; }' in PAGE
    assert '#pane-map.replaying::after' in PAGE


@needs_node
def test_replay_tag_takes_first_free_spot_or_hides():
    """되감기 이름표는 처음으로 빈 자리에 놓고, 빈 자리가 없으면 실시간 이름표를 가리지 않고 감춘다 (R4·R8)."""
    got = run(r"""
eval(pick('rpTagSpot').replace(/^function (\w+)/, 'var $1 = function'));
out.first = rpTagSpot(4, () => true);
out.third = rpTagSpot(4, (i) => i >= 2);
out.none = rpTagSpot(4, () => false);
""")
    assert got == {'first': 0, 'third': 2, 'none': -1}
    body = func('settleReplayTags')
    # 빈 자리: 지도 칸 안이고 실시간 이름표(#map-draw g.tag)·칸 알림·필터 줄과 겹치지 않는 자리
    assert '#map-draw g.tag' in body and 'pane.left' in body and 'pane.bottom' in body
    assert "g.style.visibility = shown ? '' : 'hidden'" in body


@needs_node
def test_replay_play_advances_by_speed_and_stops_at_end():
    """재생은 배속만큼 시각을 옮기고 끝에서 멈춘다. 차례는 그린 뒤에 다시 건다 (R3)."""
    got = run(r"""
eval(pick('replayPlay'));
let clock = 0; const jobs = [];
var performance = {now: () => clock};
var setTimeout = (f, ms) => { jobs.push(f); return jobs.length; };
var clearTimeout = () => {};
var shows = 0; var replayShow = () => { shows += 1; };
var replay = {open: true, t0: 1000, t1: 3000, t: 1000, speed: 8, playing: false, timer: null};
replayPlay(true);
clock = 100; jobs.shift()();
out.afterOne = replay.t; out.queued = jobs.length;
clock = 200; jobs.shift()();
clock = 300; jobs.shift()();
out.end = replay.t; out.playing = replay.playing; out.left = jobs.length; out.shows = shows;
replay.open = false; replayPlay(true); out.closed = replay.playing;
""")
    assert got['afterOne'] == 1800 and got['queued'] == 1       # 0.1초 × 8배
    assert got['end'] == 3000 and got['playing'] is False and got['left'] == 0
    assert got['shows'] == 3
    assert got['closed'] is False
    assert 'setInterval' not in func('replayPlay')


def test_replay_row_sits_outside_the_map_pane():
    """조작 칸은 지도 칸 밖(가운데 열, 영상·지도 아래)에 있고 지도 칸에는 과거 알림 글만 더한다 (겹침 주의)."""
    stage = PAGE.index('<section class="mapp stage" id="stage">')
    end = PAGE.index('</section>', stage)
    row = PAGE.index('id="replay"')
    assert end < row < PAGE.index('id="steps"')
    assert stage < PAGE.index('id="replay-badge"') < end
    assert PAGE.count('id="map-trail"') == 1 and PAGE.count('id="map-replay"') == 1
    # 길은 지도 그림 아래, 되감기 표식은 위에 그린다
    draw = PAGE.index('id="map-draw"')
    assert PAGE.index('id="map-trail"') < draw < PAGE.index('id="map-replay"')


def test_trail_settings_come_from_config():
    """조회 주기·그리는 구간·다시 받는 간격은 설정에서 오고 yaml에 잠정값으로 적혀 있다."""
    root = HTML.parents[1]
    yaml_text = (root / 'config' / 'console.yaml').read_text(encoding='utf-8')
    node = (root / 'robot_console' / 'console_node.py').read_text(encoding='utf-8')
    for key, name in (('ui_trail_interval', 'trail_interval_ms'),
                      ('ui_trail_window_min', 'trail_window_ms'),
                      ('ui_trail_refresh', 'trail_refresh_ms')):
        assert re.search(rf'^\s+{key}: [\d.]+', yaml_text, re.M), key
        assert f"'{name}'" in node and f"p('{key}'" in node and f'CONFIG.{name}' in PAGE
    assert "ui_config['trail_hold_ms']" in node and 'CONFIG.trail_hold_ms' in PAGE
