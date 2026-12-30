"""
화면 낮음 항목 정리 시험 (작업 35 R1~R5).

기대값 출처: _workspace/35_instruction_low_screen.md의 요구 표.
R1은 가짜 2판 중계(fake_relay_v2)로 수신기와 관제 노드를 돌린다. 화면 함수는 index.html에서 꺼내 node로
돌린다 (test_robot_tags와 같은 방식). 글자 크기·간격·줄바꿈이 실제 화면에서 맞는지는 캡처로 확인한다 (notes).
"""
import json
import pathlib
import re
import shutil
import subprocess

from fake_relay_v2 import FakeRelayV2
import pytest
from robot_console import telemetry_link as tl
from test_telemetry_v2 import jpeg, make_link, observations, odom, Recorder, Rig, wait_for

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
const ents = {'&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;'};
const esc = (v) => String(v ?? '').replace(/[&<>"']/g, (c) => ents[c]);
const consts = src.match(/const TAG_FONT = [^;]+;/)[0] + src.match(/const TAG_STEP = [^;]+;/)[0]
  + src.match(/const TAG_DROPS = [^;]+;/)[0];
const names = ['relayDropCounts', 'relayDroppedHtml', 'robotTagScale', 'tagPlaceIndex',
               'tagMiniShift', 'tagDropSteps', 'tagPlaceChoice'];
eval(consts + names.map(pick).join('')
     + ';globalThis.f = {relayDropCounts, relayDroppedHtml, robotTagScale, tagPlaceIndex,'
     + ' tagMiniShift, tagDropSteps, tagPlaceChoice, TAG_FONT, TAG_MIN_PX, TAG_MAX_SCALE};');
const a = JSON.parse(process.argv[2]);
const out = {
  consts: {font: f.TAG_FONT, min: f.TAG_MIN_PX, max: f.TAG_MAX_SCALE},
  links: a.links.map((L) => ({counts: f.relayDropCounts(L), html: f.relayDroppedHtml(L)})),
  scales: a.scales.map((p) => f.robotTagScale(p)),
  odd: [0, -1, NaN, Infinity, undefined, null].map((p) => f.robotTagScale(p)),
  places: a.places.map(([up, downs, blocks]) => f.tagPlaceIndex(up, downs, a.pane, blocks)),
  shifts: a.shifts.map(([t, mini]) => f.tagMiniShift(t, mini, a.pane)),
  drops: f.tagDropSteps(),
  choices: a.choices.map(([up, downs, ui, tags]) => f.tagPlaceChoice(up, downs, a.pane, ui, tags)),
};
console.log(JSON.stringify(out));
"""

OFF_IMAGE = 'CCTV 영상 꺼짐 (cctv_topic 빈 값)'
OFF_OBS = 'CCTV 관측 꺼짐 (cctv_observations_topic 빈 값)'
STRAY = '설정에 없는 로봇 r2'
OFF_PILL = '꺼 둔 입력은 받지 않음'

# 화면 함수에 넣을 /api/state의 input_link 모양
LINKS = [
    {'dropped': 261, 'dropped_by': {STRAY: 3, OFF_IMAGE: 129, OFF_OBS: 129},
     'not_accepted': 258, 'not_accepted_by': {OFF_IMAGE: 129, OFF_OBS: 129}},     # 섞임
    {'dropped': 40, 'dropped_by': {OFF_IMAGE: 20, OFF_OBS: 20},
     'not_accepted': 40, 'not_accepted_by': {OFF_IMAGE: 20, OFF_OBS: 20}},        # 꺼 둔 입력만
    {'dropped': 3, 'dropped_by': {STRAY: 3}, 'not_accepted': 0, 'not_accepted_by': {}},
    {'dropped': 5, 'dropped_by': {STRAY: 3, OFF_IMAGE: 2}},                       # 옛 서버: 새 키 없음
    {'dropped': 0, 'dropped_by': {}, 'not_accepted': 0, 'not_accepted_by': {}},
]


def box(left, top, right, bottom):
    return {'left': left, 'top': top, 'right': right, 'bottom': bottom}


# 1280×900 큰 지도에서 잰 자리 (notes): 지도 칸, 3D·평면 단추, 숫자 카드, 작은 카메라 창
PANE = box(324, 255, 886, 529)
BUTTONS = [box(605, 267, 642, 296), box(648, 267, 692, 296)]
CARDS = [box(463, 467, 874, 491)]
MINI = box(704, 267, 874, 371)
PLACES = [
    (box(572, 359, 696, 383), [box(572, 450, 696, 474)], BUTTONS + CARDS),      # 위가 비어 있음
    (box(558, 234, 696, 258), [box(558, 324, 696, 348)], BUTTONS + CARDS),      # 위가 칸 밖 → 아래
    (box(572, 276, 696, 300), [box(603, 422, 727, 446), box(603, 470, 727, 494)], BUTTONS + CARDS),
    (box(572, 276, 696, 300), [box(603, 470, 727, 494), box(603, 422, 727, 446)], BUTTONS + CARDS),
    (box(572, 276, 696, 300), [box(603, 470, 727, 494)], BUTTONS + CARDS),      # 위·아래 모두 막힘
    (box(572, 234, 696, 258), [box(572, 510, 696, 534)], []),                   # 아래가 칸 밖
    (box(572, 359, 696, 383), [box(572, 450, 696, 474)], [box(600, 350, 700, 390)]),  # 먼저 놓은 이름표
]
SHIFTS = [
    (box(572, 324, 711, 348), MINI),      # 작은 창에 15 px 걸림
    (box(558, 324, 696, 348), MINI),      # 창 왼쪽에 있음
    (box(720, 372, 860, 396), MINI),      # 창 바로 아래 4 px 안: 오른쪽 끝이 696이 되게 164
    (box(720, 376, 860, 400), MINI),      # 창 아래로 충분히 떨어짐
    (box(330, 300, 720, 324), MINI),      # 비키면 지도 칸 왼쪽 밖
    (box(572, 324, 711, 348), None),      # 작은 창 없음
]
# r1 M1 장면(1280×900, R2 (-1.5, -1.0)·R1 (-1.23, -0.83))에서 잰 자리: 먼저 아래에 놓인 R1 이름표,
# R2의 위 자리(한 칸 올림, 3D·평면 단추에 걸림), R2의 아래 후보 다섯(30 px 간격, 넷째는 숫자 카드에 걸림)
M1_R1 = box(558, 386, 696, 410)
M1_UP = box(558, 263, 696, 287)
M1_DOWNS = [box(558, top, 696, top + 24) for top in (380, 409.6, 440, 470, 500)]
CHOICES = [
    (M1_UP, M1_DOWNS, BUTTONS + CARDS, [M1_R1]),          # 셋째 후보가 비어 있음
    (M1_UP, M1_DOWNS[:2], BUTTONS + CARDS, [M1_R1]),      # 이름표만 막음 → 단추는 피함
    (M1_UP, M1_DOWNS[3:4], BUTTONS + CARDS, [M1_R1]),     # 아래가 카드에 막힘 → 위 그대로
    (box(572, 359, 696, 383), M1_DOWNS, BUTTONS + CARDS, []),   # 위가 비어 있음
    (box(572, 359, 696, 383), [box(572, 430, 696, 454)], BUTTONS + CARDS,
     [box(600, 350, 700, 390)]),                           # 먼저 놓은 이름표가 위를 막음
]
# 지도 좌표 1이 화면에서 몇 px인지 (notes의 실측: 1280에서 0.4586, 1920에서 0.8617)
SCALES = [0.4586, 0.8617, 0.92, 1.0, 2.0, 0.1]


@pytest.fixture(scope='module')
def page():
    arg = {'links': LINKS, 'scales': SCALES, 'places': PLACES, 'shifts': SHIFTS, 'pane': PANE,
           'choices': CHOICES}
    run = subprocess.run(['node', '-e', JS, str(HTML), json.dumps(arg)],
                         capture_output=True, text=True, timeout=30)
    assert run.returncode == 0, run.stderr
    return json.loads(run.stdout)


# ------------------------------------------------------------------ R1: 수신기 (ROS 없이)
class OffRecorder(Recorder):
    """본문이 off면 꺼 둔 입력으로, drop이면 버린 전문으로 답하는 시험용 처리기."""

    def handler(self, kind, payload, robot):
        if payload == b'off':
            raise tl.NotAccepted('시험이 꺼 둠')
        super().handler(kind, payload, robot)


def test_not_accepted_is_a_kind_of_dropped():
    """꺼 둔 입력은 버린 전문의 한 갈래다 (기존 dropped 셈이 그대로 포함한다)."""
    assert issubclass(tl.NotAccepted, tl.Dropped)
    assert tl.NotAccepted('사유').reason == '사유'


def test_link_counts_not_accepted_apart_and_keeps_last_error():
    """꺼 둔 입력의 전문은 따로 세고 마지막 오류를 바꾸지 않으며 로그는 사유마다 info 한 번이다."""
    relay, rec = FakeRelayV2(), OffRecorder()
    link = make_link(relay.port, rec)
    try:
        assert relay.wait_client()
        for _ in range(3):
            assert relay.send(7, b'off')
        assert wait_for(lambda: link.view()['not_accepted'] == 3)
        view = link.view()
        assert view['not_accepted_by'] == {'시험이 꺼 둠': 3}
        # 기존 키는 뜻 그대로: 꺼 둔 입력도 포함한 전체
        assert view['dropped'] == 3 and view['dropped_by'] == {'시험이 꺼 둠': 3}
        assert view['last_error'] is None
        assert view['format_errors'] == 0 and view['decode_errors'] == 0
        assert view['status'] == 'ok'

        assert relay.send(3, b'drop', 1)
        assert wait_for(lambda: link.view()['dropped'] == 4)
        error = link.view()['last_error']
        assert '시험이 버림' in error
        for _ in range(2):
            assert relay.send(8, b'off')
        assert wait_for(lambda: link.view()['not_accepted'] == 5)
        view = link.view()
        assert view['last_error'] == error                     # 꺼 둔 입력이 덮지 않는다
        assert view['dropped'] == 6
        assert view['dropped_by'] == {'시험이 꺼 둠': 5, '시험이 버림': 1}
        assert view['not_accepted_by'] == {'시험이 꺼 둠': 5}
    finally:
        link.close(2.0)
        relay.stop()
    off_logs = [(level, text) for level, text in rec.logs if '받지 않음' in text]
    assert len(off_logs) == 1 and off_logs[0][0] == 'info'
    assert '오류 아님' in off_logs[0][1]
    assert [level for level, text in rec.logs if '시험이 버림' in text] == ['warning']


def test_version_one_view_has_no_not_accepted_keys():
    """1판에는 버린 전문 셈 자체가 없으므로 새 키도 없다 (2판에만 더한다)."""
    link = tl.TelemetryLink('127.0.0.1', 1, lambda *a: None, version=1)
    view = link.view()
    assert 'not_accepted' not in view and 'dropped' not in view


# ------------------------------------------------------------------ R1: 관제 노드 (가짜 중계)
def test_cctv_packets_while_cctv_is_off_are_not_errors():
    """CCTV를 꺼 둔 관제가 종류 7·8을 받으면 따로 세고, 설정에 없는 로봇 전문만 오류성으로 남는다."""
    relay = FakeRelayV2(heartbeat_sec=0.1)
    rig = Rig(relay)
    try:
        assert rig.ready()
        for _ in range(4):
            assert relay.send(7, jpeg()) and relay.send(8, observations(1))
        assert wait_for(lambda: rig.state()['input_link']['not_accepted'] == 8)
        link = rig.state()['input_link']
        assert link['not_accepted_by'] == {OFF_IMAGE: 4, OFF_OBS: 4}
        assert link['dropped'] == 8 and link['dropped_by'] == {OFF_IMAGE: 4, OFF_OBS: 4}
        assert link['last_error'] is None
        assert link['status'] == 'ok'
        assert rig.state()['cctv']['enabled'] is False

        # 설정에 없는 로봇(r2)의 전문은 지금처럼 「버린 전문」이고 마지막 오류에 남는다
        assert relay.send(3, odom(1.0), 2)
        assert wait_for(lambda: rig.state()['input_link']['dropped'] == 9)
        link = rig.state()['input_link']
        assert link['not_accepted'] == 8
        assert link['dropped_by'][STRAY] == 1 and STRAY not in link['not_accepted_by']
        assert STRAY in link['last_error']

        # 그 뒤에 CCTV 전문이 더 와도 마지막 오류는 그대로다
        assert relay.send(7, jpeg()) and relay.send(8, observations(1))
        assert wait_for(lambda: rig.state()['input_link']['not_accepted'] == 10)
        link = rig.state()['input_link']
        assert STRAY in link['last_error'] and 'CCTV' not in link['last_error']
        assert link['dropped'] - link['not_accepted'] == 1       # 화면의 「버린 전문」 수

        status, _, body = rig.get('/api/state')
        served = json.loads(body)['input_link']
        assert status == 200 and served['not_accepted'] == 10
        assert served['not_accepted_by'] == {OFF_IMAGE: 5, OFF_OBS: 5}
    finally:
        rig.close()
        relay.stop()


def test_cctv_packets_are_accepted_when_cctv_is_on():
    """CCTV를 켠 관제는 종류 7·8을 받아들이고 어느 쪽으로도 세지 않는다."""
    relay = FakeRelayV2(heartbeat_sec=0.1)
    rig = Rig(relay, ['-p', 'cctv_topic:=/cctv/image_raw/compressed',
                      '-p', 'cctv_observations_topic:=/perception/cctv/observations'])
    try:
        assert rig.ready()
        assert relay.send(7, jpeg()) and relay.send(8, observations(1))
        assert wait_for(lambda: rig.state()['input_link']['packets']['cctv_observations'] == 1)
        assert wait_for(lambda: rig.state()['shared']['cctv_observations']['status'] == 'ok')
        link = rig.state()['input_link']
        assert link['dropped'] == 0 and link['not_accepted'] == 0
        assert link['not_accepted_by'] == {}
    finally:
        rig.close()
        relay.stop()


# ------------------------------------------------------------------ R1: 화면 문구
@needs_node
def test_dropped_pill_leaves_out_inputs_turned_off(page):
    """「버린 전문 N」은 꺼 둔 입력을 뺀 수이고, 꺼 둔 입력은 수 없이 따로 적는다."""
    mixed = page['links'][0]
    assert mixed['counts']['dropped'] == 3 and mixed['counts']['off'] == 258
    assert mixed['counts']['by'] == [[STRAY, 3]]
    assert '>버린 전문 3<' in mixed['html']
    assert f'>{OFF_PILL}<' in mixed['html']
    assert 'title="설정에 없는 로봇 r2 3"' in mixed['html']       # 버린 전문 쪽 사유에 CCTV가 없다
    assert f'{OFF_IMAGE} 129 · {OFF_OBS} 129' in mixed['html']
    assert '오류가 아닙니다' in mixed['html']
    assert 'p-bad' not in mixed['html']                           # 오류 색을 쓰지 않는다
    assert '258' not in re.sub(r'title="[^"]*"', '', mixed['html'])   # 알약 글자에는 수가 없다


@needs_node
def test_dropped_pill_is_absent_when_only_turned_off_inputs_came(page):
    """꺼 둔 입력의 전문만 왔으면 「버린 전문」 알약은 없다 (0을 적지 않는다)."""
    only_off = page['links'][1]
    assert only_off['counts']['dropped'] == 0
    assert '버린 전문 ' not in re.sub(r'title="[^"]*"', '', only_off['html'])
    assert f'>{OFF_PILL}<' in only_off['html']
    assert page['links'][4]['html'] == ''


@needs_node
def test_dropped_pill_is_unchanged_without_turned_off_inputs(page):
    """꺼 둔 입력이 없거나 서버가 새 키를 주지 않으면 「버린 전문」은 받은 수 그대로다."""
    plain, old = page['links'][2], page['links'][3]
    assert '>버린 전문 3<' in plain['html'] and OFF_PILL not in plain['html']
    assert '>버린 전문 5<' in old['html'] and OFF_PILL not in old['html']
    assert old['counts']['by'] == [[STRAY, 3], [OFF_IMAGE, 2]]


def test_page_text_has_no_part_letters_in_the_new_wording():
    """새 문구에 파트 이름(A·B·C·D)을 쓰지 않는다 (공통 규칙 6)."""
    src = HTML.read_text(encoding='utf-8')
    body = src[src.index('function relayDroppedHtml('):src.index('function relayLine(')]
    assert OFF_PILL in body
    assert not re.search(r'(?<![A-Za-z])[ABCD](?![A-Za-z])', body)


# ------------------------------------------------------------------ R2: 「겹쳐 보임」
def test_near_list_wording_is_overlapping_not_same_place():
    """지도의 묶음 문구는 「겹쳐 보임」이고 「같은 자리」는 화면 글자에 없다 (작업 32 R7에서 바뀐 것 확인)."""
    src = HTML.read_text(encoding='utf-8')
    assert src.count('<span>겹쳐 보임 ${') == 1
    shown = [ln for ln in src.splitlines()
             if '같은 자리' in ln and not ln.strip().startswith(('//', '/*'))]
    assert shown == []


# ------------------------------------------------------------------ R3: 큰 지도 이름표 크기
@needs_node
def test_robot_tag_scale_brings_text_to_the_minimum_size(page):
    """이름표 글자가 화면에서 최소 크기보다 작을 때만 그만큼 키우고, 충분히 크면 그대로 둔다."""
    font, low, top = page['consts']['font'], page['consts']['min'], page['consts']['max']
    assert 11 <= low <= 13          # 읽기 편한 크기: 화면의 다른 작은 글자(11~12.5 px)와 같은 정도
    for ppu, k in zip(SCALES, page['scales']):
        natural = font * ppu
        shown = natural * k
        if natural >= low:
            assert k == 1, ppu                                   # 1920 넓은 화면·확대된 지도: 그대로
        elif low / natural <= top:
            assert shown == pytest.approx(low), ppu              # 1280(0.4586), 1920(0.8617)
        else:
            assert k == top, ppu                                 # 지도가 아주 넓으면 상한에서 멈춘다
    assert page['scales'][0] == pytest.approx(2.006, abs=0.002)
    assert page['scales'][1] == pytest.approx(1.068, abs=0.002)
    assert page['scales'][3] == 1 and page['scales'][4] == 1
    assert page['scales'][5] == top


@needs_node
def test_robot_tag_scale_is_one_when_scale_is_unknown(page):
    """화면 배율을 모르면(0·음수·NaN·없음) 키우지 않는다."""
    assert page['odd'] == [1, 1, 1, 1, 1, 1]


@needs_node
def test_scaled_tag_goes_below_only_when_above_is_blocked(page):
    """위 자리가 칸 밖이거나 다른 상자와 겹칠 때만, 비어 있는 첫 아래 후보로 내린다."""
    assert page['places'] == [-1, 0, 0, 1, -1, -1, 0]


@needs_node
def test_scaled_tag_steps_left_of_the_mini_window(page):
    """작은 창에 걸리면 창 왼쪽 8 px까지 비키고, 걸리지 않거나 칸 밖으로 나가면 그대로다."""
    assert page['shifts'] == [15, 0, 164, 0, 0, 0]


@needs_node
def test_two_candidates_below_were_not_enough_for_close_robots(page):
    """가까운 두 로봇 장면(r1 M1)은 아래 두 칸이 먼저 놓인 이름표에 막혀 예전 후보로는 위로 돌아갔다."""
    run = subprocess.run(
        ['node', '-e', JS, str(HTML), json.dumps({
            'links': [], 'scales': [], 'shifts': [], 'choices': [], 'pane': PANE,
            'places': [(M1_UP, M1_DOWNS[:2], BUTTONS + CARDS + [M1_R1])]})],
        capture_output=True, text=True, timeout=30)
    assert run.returncode == 0, run.stderr
    assert json.loads(run.stdout)['places'] == [-1]
    assert page['drops'] == [0, 30, 60, 90, 120]


@needs_node
def test_tag_place_avoids_buttons_before_other_tags(page):
    """단추·카드와 이름표를 모두 피하는 자리가 먼저고, 없으면 이름표와 겹치더라도 단추·카드는 피한다."""
    assert page['choices'] == [2, 0, -1, -1, 0]


def test_robot_tag_place_uses_the_wider_search():
    """그리는 쪽이 늘린 아래 후보와 두 단계 고르기를 쓰고, 먼저 놓은 이름표를 따로 모은다."""
    src = HTML.read_text(encoding='utf-8')
    assert 'drops = tagDropSteps();' in src
    assert 'const i = tagPlaceChoice(up, downs, pane, blocks, placedTags);' in src
    assert 'placedTags.push(chosen);' in src
    assert 'blocks.push(chosen)' not in src


def test_only_robot_tags_on_the_big_map_are_scaled():
    """배율은 큰 지도의 로봇 이름표에만 쓰고 다른 꼬리표·작은 창에서는 1이다."""
    src = HTML.read_text(encoding='utf-8')
    assert re.search(r'const ctm = \$\(.pane-map.\)\.classList\.contains\(.big.\) && '
                     r'svg\.getScreenCTM \? svg\.getScreenCTM\(\) : null;\n'
                     r'\s*const rk = robotTagScale\(ctm \? ctm\.a : 0\);', src)
    assert src.count('tagK = rk;') == 1
    loop = src[src.index('tagK = rk;'):src.index('tagK = 1; tagPlace = null;')]
    assert 'for (const [i, v] of robots.entries())' in loop
    assert loop.count('out.push(tag(') == 1                      # 그 사이에 그리는 것은 로봇 이름표뿐
    # 배율은 안쪽 묶음에 둔다: 바깥 translate 하나만 읽는 avoidMiniWindow가 그대로 동작한다
    assert "(k === 1 ? '' : `<g transform=\"scale(${k.toFixed(3)})\">`)" in src
    # 겹침 계산은 이름표 자체 단위로 한다
    assert 'x: px / rk - 10, y: py / rk - 62' in src


# ------------------------------------------------------------------ R4: 요약 칸과 프레임 줄 사이
def test_summary_row_is_lifted_off_the_frame_line():
    """좁은 화면 큰 지도에서 요약 칸을 여백으로 올려 프레임 줄과 띄운다. 기존 자리 값은 그대로다."""
    src = HTML.read_text(encoding='utf-8')
    narrow = src[src.index('@media (max-width:1600px)'):]
    m = re.search(r'\.stage #pane-map\.big \.map-infos\.wide \{ margin-bottom:(\d+)px; \}', src)
    assert m and int(m.group(1)) >= 4
    assert m.group(0) in narrow                                  # 좁은 화면 규칙 안에 있다
    assert '.stage #pane-map.big .map-infos.wide { bottom:32px;' in src
    assert '.frame { top:auto; bottom:6px;' in src
    # 넓은 화면(1601 px 이상)에서는 요약 칸이 오른쪽 세로 줄이라 이 여백이 없다
    assert src.count('.map-infos.wide { margin-bottom') == 1


# ------------------------------------------------------------------ R5: 「위치 무효 (로봇)」 줄바꿈
def test_invalid_position_text_is_kept_on_one_line_in_cards():
    """로봇 카드에서 「위치 무효 (로봇)」은 띄어쓰기에서도 줄을 바꾸지 않는다."""
    src = HTML.read_text(encoding='utf-8')
    assert '<b class="bad-t keep">위치 무효 (로봇)</b>' in src
    assert src.count('위치 무효 (로봇)</b>') == 1
    assert re.search(r'\.rc \.sub \.keep \{ white-space:nowrap; \}', src)
