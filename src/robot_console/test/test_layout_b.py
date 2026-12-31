"""
오른쪽 조작 칸·왼쪽 목록 배치 시험 (작업 54 묶음 B: B1~B4).

기대값 출처: _workspace/54_instruction_layout_fixes.md의 묶음 B 표와 _workspace/52_layout_audit.md의
지적 M5·M6·M8·M9·L2·L4. 실제 화면에서의 자리(칸 안에 들어가는지, 겹침, 가로 스크롤, 낱말 끊김)는 여기서
잴 수 없어 _workspace/repro/54b_run.sh 측정으로 확인한다 (notes). 여기서는 그 결과를 만든 규칙이 다시
빠지지 않는지와, 카드가 만드는 속성·키보드 누름·같은 버튼 이름을 화면 코드를 node에서 돌려 확인한다.
"""
import json
import pathlib
import re
import shutil
import subprocess

import pytest

HTML = pathlib.Path(__file__).resolve().parents[1] / 'web' / 'index.html'
PAGE = HTML.read_text(encoding='utf-8')
STYLE = PAGE[PAGE.index('<style>'):PAGE.index('</style>')]


def rule(selector):
    """<style>에서 선택자가 정확히 selector인 규칙들의 선언을 이어 붙여 준다 (@media 안의 것도 함께)."""
    pattern = r'(?:^|[;{}/])\s*' + re.escape(selector) + r'\s*\{([^}]*)\}'
    found = re.findall(pattern, STYLE, flags=re.M)
    assert found, f'규칙 없음: {selector}'
    return ' '.join(found)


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
// 한 줄짜리 const 선언을 꺼낸다. eval 안의 const는 밖에서 안 보이므로 var로 바꿔 돌린다
const line = (head) => {
  const i = src.indexOf(head);
  return 'var' + src.slice(i + 5, src.indexOf('\n', i));
};
const out = {};
// ---- 카드가 만드는 속성 ----
const esc = (v) => String(v).replace(/"/g, '&quot;');
const stagePill = () => '', badge = () => '', stageCells = () => '';
eval(line('const CONTROL_TAGS =')); eval(line('const CONTROL_DATA ='));
eval(line('const PRESS_CARD ='));
eval(pick('requestCard')); eval(pick('controlOf')); eval(pick('controlKey'));
// 카드가 부르는 기한 함수(작업 53)도 화면 코드에서 그대로 꺼낸다
eval(line('const DUE_BAR_SPAN =')); eval(line('const DUE_NEAR ='));
eval(pick('requestDue')); eval(pick('dueHtml'));
const req = (id, robot) => (
  {request_id: id, robot_id: robot, kind_label: '취소', stage_label: '완료'});
out.withRobot = requestCard({}, req('D-1', 'r1'));
out.noRobot = requestCard({}, req('D-2', null));
// 화면 요소 흉내: 여는 태그의 속성만 읽는다
const el = (html, parent = null) => {
  const open = html.slice(0, html.indexOf('>'));
  const attrs = {};
  for (const m of open.matchAll(/([\w-]+)="([^"]*)"/g)) attrs[m[1]] = m[2];
  const dataset = {};
  for (const [k, v] of Object.entries(attrs)) {
    const name = k.slice(5).replace(/-(\w)/g, (m, c) => c.toUpperCase());
    if (k.startsWith('data-')) dataset[name] = v;
  }
  return {nodeType: 1, tagName: 'DIV', id: '', dataset, textContent: '', parentElement: parent,
    classList: {contains: (c) => (attrs.class || '').split(' ').includes(c)},
    getAttribute: (k) => (k in attrs ? attrs[k] : null)};
};
const a = el(out.withRobot), b = el(requestCard({}, req('D-3', 'r1'))), c = el(out.noRobot);
const inner = {nodeType: 1, tagName: 'H3', dataset: {}, classList: {contains: () => false},
  getAttribute: () => null, parentElement: a};
const innerC = Object.assign({}, inner, {parentElement: c});
out.control = {inner: controlOf(inner) === a, noRobot: controlOf(innerC) === null,
  sameAgain: controlKey(a) === controlKey(el(requestCard({}, req('D-1', 'r1')))),
  otherRequest: controlKey(a) === controlKey(b), key: controlKey(a)};
// ---- 키보드 누름 ----
const handlers = {keydown: [], keyup: []};
const document = {
  addEventListener: (type, fn) => { if (handlers[type]) handlers[type].push(fn); }};
const redraw = {rescue: null};
const i0 = src.indexOf('const pressCard =');
eval(src.slice(i0, src.indexOf("document.addEventListener('click'", i0)));
const press = (type, key, card, more = {}) => {
  const t = {clicks: 0, matches: (s) => card && s === '.nd.click, .nd.hist',
    click() { this.clicks += 1; }};
  const e = Object.assign({key, target: t, repeat: false, prevented: false,
    preventDefault() { this.prevented = true; }}, more);
  handlers[type].forEach((fn) => fn(e));
  return [t.clicks, e.prevented];
};
out.keys = {
  enterDown: press('keydown', 'Enter', true), enterUp: press('keyup', 'Enter', true),
  spaceDown: press('keydown', ' ', true), spaceUp: press('keyup', ' ', true),
  enterRepeat: press('keydown', 'Enter', true, {repeat: true}),
  otherKey: press('keydown', 'a', true),
  innerEnter: press('keydown', 'Enter', false), innerSpaceUp: press('keyup', ' ', false),
};
redraw.rescue = 'DIV|req=D-1|robot=r1';
out.keys.spaceUpWhileRescue = press('keyup', ' ', true);
console.log(JSON.stringify(out));
"""


@pytest.fixture(scope='module')
def page():
    """화면 코드의 카드·지킴·키보드 처리 부분을 node에서 돌린 결과."""
    if shutil.which('node') is None:
        pytest.skip('node 없음')
    done = subprocess.run(['node', '-e', JS, str(HTML)],
                          capture_output=True, text=True, timeout=60)
    assert done.returncode == 0, done.stderr
    return json.loads(done.stdout)


def low_screen_rule(selector):
    """낮은 화면(@media (max-height:800px)) 묶음 안에서 선택자가 정확히 selector인 규칙의 선언을 준다."""
    # 같은 머리의 묶음이 여러 개일 수 있다(작업 53이 앞에 한 줄을 더했다). 모두 모아서 본다
    head = '@media (max-height:800px)'
    parts = STYLE.split(head)[1:]
    assert parts, '낮은 화면 묶음 없음'
    block = ' '.join(part.split('@media', 1)[0] for part in parts)
    pattern = r'(?:^|[;{}/])\s*' + re.escape(selector) + r'\s*\{([^}]*)\}'
    found = re.findall(pattern, block, flags=re.M)
    assert found, f'낮은 화면 규칙 없음: {selector}'
    return ' '.join(found)


OBS_JS = r"""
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
const M = {'&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;'};
const esc = (v) => String(v ?? '').replace(/[&<>"']/g, (c) => M[c]);
const hms = () => 'HMS', secs = (v) => String(v), ui = {s: null};
const HELMET_TEXT = {WORN: '착용', NOT_WORN: '미착용', UNKNOWN: '알 수 없음'};
eval(['helmetText', 'helmetColor', 'relayWhy', 'inputPill', 'obsVerdict', 'obsSourcePill',
      'obsGroupHtml'].map(pick).join(''));
const row = (id, why) => ({track_id: id, track_state: 'TRACKED', helmet_confirmed: 'UNKNOWN',
  helmet: 'UNKNOWN', confidence: 0.5, position_valid: false, position: [], helmet_reason: why});
const ob = (rows) => ({status: 'ok', label: 'x', age_s: 0.1, enabled: true, last_received: 1,
  value: {source_status: 'CAMERA_OK', camera_id: 'cam', frame_id: 'map', observations: rows}});
console.log(JSON.stringify({
  rows: obsGroupHtml('CCTV 쪽', ob([row(1, ''), row(2, 'ambiguous_association'),
                                    row(3, '<b>x</b>')]), true),
  none: obsGroupHtml('CCTV 쪽', ob([]), true),
}));
"""


@pytest.fixture(scope='module')
def obs_page():
    """화면 코드의 인식 결과 표(obsGroupHtml)를 node에서 돌린 결과."""
    if shutil.which('node') is None:
        pytest.skip('node 없음')
    done = subprocess.run(['node', '-e', OBS_JS, str(HTML)],
                          capture_output=True, text=True, timeout=60)
    assert done.returncode == 0, done.stderr
    return json.loads(done.stdout)


# ---- B1: 전체 자동 출동 줄, 임무 줄 ----
def test_auto_row_wraps_inside_the_box():
    """B1(M5): 자동 출동 줄은 한 줄에 못 들어가면 줄바꿈한다 (버튼이 칸 밖으로 나가지 않는다)."""
    decl = rule('.ops .arow')
    assert 'flex-wrap:wrap' in decl
    assert 'max-width:100%' in rule('.ops .arow .pill')


def test_auto_row_stays_on_one_line_on_low_screens():
    """B1 r1(M2): 낮은 화면에서는 자동 출동 줄이 상태 글 길이와 무관하게 한 줄이다 (요청 버튼이 안 움직인다)."""
    assert 'flex-wrap:nowrap' in low_screen_rule('.ops .arow')
    pill = low_screen_rule('.ops .arow .pill')
    for decl in ('white-space:nowrap', 'overflow:hidden', 'text-overflow:ellipsis'):
        assert decl in pill
    assert 'flex:0 1 auto' in pill
    # 줄어드는 것은 알약뿐이다. 제목과 버튼 묶음은 줄지 않아 버튼이 칸 밖으로 밀리지 않는다
    assert 'flex:none' in low_screen_rule('.ops .arow > b')
    assert 'flex:none' in low_screen_rule('.ops .arow .sw')


def test_auto_pill_carries_whole_text_in_title():
    """B1 r1(M2): 자동 출동 알약은 말줄임되어도 전체 글을 title로 볼 수 있다."""
    assert ('const autoPill = `<span class="pill ${autoCls}" title="${esc(autoText)}">'
            '${esc(autoText)}</span>`;') in PAGE
    # 상태 글 자체는 그대로다 (임무 서버 값·단절·제공 안 됨을 구분)
    for text in ('임무 서버 상태 제공 안 됨', '● 켜짐 (임무 서버 상태)', '꺼짐 (임무 서버 상태)',
                 '(단절, ${hms(ms.last_received)} 값)'):
        assert f"'{text}'" in PAGE or f'{text}`]' in PAGE


def test_auto_notes_sit_above_the_request_buttons():
    """B5: 자동 출동 안내 줄은 조작 칸 맨 위에 있다 (줄이 생겨도 그 아래 요청 버튼 자리가 안 바뀐다)."""
    start = PAGE.index('<div class="ops">')
    ops = PAGE[start:PAGE.index('</section>', start)]
    names = ('fleet-notes', 'robot-buttons', 'fleet-buttons')
    order = [ops.index(f'id="{name}"') for name in names]
    assert order == sorted(order)
    # 조작 칸의 첫 자식이다. 임무 줄(.ctx)과 「변경」 버튼도 그 아래라 움직이지 않는다
    assert ops.index('id="fleet-notes"') < ops.index('class="ctx"')
    assert 'display:none' in rule('.ops #fleet-notes:empty')


def test_auto_notes_are_not_written_under_the_auto_row():
    """B5: 네 가지 안내 줄은 모두 #fleet-notes에 쓰고 자동 출동 줄(#fleet-buttons) 아래에는 쓰지 않는다."""
    start = PAGE.index("$('fleet-buttons').innerHTML =")
    notes = PAGE.index("$('fleet-notes').innerHTML =", start)
    assert 'asub' not in PAGE[start:notes] and 'Note' not in PAGE[start:notes]
    written = PAGE[notes:PAGE.index('\n', notes)]
    for part in ('offNote', 'offReasonNote', 'holdNote', '요청 진행 중'):
        assert part in written
    # 안내 글은 줄이거나 숨기지 않는다 (말줄임·높이 제한 없음)
    strip = rule('.ops #fleet-notes')
    assert 'ellipsis' not in strip and 'max-height' not in strip and 'nowrap' not in strip


def test_note_under_auto_row_is_not_pulled_up():
    """B1(M5): 줄 아래 글(.asub)을 위로 당기지 않는다 (당기면 버튼과 겹친다)."""
    margin = re.search(r'margin-top:(-?[\d.]+)px', rule('.ops .asub'))
    assert margin and float(margin.group(1)) >= 0


def test_mission_line_carries_whole_text_in_title():
    """B1(L2): 말줄임되는 임무 줄은 전체 값을 title에 둔다. 같은 값이면 다시 쓰지 않는다."""
    assert 'text-overflow:ellipsis' in rule('.ops .ctx .v')
    body = PAGE[PAGE.index('function renderWho()'):PAGE.index('function renderButtons(')]
    assert "const whole = $('ctx-mission').textContent;" in body
    assert "if ($('ctx-mission').title !== whole) $('ctx-mission').title = whole;" in body


# ---- B2: 눌리는 카드 ----
def test_pressable_cards_carry_a_shape_mark_and_focus_ring():
    """B2(M6): 눌리는 카드는 화살표(모양)로 가르고 초점 테두리가 있다. 색만으로 가르지 않는다."""
    assert "content:'›'" in rule('.nd.click::after, .nd.hist::after')
    assert 'cursor:pointer' in rule('.nd.click, .nd.hist')
    focus = rule('.nd.click:focus-visible, .nd.hist:focus-visible')
    assert 'outline:2px solid var(--acc)' in focus
    # 안 눌리는 카드(.nd)에는 손가락 커서도 화살표도 없다
    assert 'cursor' not in rule('.nd') and '.nd::after' not in STYLE


def test_every_pressable_card_template_is_reachable_by_keyboard():
    """B2(M6): click·hist를 붙이는 카드 틀은 모두 tabindex·role을 함께 붙인다."""
    assert 'const PRESS_CARD = \' tabindex="0" role="button"\';' in PAGE
    script = PAGE[PAGE.index('</style>'):]
    lines = [ln for ln in script.splitlines()
             if re.search(r'class="nd[^"]*(\' click\'|\bhist\b|\bclick\b)', ln)
             or 'const press = ' in ln]
    assert len(lines) == 4, lines            # 요청 카드, 복구 잠금, 입력 끊김, 임무 이력
    for ln in lines:
        assert 'PRESS_CARD' in ln, ln
    # 로봇이 없으면 붙이지 않는다: 조건 없이 click을 붙이는 틀이 없다
    assert 'class="nd click"' not in script


def test_request_card_is_pressable_only_with_a_robot(page):
    """B2(M6): 로봇이 있는 요청 카드만 눌린다. 로봇 없는 카드는 손가락 커서(click)·tabindex·role이 없다."""
    with_robot = page['withRobot'][:page['withRobot'].index('>')]
    assert 'class="nd click"' in with_robot
    assert 'tabindex="0"' in with_robot and 'role="button"' in with_robot
    assert 'data-robot="r1"' in with_robot and 'data-req="D-1"' in with_robot
    no_robot = page['noRobot'][:page['noRobot'].index('>')]
    assert no_robot == '<div class="nd" data-robot=""'


def test_redraw_guard_knows_the_card_as_one_button(page):
    """B2(M6)·작업 46: 지킴이 카드 안 어디를 눌러도 그 카드를 버튼으로 알고, 다시 그린 같은 카드를 같은 이름으로 안다."""
    control = page['control']
    assert control['inner'] is True          # 카드 안 글자를 눌러도 카드가 눌리는 요소다
    assert control['noRobot'] is True        # 안 눌리는 카드는 눌리는 요소가 아니다
    assert control['sameAgain'] is True      # 같은 요청·같은 로봇 카드는 다시 그려도 같은 이름
    assert control['otherRequest'] is False  # 같은 로봇의 다른 요청 카드와 섞이지 않는다
    assert control['key'] == 'DIV|req=D-1|robot=r1'


def test_enter_and_space_press_the_card(page):
    """B2(M6): 카드에 초점이 있을 때 Enter는 누를 때, Space는 뗄 때 한 번 눌린다 (버튼과 같게)."""
    keys = page['keys']
    assert keys['enterDown'] == [1, True] and keys['enterUp'] == [0, False]
    assert keys['spaceDown'] == [0, True]    # 누를 때는 스크롤만 막는다
    assert keys['spaceUp'] == [1, False]


def test_card_keys_ignore_repeat_other_keys_and_inner_controls(page):
    """B2(M6): 키 반복·다른 키·카드 안 버튼에 초점이 있을 때는 카드를 누르지 않는다."""
    keys = page['keys']
    assert keys['enterRepeat'] == [0, False]
    assert keys['otherKey'] == [0, False]
    assert keys['innerEnter'] == [0, False] and keys['innerSpaceUp'] == [0, False]


def test_space_is_not_pressed_twice_when_guard_carries_it(page):
    """B2(M6)·작업 46: Space를 떼기 전에 카드가 바뀌어 지킴이 대신 누를 때는 여기서 또 누르지 않는다."""
    assert page['keys']['spaceUpWhileRescue'] == [0, False]


def test_card_click_still_needs_a_robot():
    """B2(M6): 누름 처리는 전과 같이 로봇이 있는 카드만 고른다."""
    assert "const card = e.target.closest('.nd.click');" in PAGE
    assert 'if (card && card.dataset.robot) selectRobot(card.dataset.robot);' in PAGE


# ---- B3: 탭 줄과 구분 줄 ----
def test_tab_row_and_filter_row_differ_by_shape():
    """B3(M8): 탭 줄은 밑줄 탭, 구분 줄은 알약 칸이다. 두 줄이 같은 규칙을 나눠 쓰지 않는다."""
    assert '.tabs button, .seg button' not in STYLE
    tab, seg = rule('.tabs button'), rule('.seg button')
    assert 'border:0' in tab and 'border-radius:0' in tab
    assert 'border-bottom:1px solid var(--line)' in rule('.tabs')
    assert 'border:1px solid var(--line)' in seg and 'border-radius:999px' in seg
    size = r'font-size:([\d.]+)px'
    assert re.search(size, tab).group(1) != re.search(size, seg).group(1)


def test_chosen_tab_and_filter_are_not_marked_by_color_alone():
    """B3(M8): 고른 탭은 굵은 글자와 밑줄, 고른 구분은 굵은 글자와 채움·테두리로 보인다."""
    tab_on, seg_on = rule('.tabs button.on'), rule('.seg button.on')
    assert 'font-weight:700' in tab_on and 'border-bottom-color:var(--acc)' in tab_on
    assert 'font-weight:600' in seg_on and 'background:var(--mute)' in seg_on
    assert 'border-color:var(--line-strong)' in seg_on


# ---- B4: 긴 값 줄바꿈, 인식 결과 표 ----
def test_long_keys_wrap_inside_the_card():
    """B4(M9): 띄어쓰기 없는 긴 값은 카드 폭에서 줄바꿈한다 (목록에 가로 스크롤이 생기지 않는다)."""
    assert 'overflow-wrap:anywhere' in rule('.nd h3')
    assert 'overflow-wrap:anywhere' in rule('.nd .why')


def test_observation_table_breaks_only_between_words():
    """B4(L4): 인식 결과 표는 낱말 단위로 줄바꿈하고 머리글은 한 줄이다."""
    cells = rule('table.obs th, table.obs td')
    assert 'word-break:keep-all' in cells and 'overflow-wrap:break-word' in cells
    assert 'white-space:nowrap' in rule('table.obs th')
    assert 'break-all' not in cells


def test_observation_reason_sits_on_its_own_row(obs_page):
    """B4 r1(M1): 사유 코드는 열이 아니라 관측 줄 아래 줄에 둔다 (긴 코드가 표를 목록 밖으로 밀지 않는다)."""
    html = obs_page['rows']
    assert '<th>사유</th>' not in html and html.count('<th>') == 4
    # 사유가 있는 관측만 아래 줄이 생긴다. 관측 줄 수는 그대로 3
    assert html.count('<tr class="obs-why">') == 2
    assert html.count('<tr><td') + html.count('<tr class="has-why"><td') == 3
    assert ('<tr class="obs-why"><td></td><td colspan="3" class="off-t">'
            '사유 ambiguous_association</td></tr>') in html
    # 받은 사유 글은 그대로 보이되 HTML로 해석되지 않는다
    assert '사유 &lt;b&gt;x&lt;/b&gt;' in html
    # 사유 줄은 길면 줄 안에서 끊는다. 관측 줄과 사이에 선을 두지 않는다
    assert 'overflow-wrap:anywhere' in rule('table.obs tr.obs-why td')
    assert 'border-bottom:0' in rule('table.obs tr.has-why td')


def test_empty_observation_row_spans_the_four_columns(obs_page):
    """B4 r1(M1): 관측이 없을 때의 안내 줄은 줄어든 열 수(4)에 맞춘다."""
    assert '<td colspan="4"' in obs_page['none'] and 'colspan="5"' not in obs_page['none']
