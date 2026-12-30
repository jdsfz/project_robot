"""
다시 그리기 지킴 시험 (작업 46 R1~R5).

기대값 출처: _workspace/46_instruction_redraw_clicks.md의 요구 표.
화면 코드(index.html)에서 지킴 함수들을 꺼내 node에서 아주 작은 가짜 DOM에 설치해 돌린다. 가짜 DOM은
innerHTML·textContent·insertAdjacentHTML을 실제로 몇 번 썼는지 센다. 실제 브라우저에서 마우스·키보드로
누르는 동작(누른 채 영역이 바뀌는 경우의 click, 글자 선택, 설명 풍선)은 여기서 시험할 수 없어
_workspace/repro/46_keep.sh, 46_focus.sh, 46_perf.sh 측정으로 확인한다 (notes).
"""
import json
import pathlib
import shutil
import subprocess

import pytest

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
// ---- 가짜 DOM ----
const count = {html: 0, text: 0, insert: 0, focus: 0};
const VOID = ['BR', 'IMG', 'INPUT'];
class N {
  constructor() { this.parentNode = null; this.childNodes = []; }
  get firstChild() { return this.childNodes[0] || null; }
  get parentElement() {
    return this.parentNode && this.parentNode.nodeType === 1 ? this.parentNode : null;
  }
  contains(o) { for (let p = o; p; p = p.parentNode) if (p === this) return true; return false; }
  get isConnected() { return doc.root.contains(this); }
  get textContent() {
    return this.nodeType === 3 ? this.data : this.childNodes.map((c) => c.textContent).join('');
  }
  set textContent(v) {
    count.text += 1;
    if (this.nodeType === 3) { this.data = String(v); return; }
    this.childNodes.forEach((c) => { c.parentNode = null; });
    this.childNodes = [];
    if (String(v) !== '') this.append(new T(String(v)));
  }
  append(c) { c.parentNode = this; this.childNodes.push(c); }
}
class T extends N { constructor(data) { super(); this.nodeType = 3; this.data = data; } }
class E extends N {
  constructor(tag) {
    super(); this.nodeType = 1; this.tagName = tag.toUpperCase(); this.attrs = new Map();
    this.namespaceURI = 'http://www.w3.org/1999/xhtml';
  }
  get id() { return this.attrs.get('id') || ''; }
  get disabled() { return this.attrs.has('disabled'); }
  get attributes() { return [...this.attrs].map(([name, value]) => ({name, value})); }
  get dataset() {
    const d = {};
    for (const [k, v] of this.attrs) {
      if (k.startsWith('data-')) d[k.slice(5).replace(/-(\w)/g, (m, c) => c.toUpperCase())] = v;
    }
    return d;
  }
  get classList() {
    return {contains: (c) => (this.attrs.get('class') || '').split(' ').includes(c)};
  }
  getAttribute(k) { return this.attrs.has(k) ? this.attrs.get(k) : null; }
  setAttribute(k, v) { this.attrs.set(k, String(v)); }
  all(out = []) {
    for (const c of this.childNodes) if (c.nodeType === 1) { out.push(c); c.all(out); }
    return out;
  }
  querySelectorAll() { return this.all(); }   // 선택자는 보지 않는다 (지킴이 이름으로 다시 거른다)
  byId(v) { return this.all().find((e) => e.id === v) || null; }
  focus() { count.focus += 1; doc.activeElement = this; }
  click() { doc.fire('click', {target: this, isTrusted: false}); }
  get innerHTML() { return this.childNodes.map(ser).join(''); }
  set innerHTML(v) {
    if (this.isConnected) count.html += 1;   // 화면에 붙은 요소에 쓴 것만 센다 (견주려고 만든 임시 요소 제외)
    this.childNodes.forEach((c) => { c.parentNode = null; });
    this.childNodes = [];
    parse(String(v), this);
    if (doc.activeElement && !doc.activeElement.isConnected) doc.activeElement = doc.root;
  }
  insertAdjacentHTML(where, v) { count.insert += 1; parse(String(v), this); }
}
const ser = (n) => (n.nodeType === 3 ? n.data
  : '<' + n.tagName.toLowerCase() + [...n.attrs].map(([k, v]) => ` ${k}="${v}"`).join('') + '>'
    + (VOID.includes(n.tagName) ? '' : n.innerHTML + '</' + n.tagName.toLowerCase() + '>'));
function parse(html, into) {
  let cur = into;
  for (const tok of html.match(/<\/?[a-zA-Z][^>]*>|[^<]+/g) || []) {
    if (tok.startsWith('</')) { cur = cur.parentNode; continue; }
    if (tok[0] !== '<') { cur.append(new T(tok)); continue; }
    const [, tag, rest] = tok.match(/^<([\w-]+)([^>]*)>$/);
    const e = new E(tag);
    for (const m of rest.matchAll(/([\w-]+)(?:="([^"]*)")?/g)) e.attrs.set(m[1], m[2] || '');
    cur.append(e);
    if (!VOID.includes(e.tagName)) cur = e;
  }
}
const listeners = {};
const doc = {
  root: new E('body'), activeElement: null, at: null,
  createElement: (tag) => new E(tag),
  addEventListener: (type, fn) => { (listeners[type] = listeners[type] || []).push(fn); },
  fire: (type, ev) => {     // 전파를 막으면 뒤의 듣개(화면의 click 처리)는 불리지 않는다
    ev.stopImmediatePropagation = () => { ev.stopped = true; };
    ev.preventDefault = () => {};
    for (const fn of listeners[type] || []) { if (!ev.stopped) fn(ev); }
  },
  elementFromPoint: () => doc.at,
  querySelectorAll: () => doc.root.all(),
};
doc.activeElement = doc.root;
// 화면 코드에서 지킴만 꺼내 가짜 DOM에 설치한다
const consts = ['redraw', 'CONTROL_TAGS', 'CONTROL_DATA', 'CONTROL_QUERY', 'PRESS_SLOP_PX']
  .map((n) => src.match(new RegExp('const ' + n + ' = [^;]+;'))[0]).join('');
const names = ['controlOf', 'controlKey', 'controlFind', 'textOnlyDiff', 'installRedrawGuard',
               'installClickKeep'];
eval(consts + names.map(pick).join('')
     + ';globalThis.g = {redraw, controlOf, controlKey, controlFind, installRedrawGuard,'
     + ' installClickKeep};');
g.installRedrawGuard(E.prototype, N.prototype, doc);
g.installClickKeep(doc);
const clicks = [];
doc.addEventListener('click', (e) => clicks.push(g.controlKey(g.controlOf(e.target))));
const tick = () => new Promise((r) => setTimeout(r, 5));
const area = (id) => {
  const e = new E('div'); e.attrs.set('id', id); doc.root.append(e); return e;
};
const snap = () => Object.assign({}, count);
const BTN = '<button data-ask="approve" data-robot="r1">출동 승인 요청</button>';
const out = {};

(async () => {
  // 1. 같은 내용은 다시 쓰지 않는다
  let a = area('a1');
  a.innerHTML = '<p>배터리 <b>80</b>%</p>' + BTN;
  let first = a.childNodes[1], c0 = snap();
  a.innerHTML = '<p>배터리 <b>80</b>%</p>' + BTN;
  a.innerHTML = '<p>배터리 <b>80</b>%</p>' + BTN;
  out.same = {writes: count.html - c0.html, kept: a.childNodes[1] === first};
  // 2. 글자만 바뀌면 그 글자만 고친다 (버튼·다른 요소는 그대로). title도 같다
  a.innerHTML = '<p title="수신 1.0초 전">배터리 <b>80</b>%</p>' + BTN;
  first = a.childNodes[1]; const para = a.childNodes[0]; c0 = snap();
  a.innerHTML = '<p title="수신 1.5초 전">배터리 <b>79</b>%</p>' + BTN;
  out.patch = {writes: count.html - c0.html, html: a.innerHTML,
               kept: a.childNodes[1] === first && a.childNodes[0] === para};
  // 3. data-* 가 바뀌면(버튼의 뜻이 달라짐) 통째로 바꾼다
  c0 = snap();
  a.innerHTML = '<p title="수신 1.5초 전">배터리 <b>79</b>%</p>'
    + '<button data-ask="approve" data-robot="r2">출동 승인 요청</button>';
  out.attr = {writes: count.html - c0.html, kept: a.childNodes[1] === first,
              robot: a.childNodes[1].dataset.robot};
  // 4. 요소 수가 바뀌면 통째로 바꾼다
  c0 = snap();
  a.innerHTML = '<p>항목 없음</p>';
  out.shape = {writes: count.html - c0.html, html: a.innerHTML};
  // 5. 안쪽을 따로 쓴 뒤 바깥에 같은 문자열을 쓰면 바깥을 다시 쓴다 (화면과 달라졌으므로)
  a = area('a5');
  a.innerHTML = '<div id="in5">처음</div><span>꼬리</span>';
  a.byId('in5').innerHTML = '<b>안쪽</b><i>바뀜</i>';
  c0 = snap();
  a.innerHTML = '<div id="in5">처음</div><span>꼬리</span>';
  out.nested = {writes: count.html - c0.html, html: a.innerHTML};
  // 6. textContent: 같으면 쓰지 않고, 글자 하나뿐이면 그 글자만 고친다. 빈 값으로도 바로 바뀐다
  a = area('a6');
  a.textContent = '09:00:01';
  const node = a.firstChild; c0 = snap();
  a.textContent = '09:00:01';
  const same = count.text - c0.text;
  a.textContent = '09:00:02';
  const kept = a.firstChild === node;
  const shown = a.textContent;
  a.textContent = '';
  out.text = {same, kept, shown, empty: a.childNodes.length};
  // 7. 본문을 쓴 뒤 덧붙이는 영역(임무 칸): 둘 다 같으면 그대로, 겹쳐 붙지 않는다
  a = area('a7');
  const put = (body, more) => {
    a.innerHTML = body;
    if (more != null) a.insertAdjacentHTML('beforeend', more);
  };
  put('<div class="h">임무</div>', '<div class="x">추가 1</div>');
  const head = a.childNodes[0]; c0 = snap();
  put('<div class="h">임무</div>', '<div class="x">추가 1</div>');
  await tick();
  const t = {same: {writes: count.html - c0.html, inserts: count.insert - c0.insert,
                    kept: a.childNodes[0] === head, html: a.innerHTML}};
  put('<div class="h">임무</div>', '<div class="x">추가 2</div><div class="x">추가 3</div>');
  await tick();
  t.tail = a.innerHTML;
  put('<div class="h">임무</div>', null);      // 이번에는 덧붙임이 없다
  const before = a.innerHTML;
  await tick();
  t.none = {before, after: a.innerHTML};
  put('<div class="h">임무 없음</div>', null);
  await tick();
  t.body = a.innerHTML;
  out.trip = t;
  // 8. 초점: 통째로 바뀌어도 같은 버튼이 남아 있으면 그 버튼에 다시 준다
  a = area('a8');
  a.innerHTML = '<p>대기</p>' + BTN;
  a.childNodes[1].focus(); c0 = snap();
  a.innerHTML = '<p>이동</p><p>새 줄</p>' + BTN;
  const f = {moved: doc.activeElement === a.childNodes[2], calls: count.focus - c0.focus};
  c0 = snap();
  a.innerHTML = '<p>이동</p><button data-ask="approve" data-robot="r1" disabled>출동</button>';
  f.disabled = {calls: count.focus - c0.focus, onBody: doc.activeElement === doc.root};
  a.innerHTML = '<p>대기</p>' + BTN;
  const other = area('a8b');
  other.innerHTML = BTN;
  other.childNodes[0].focus(); c0 = snap();
  a.innerHTML = '<p>이동</p><p>새 줄</p>' + BTN;
  f.outside = {calls: count.focus - c0.focus, stays: doc.activeElement === other.childNodes[0]};
  out.focus = f;
  // 9. 누르고 떼는 사이에 버튼이 바뀐 경우
  a.innerHTML = ''; other.innerHTML = '';   // 같은 이름의 버튼이 다른 영역에 남지 않게
  a = area('a9');
  const cardBox = area('a9b');
  cardBox.innerHTML = '<button id="card9" data-select="r2">R2</button>';
  const card = cardBox.childNodes[0];
  const press = async (beforeUp, button = 0) => {
    a.innerHTML = '<p>' + Math.random() + '</p><i></i>' + BTN;
    const b = a.childNodes[2];
    clicks.length = 0;
    doc.fire('pointerdown', {target: b, button, clientX: 10, clientY: 10});
    const r = beforeUp(b) || '';
    const far = r === 'moved' ? 40 : 0;
    doc.fire('pointerup', {target: doc.root, button, clientX: 10 + far, clientY: 10 + far});
    if (r === 'trusted') doc.fire('click', {target: doc.at, isTrusted: true});
    if (r === 'stray') doc.fire('click', {target: doc.root.byId('card9'), isTrusted: true});
    await tick();
    return clicks.slice();
  };
  const redrawWith = (btn) => () => { a.innerHTML = '<p>바뀜</p>' + btn; doc.at = a.childNodes[1]; };
  out.press = {
    same: await press(redrawWith(BTN)),
    inner: await press(() => {
      a.innerHTML = '<p>바뀜</p><button data-ask="approve" data-robot="r1"><span>출동</span></button>';
      doc.at = a.childNodes[1].childNodes[0];
    }),
    other: await press(redrawWith('<button data-ask="approve" data-robot="r2">출동</button>')),
    kind: await press(redrawWith('<button data-ask="cancel" data-robot="r1">출동</button>')),
    disabled: await press(
      redrawWith('<button data-ask="approve" data-robot="r1" disabled>x</button>')),
    gone: await press(() => { a.innerHTML = '<p>버튼 없음</p>'; doc.at = a.childNodes[0]; }),
    kept: await press((b) => { doc.at = b; }),
    trusted: await press(() => { redrawWith(BTN)(); return 'trusted'; }),
    right: await press(redrawWith(BTN), 2),
    // 버튼은 그대로인데 자리가 밀려 뗀 자리에 다른 것이 있다 (card9는 밀려 온 다른 칸)
    shifted: await press(() => { doc.at = card; }),
    stray: await press(() => { doc.at = card; return 'stray'; }),
    movedAway: await press(() => { doc.at = card; return 'moved'; }),
    shiftedOff: await press((b) => { b.setAttribute('disabled', ''); doc.at = card; }),
    shiftedNone: await press(() => { doc.at = null; }),
    // 새것으로 바뀌면서 자리도 밀렸다: 뗀 자리에는 다른 칸, 같은 이름의 버튼은 화면에 하나
    swapShift: await press(() => { a.innerHTML = '<p>끊김</p><p>한 줄 더</p>' + BTN; doc.at = card; }),
    swapShiftMoved: await press(() => {
      a.innerHTML = '<p>끊김</p><p>한 줄 더</p>' + BTN; doc.at = card; return 'moved';
    }),
    swapShiftTwo: await press(() => { a.innerHTML = '<p>끊김</p>' + BTN + BTN; doc.at = card; }),
    swapShiftOff: await press(() => {
      a.innerHTML = '<p>끊김</p><button data-ask="approve" data-robot="r1" disabled>x</button>';
      doc.at = card;
    }),
  };
  // 10. Space: 누르고 떼는 사이에 버튼이 바뀌면 초점을 이은 새 버튼을 누른 것으로 친다. Enter는 그대로 둔다
  const key = async (k) => {
    a.innerHTML = '<p>' + Math.random() + '</p><i></i>' + BTN;
    a.childNodes[2].focus();
    clicks.length = 0;
    doc.fire('keydown', {target: a.childNodes[2], key: k});
    a.innerHTML = '<p>바뀜</p>' + BTN;
    doc.fire('keyup', {target: doc.activeElement, key: k});
    await tick();
    return clicks.slice();
  };
  out.keys = {space: await key(' '), enter: await key('Enter')};
  // 11. 누르고 있는 동안에도 바뀐 값은 바로 쓴다 (표시를 미루지 않는다)
  a = area('es-txt');
  const b11 = area('a11');
  b11.innerHTML = BTN;
  a.textContent = '비상 정지 꺼짐';
  doc.fire('pointerdown', {target: b11.childNodes[0], button: 0});
  a.textContent = '비상 정지 켜짐';
  b11.innerHTML = '<p class="bad">비상 정지 켜짐</p>' + BTN;
  out.held = {text: a.textContent, html: b11.innerHTML};
  doc.fire('pointercancel', {});
  // 12. 버튼 이름
  const mk = (html) => { const e = new E('div'); parse(html, e); return e; };
  const k1 = mk('<button data-robot="r1" data-ask="approve" data-html="x">가</button>')
    .childNodes[0];
  const k2 = mk('<div class="rc" data-select="r2"><span><b>R2</b></span></div>').childNodes[0];
  const k3 = mk('<button id="estop-all" data-estop="all">정지</button>').childNodes[0];
  const k4 = mk('<summary>시각 열 설명 보기</summary>').childNodes[0];
  const k5 = mk('<p>글자 <b>굵게</b></p>').childNodes[0];
  const k6 = mk('<div class="nd click" data-robot="r1"><span>항목</span></div>').childNodes[0];
  out.names = {
    k1: g.controlKey(k1), k3: g.controlKey(k3), k4: g.controlKey(k4), none: g.controlKey(null),
    of2: g.controlOf(k2.childNodes[0].childNodes[0]) === k2,
    of5: g.controlOf(k5.childNodes[1]), of6: g.controlOf(k6.childNodes[0]) === k6,
  };
  out.stats = {skips: g.redraw.skips > 0, patches: g.redraw.patches > 0};
  console.log(JSON.stringify(out));
})();
"""

APPROVE_R1 = 'BUTTON|ask=approve|robot=r1'


@pytest.fixture(scope='module')
def guard():
    """화면 코드의 지킴을 가짜 DOM에 설치해 돌린 결과."""
    if shutil.which('node') is None:
        pytest.skip('node 없음')
    done = subprocess.run(['node', '-e', JS, str(HTML)],
                          capture_output=True, text=True, timeout=30)
    assert done.returncode == 0, done.stderr
    return json.loads(done.stdout)


@needs_node
def test_same_content_is_not_rewritten(guard):
    """R1: 같은 내용을 다시 쓰면 DOM을 건드리지 않고 요소가 그대로 남는다."""
    assert guard['same'] == {'writes': 0, 'kept': True}
    assert guard['stats']['skips'] is True


@needs_node
def test_text_only_change_keeps_elements(guard):
    """R1·R2·R5: 글자와 title만 바뀌면 그 값만 고치고 버튼은 같은 요소로 남는다."""
    got = guard['patch']
    assert got['writes'] == 0 and got['kept'] is True
    assert '수신 1.5초 전' in got['html'] and '<b>79</b>' in got['html']
    assert '80' not in got['html'] and '1.0초' not in got['html']
    assert guard['stats']['patches'] is True


@needs_node
def test_attribute_or_shape_change_rewrites(guard):
    """R5: 버튼의 대상(data-*)이나 요소 짜임이 바뀌면 통째로 바로 바꾼다."""
    assert guard['attr'] == {'writes': 1, 'kept': False, 'robot': 'r2'}
    assert guard['shape'] == {'writes': 1, 'html': '<p>항목 없음</p>'}


@needs_node
def test_parent_rewritten_after_child_changed(guard):
    """R5: 안쪽을 따로 바꾼 뒤에는 바깥에 같은 문자열이 와도 다시 써서 화면이 값과 같아진다."""
    assert guard['nested'] == {'writes': 1, 'html': '<div id="in5">처음</div><span>꼬리</span>'}


@needs_node
def test_text_content_guard(guard):
    """R1·R4: 글자만 쓰는 곳도 같으면 쓰지 않고, 바뀌면 글자 노드를 그대로 두고 값만 고친다."""
    assert guard['text'] == {'same': 0, 'kept': True, 'shown': '09:00:02', 'empty': 0}


@needs_node
def test_appended_area_is_not_duplicated(guard):
    """R1·R5: 본문 뒤에 덧붙이는 임무 칸은 같으면 그대로 두고, 달라지면 겹치지 않게 다시 쓴다."""
    trip = guard['trip']
    head = '<div class="h">임무</div>'
    assert trip['same'] == {'writes': 0, 'inserts': 0, 'kept': True,
                            'html': head + '<div class="x">추가 1</div>'}
    assert trip['tail'] == head + '<div class="x">추가 2</div><div class="x">추가 3</div>'
    # 덧붙임이 사라지면 그 조회가 끝나기 전에 본문만 남는다
    assert trip['none']['after'] == head
    assert trip['body'] == '<div class="h">임무 없음</div>'


@needs_node
def test_focus_follows_same_button(guard):
    """R3: 영역이 통째로 바뀌어도 같은 종류·같은 로봇의 버튼이 남아 있으면 초점을 잇는다."""
    focus = guard['focus']
    assert focus['moved'] is True and focus['calls'] == 1
    # 눌 수 없게 된 버튼에는 주지 않는다. 다른 영역에 있던 초점은 건드리지 않는다
    assert focus['disabled'] == {'calls': 0, 'onBody': True}
    assert focus['outside'] == {'calls': 0, 'stays': True}


@needs_node
def test_click_survives_redraw_between_press_and_release(guard):
    """R2: 누르고 떼는 사이에 버튼이 새것으로 바뀌어도 같은 버튼이면 한 번 눌린다."""
    press = guard['press']
    assert press['same'] == [APPROVE_R1]
    assert press['inner'] == [APPROVE_R1]       # 뗀 자리가 버튼 안의 글자여도
    assert press['trusted'] == [APPROVE_R1]     # 브라우저가 낸 click이 있으면 두 번 누르지 않는다


@needs_node
def test_click_not_carried_to_a_different_button(guard):
    """R2·R5: 대상이 달라졌거나 눌 수 없게 된 버튼, 사라진 버튼은 누른 것으로 치지 않는다."""
    press = guard['press']
    assert press['other'] == []       # 다른 로봇
    assert press['kind'] == []        # 다른 요청
    assert press['disabled'] == []
    assert press['gone'] == []
    assert press['kept'] == []        # 버튼이 그대로면 브라우저가 처리한다 (지킴은 끼어들지 않음)
    assert press['right'] == []       # 오른쪽 단추


@needs_node
def test_click_survives_layout_shift_while_pressed(guard):
    """R2 (r1 M1): 누르는 동안 버튼 자리가 밀려도, 포인터를 움직이지 않았으면 누른 버튼이 한 번 눌린다."""
    press = guard['press']
    assert press['shifted'] == [APPROVE_R1]
    assert press['shiftedNone'] == [APPROVE_R1]     # 뗀 자리에 아무 요소가 없어도
    # 브라우저가 밀려 온 다른 칸에 낸 click은 버리고(그 칸이 눌리지 않음) 누른 버튼만 한 번
    assert press['stray'] == [APPROVE_R1]
    assert press['movedAway'] == []      # 포인터를 옮겨서 뗀 것은 취소
    assert press['shiftedOff'] == []     # 그 사이 눌 수 없게 된 버튼


@needs_node
def test_click_survives_redraw_with_shift(guard):
    """R2 (r1 M1): 버튼이 새것으로 바뀌면서 자리도 밀린 경우, 같은 버튼이 하나뿐이면 한 번 눌린다."""
    press = guard['press']
    assert press['swapShift'] == [APPROVE_R1]
    assert press['swapShiftMoved'] == []     # 포인터를 옮겨서 뗌
    assert press['swapShiftTwo'] == []       # 같은 이름이 둘이면 어느 것인지 알 수 없어 잇지 않는다
    assert press['swapShiftOff'] == []


@needs_node
def test_space_key_survives_redraw(guard):
    """R3: Space를 누르고 떼는 사이에 버튼이 바뀌어도 한 번 눌린다. Enter는 브라우저에 맡긴다."""
    assert guard['keys'] == {'space': [APPROVE_R1], 'enter': []}


@needs_node
def test_display_is_never_deferred_while_pressing(guard):
    """R5: 버튼을 누르고 있는 동안에도 바뀐 값(비상 정지 켜짐)은 그 자리에서 바로 보인다."""
    held = guard['held']
    assert held['text'] == '비상 정지 켜짐'
    assert held['html'].startswith('<p class="bad">비상 정지 켜짐</p>')


@needs_node
def test_control_names(guard):
    """R2·R3: 버튼 이름은 종류·로봇·임무(data-*)로 정하고 화면용 표지(data-html)는 뺀다."""
    names = guard['names']
    assert names['k1'] == APPROVE_R1
    assert names['k3'] == '#estop-all'
    assert names['k4'] == 'SUMMARY|시각 열 설명 보기'
    assert names['none'] == ''
    assert names['of2'] is True and names['of6'] is True
    assert names['of5'] is None       # 버튼이 아닌 글자


def test_guard_is_installed_on_the_page():
    """R1: 지킴은 화면 전체의 쓰기에 걸리고(호출부는 그대로), 표시를 미루는 코드는 없다."""
    page = HTML.read_text(encoding='utf-8')
    assert 'installRedrawGuard(Element.prototype, Node.prototype, document);' in page
    assert 'installClickKeep(document);' in page
    start = page.index('// ---- 다시 그리기 지킴 (작업 46) ----')
    block = page[start:page.index('installClickKeep(document);', start)]
    # 지킴 안의 시간 미루기는 뗀 직후 click을 잇는 setTimeout(…, 0) 하나뿐이다
    assert block.count('setTimeout(') == 1 and '}, 0);' in block
    assert 'setInterval' not in block and 'requestAnimationFrame' not in block
