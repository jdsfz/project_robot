"""작업 47: 청록 강조의 밝은·어두운 두 테마 (색 토큰, 전환 단추, 대비, 색 계열 분리)."""
import colorsys
import json
import pathlib
import re
import shutil
import subprocess

import pytest

HTML = pathlib.Path(__file__).resolve().parents[1] / 'web' / 'index.html'
PAGE = HTML.read_text(encoding='utf-8')
STYLE = PAGE[PAGE.index('<style>'):PAGE.index('</style>')]
MAIN_SCRIPT = re.findall(r'<script>(.*?)</script>', PAGE, re.S)[-1]
THEME_SCRIPT = re.search(r'<script id="theme-js">(.*?)</script>', PAGE, re.S).group(1)
COLOR = re.compile(r'#[0-9a-fA-F]{3,8}\b|rgba?\([^)]*\)')
THEMES = ('light', 'dark')


def _block(head):
    """`head {`로 시작하는 첫 규칙의 본문을 돌려준다."""
    start = STYLE.index(head + ' {') + len(head) + 2
    return STYLE[start:STYLE.index('}', start)]


def _tokens(body):
    found = re.finditer(r'(--[\w-]+)\s*:\s*([^;]+);', body)
    return {m.group(1): m.group(2).strip() for m in found}


LIGHT = _tokens(_block(':root'))
DARK = {**LIGHT, **_tokens(_block('html[data-theme=dark]'))}
TOKENS = {'light': LIGHT, 'dark': DARK}


def _rgba(value):
    value = value.strip()
    if value.startswith('#'):
        h = value[1:]
        if len(h) == 3:
            h = ''.join(c * 2 for c in h)
        return tuple(int(h[i:i + 2], 16) for i in (0, 2, 4)) + (1.0,)
    parts = [p.strip() for p in value[value.index('(') + 1:value.rindex(')')].split(',')]
    return tuple(int(p) for p in parts[:3]) + (float(parts[3]) if len(parts) > 3 else 1.0,)


def _solid(theme, names):
    """토큰을 아래(뒤)에서 위(앞) 순서로 겹쳐 불투명한 색 하나로 만든다. 반투명 토큰은 아래 색과 섞는다."""
    out = (255, 255, 255)
    for name in names:
        r, g, b, a = _rgba(TOKENS[theme][name])
        out = tuple(a * c + (1 - a) * o for c, o in zip((r, g, b), out))
    return out


def _luminance(rgb):
    def lin(v):
        v /= 255
        return v / 12.92 if v <= 0.03928 else ((v + 0.055) / 1.055) ** 2.4
    r, g, b = (lin(v) for v in rgb)
    return 0.2126 * r + 0.7152 * g + 0.0722 * b


def contrast(theme, fg, bg):
    """WCAG 2 대비. bg는 토큰 이름 하나거나 아래에서 위로 겹친 이름 튜플이다."""
    stack = (bg,) if isinstance(bg, str) else tuple(bg)
    a, b = _luminance(_solid(theme, stack + (fg,))), _luminance(_solid(theme, stack))
    hi, lo = max(a, b), min(a, b)
    return (hi + 0.05) / (lo + 0.05)


def _hue(theme, name):
    r, g, b = (v / 255 for v in _solid(theme, (name,)))
    return colorsys.rgb_to_hls(r, g, b)[0] * 360


def _hue_gap(theme, a, b):
    d = abs(_hue(theme, a) - _hue(theme, b)) % 360
    return min(d, 360 - d)


# 글자 쌍 (지시서 R4: 본문·보조 글자·알약·버튼 글자 4.5:1 이상). (글자 토큰, 바탕 토큰 또는 겹친 바탕)
# 바탕이 반투명(-soft)이면 그 아래 칸 색(--card)과 섞어 계산한다.
ON_CARD = {'acc': '--acc-soft', 'ok': '--ok-soft', 'wait': '--wait-soft', 'unk': '--unk-soft',
           'bad': '--bad-soft', 'es': '--es-soft'}
ON_CARD = {k: ('--card', v) for k, v in ON_CARD.items()}
TEXT_PAIRS = [
    ('--ink', '--card'), ('--ink', '--bg'), ('--ink', '--mute'), ('--ink', '--sunk'),
    ('--sub', '--card'), ('--sub', '--bg'), ('--sub', '--mute'), ('--sub', '--mute2'),
    ('--sub', '--sunk'), ('--faint', '--card'), ('--faint', '--bg'), ('--faint', '--mute'),
    ('--acc-ink', ON_CARD['acc']), ('--acc-deep', ON_CARD['acc']), ('--on-acc', '--acc'),
    ('--on-pri', '--pri'), ('--on-acc-sub', '--acc'),
    ('--ok-ink', ON_CARD['ok']), ('--ok-ink', '--card'),
    ('--wait-ink', ON_CARD['wait']), ('--wait-ink', '--card'),
    ('--unk-ink', ON_CARD['unk']), ('--unk-ink', '--card'),
    ('--bad-ink', ON_CARD['bad']), ('--bad-ink', '--card'), ('--on-bad', '--bad'),
    ('--es', ON_CARD['es']), ('--es-ok', ON_CARD['es']), ('--es', '--es-btn'),
    ('--on-es', '--es-fill'), ('--ink', ON_CARD['es']), ('--sub', ON_CARD['es']),
    ('--on-rb', '--r1'), ('--on-rb', '--r2'), ('--on-rb', '--r-other'),
    ('--hatch-ink', '--hatch-a'), ('--hatch-ink', '--hatch-chip'), ('--hatch-ink', '--hatch-mock'),
    ('--ink', '--hatch-lost'), ('--sub', '--hatch-lost'),
    ('--mp-ink', '--mp-tag'), ('--mp-sub', '--mp-tag'),
    ('--mp-dim', '--mp-floor'), ('--mp-dim', '--mp-bg-b'),
    ('--on-badge', '--r1'), ('--on-badge', '--r2'), ('--on-badge', '--r-other'),
    ('--on-badge', '--bad'), ('--on-badge', '--ok-ink'),
    ('--on-badge', '--mp-goal-badge'), ('--on-badge', '--mp-unk-badge'),
    ('--stage-ink', '--stage-a'), ('--stage-ink', '--stage-b'),
    ('--stage-hi', ('--stage-a', '--stage-scrim')),
    ('--on-tag', ('--mp-bg-a', '--tagbg')),
    ('--sub', ('--mp-bg-a', '--glass')), ('--ink', ('--mp-bg-a', '--glass')),
]
# 기호·표식·굵은 테두리 (지시서 R4: 큰 글자·기호 3:1 이상)
SYMBOL_PAIRS = [
    ('--ok', '--card'), ('--wait', '--card'), ('--unk', '--card'), ('--bad', '--card'),
    ('--acc', '--card'), ('--acc', '--bg'), ('--es-edge', '--card'), ('--es-fill', '--card'),
    ('--r1', '--mp-bg-b'), ('--r2', '--mp-bg-b'), ('--r1', '--mp-floor'), ('--r2', '--mp-floor'),
    ('--mp-goal', '--mp-bg-b'), ('--mp-goal', '--mp-floor'),
    ('--ok-ink', '--mp-floor'), ('--bad', '--mp-floor'),
    ('--ok-ink', '--mp-bg-b'), ('--bad', '--mp-bg-b'),
]


def test_style_keeps_fixed_colors_only_in_the_two_token_blocks():
    """R1: <style>의 색 값은 토큰 두 묶음에만 있다 (속성 값을 토큰에 잇는 선택자는 빼고 본다)."""
    rest = STYLE.replace(_block(':root'), '').replace(_block('html[data-theme=dark]'), '')
    rest = re.sub(r'\[(?:fill|stroke|style\*)="[^"]*"\]', '', rest)
    assert COLOR.findall(rest) == []


def test_every_token_in_use_is_defined_and_dark_adds_no_new_name():
    """R1: 쓰는 토큰은 모두 밝은 테마(:root)에 값이 있고, 어두운 테마는 같은 이름만 바꾼다."""
    used = set(re.findall(r'var\((--[\w-]+)', PAGE))
    # --kpih, --frame-top은 화면 안에서 정하는 길이 값이다 (색 토큰이 아님)
    assert used - set(LIGHT) == {'--kpih', '--frame-top'}
    assert set(_tokens(_block('html[data-theme=dark]'))) - set(LIGHT) == set()
    assert not re.search(r'var\(--[\w-]+\s*,\s*#', STYLE)


def test_user_given_colors():
    """지시서 「사용자가 준 색」 표의 값을 그대로 쓴다."""
    light = [LIGHT[k].upper() for k in ('--bg', '--card', '--acc')]
    assert light == ['#F4F5F7', '#FFFFFF', '#0F766E']
    # 밝은 테마 상태색은 main(d582a35)의 값을 유지한다
    status = [LIGHT[k] for k in ('--ok', '--wait', '--unk', '--bad')]
    assert status == ['#16a34a', '#b7791f', '#c2560c', '#dc2626']
    names = ('--bg', '--card', '--line', '--sub', '--acc', '--ok', '--wait', '--bad')
    assert {k: DARK[k].upper() for k in names} == {
        '--bg': '#0B1120', '--card': '#111827', '--line': '#1F2937', '--sub': '#94A3B8',
        '--acc': '#2DD4BF', '--ok': '#22C55E', '--wait': '#FBBF24', '--bad': '#F43F5E'}


def test_no_orange_accent_left():
    """지시서 근거: 「확인 안 됨」 주황과 겹치던 강조 주황(#f25c1f)은 토큰에도 남지 않는다."""
    assert '#f25c1f' not in STYLE.lower() and 'rgba(242,92,31' not in STYLE.replace(' ', '')
    assert '--navy' not in PAGE


@pytest.mark.parametrize('theme', THEMES)
@pytest.mark.parametrize('pair', TEXT_PAIRS, ids=lambda p: f'{p[0]}/{p[1]}')
def test_text_contrast_is_at_least_4_5(theme, pair):
    """R4: 글자 대비 4.5:1 이상 (두 테마)."""
    assert contrast(theme, *pair) >= 4.5


@pytest.mark.parametrize('theme', THEMES)
@pytest.mark.parametrize('pair', SYMBOL_PAIRS, ids=lambda p: f'{p[0]}/{p[1]}')
def test_symbol_contrast_is_at_least_3(theme, pair):
    """R4: 기호·표식 대비 3:1 이상 (두 테마)."""
    assert contrast(theme, *pair) >= 3.0


def test_dark_theme_puts_dark_text_on_accent():
    """R4: 어두운 테마에서 강조색 위 글자는 어두운 색이다."""
    text, fill = _solid('dark', ('--on-acc',)), _solid('dark', ('--acc',))
    assert _luminance(text) < 0.05 < _luminance(fill)
    uses = r' \{[^}]*background:var\(--acc\); color:var\(--on-acc\)'
    for rule in ('.top .lg', '.cnt', '.st.now i'):
        assert re.search(re.escape(rule) + uses, STYLE), rule


@pytest.mark.parametrize('theme', THEMES)
def test_accent_status_and_robot_colors_are_different_hue_families(theme):
    """
    R3 (b)(c): 강조는 상태색과, 로봇 식별색은 강조·상태색·서로와 색상이 떨어져 있다.

    기준 각도(강조-상태 25도, 로봇색 35도)는 이 작업에서 정한 값이다 (지시서에는 수치가 없다).
    """
    status = ('--ok', '--wait', '--unk', '--bad')
    for s in status:
        assert _hue_gap(theme, '--acc', s) >= 25, s
    for r in ('--r1', '--r2'):
        for other in ('--acc',) + status + ('--es-fill',):
            assert _hue_gap(theme, r, other) >= 35, (r, other)
    assert _hue_gap(theme, '--r1', '--r2') >= 35
    # 그 밖의 로봇은 색상이 거의 없는 회색이다
    r, g, b = _solid(theme, ('--r-other',))
    assert max(r, g, b) - min(r, g, b) <= 40


def test_robot_colors_come_from_theme_tokens():
    """R3 (c): 로봇 식별색은 스크립트에 값으로 적지 않고 테마 토큰을 가리킨다."""
    assert "const ROBOT_COLORS = ['var(--r1)', 'var(--r2)'];" in MAIN_SCRIPT
    assert "const OTHER_COLOR = 'var(--r-other)';" in MAIN_SCRIPT


def test_current_step_and_selected_card_differ_from_status_pills_by_shape():
    """R3 (a): 현재 단계는 겹테두리, 선택한 카드는 굵은 테두리로 초록 알약과 색 말고도 구분된다."""
    assert '.st.now i { outline:2px solid var(--acc); outline-offset:1px; }' in STYLE
    assert re.search(r'\.st\.now \{[^}]*font-weight:600', STYLE)
    assert re.search(r'\.rc\.sel \{ border:2px solid var\(--acc\)', STYLE)
    assert re.search(r'\.rc \{[^}]*border:1px solid var\(--line\)', STYLE)


def test_every_color_written_by_the_script_is_tied_to_a_token():
    """
    R1: 스크립트가 지도·표에 속성으로 적는 색 값은 모두 <style>에서 토큰으로 이어진다.

    그리기 코드에 새 색 값을 더하면 이 시험이 실패한다. <style>의 「지도 그림」 묶음에 줄을 더한다.
    """
    literals = {m.lower() for m in COLOR.findall(MAIN_SCRIPT)}
    assert literals, '스크립트에서 색 값을 찾지 못했다 (정규식 확인)'
    tied = {m.lower() for m in re.findall(r'\[(?:fill|stroke|style\*)="([^"]*)"\]', STYLE)}
    assert literals - tied == set()


@pytest.mark.parametrize('theme', THEMES)
def test_three_hatches_differ_from_each_other_and_from_plain_cells(theme):
    """R5: 빗금 세 가지(위쪽 줄 칩, 모의 알약, 단절된 로봇 카드)는 서로, 일반 칸과 구분된다."""
    names = ('--hatch-chip', '--hatch-mock', '--hatch-lost')
    stripes = [_solid(theme, (k,)) for k in names]
    plain = _solid(theme, ('--card',))
    assert _solid(theme, ('--hatch-a',)) == plain            # 빗금의 한쪽 줄은 일반 칸 색
    # 다른 쪽 줄은 일반 칸과 밝기 차가 있다 (1.1:1 이상: 이 작업에서 정한 기준)
    for name in names:
        assert contrast(theme, name, '--card') >= 1.1, name
    # 세 줄 색은 서로 다르다 (어느 한 채널이 12 이상 차이)
    for i in range(3):
        for j in range(i + 1, 3):
            assert max(abs(a - b) for a, b in zip(stripes[i], stripes[j])) >= 12, (i, j)
    # 줄 간격도 서로 다르다: 6px · 5px · 8px
    for name, step in (('chip', 6), ('mock', 5), ('lost', 8)):
        rule = (f'repeating-linear-gradient(135deg,var(--hatch-a) 0 {step}px,'
                f'var(--hatch-{name}) {step}px {step * 2}px)')
        assert rule in STYLE, name


@pytest.mark.parametrize('theme', THEMES)
def test_estop_group_is_the_strongest_red(theme):
    """R5: 비상 정지 묶음의 채움 빨강은 채도가 높고 장애 빨강과 다른 값이며 흰 글자가 읽힌다."""
    assert contrast(theme, '--on-es', '--es-fill') >= 4.5
    assert contrast(theme, '--es-fill', '--card') >= 3.0
    r, g, b = (v / 255 for v in _solid(theme, ('--es-fill',)))
    assert colorsys.rgb_to_hls(r, g, b)[2] >= 0.75
    assert TOKENS[theme]['--es-fill'].lower() != TOKENS[theme]['--bad'].lower()
    assert re.search(r'#estop \{[^}]*border:2px solid var\(--es-edge\)', STYLE)


def test_theme_button_sits_in_the_top_row_and_touches_no_server_path():
    """R2: 전환 단추는 위쪽 줄에 있고, 테마 스크립트는 서버를 부르지 않는다."""
    top = PAGE[PAGE.index('<div class="top">'):PAGE.index('<div id="offline">')]
    assert 'id="theme-btn"' in top and 'type="button"' in top
    assert '<html lang="ko">' in PAGE                  # 속성 없음 = 밝은 테마(:root)
    for word in ('fetch', '/api/', 'XMLHttpRequest', 'cookie', 'prefers-color-scheme'):
        assert word not in THEME_SCRIPT, word
    assert 'prefers-color-scheme' not in STYLE          # 시스템 설정 자동 전환은 범위 밖
    assert '/api/state' not in THEME_SCRIPT


def test_action_buttons_are_teal_and_selection_marks_stay_neutral():
    """r2 (사용자 결정 12-30): 실행 버튼 셋은 강조색 채움, 필터·지도 층의 선택 표시는 무채색이다."""
    teal = r' \{[^}]*background:var\(--acc\); color:var\(--on-acc\)'
    for sel in (r'\.acts \.go', r'\.ops \.ab\.big', r'#dlg button\.dk'):
        assert re.search(sel + teal, STYLE), sel
    assert '.ops .ab.big small { color:var(--on-acc-sub); }' in STYLE
    neutral = '.filters button.on, .layer button.on { background:var(--pri); color:var(--on-pri);'
    assert neutral in STYLE
    for theme in ('light', 'dark'):
        # 버튼 위 글자와 보조 글자 모두 본문 기준(4.5:1)
        assert contrast(theme, '--on-acc', '--acc') >= 4.5
        assert contrast(theme, '--on-acc-sub', '--acc') >= 4.5
        # 비상 정지 채움은 청록 버튼과 다른 색 계열(빨강)로 남는다
        assert abs(_hue(theme, '--es-fill') - _hue(theme, '--acc')) > 150


def test_theme_button_does_not_push_the_rest_of_the_top_row():
    """R6: 좁은 화면에서 단추는 칩 묶음 칸 안에 얹혀(흐름 밖) 위쪽 줄의 다른 요소를 밀지 않는다."""
    top = PAGE[PAGE.index('<div class="top">'):PAGE.index('<div id="offline">')]
    box = top[top.index('<div class="topr">'):]
    assert box.index('id="mockchips"') < box.index('id="theme-btn"')
    narrow = STYLE[STYLE.index('@media (max-width:1500px) {\n    .topr'):]
    narrow = narrow[:narrow.index('\n  }')]
    assert '.topr #mockchips { width:calc(100% - 40px); margin-left:0; }' in narrow
    assert re.search(r'\.topr \.thm \{ position:absolute; right:0;[^}]*width:28px', narrow)


THEME_RUNNER = r"""
const src = process.argv[1], mode = process.argv[2];
const attrs = {};
const btn = {attrs: {}, textContent: '', title: '', handlers: {},
  setAttribute(k, v) { this.attrs[k] = v; },
  addEventListener(k, f) { this.handlers[k] = f; }};
const KEY = 'robot_console.theme';
const store = mode === 'dark' ? {[KEY]: 'dark'} : mode === 'junk' ? {[KEY]: 'blue'} : {};
const blocked = (list) => { if (list.includes(mode)) throw new Error('막힘'); };
const storage = {
  getItem(k) { blocked(['throw']); return k in store ? store[k] : null; },
  setItem(k, v) { blocked(['throw', 'readonly']); store[k] = String(v); },
};
const window = {};
const denied = {get() { throw new Error('SecurityError'); }};
if (mode === 'denied') Object.defineProperty(window, 'localStorage', denied);
else if (mode !== 'missing') window.localStorage = storage;
const document = {
  documentElement: {setAttribute(k, v) { attrs[k] = v; },
    getAttribute(k) { return attrs[k] ?? null; }},
  getElementById(i) { return i === 'theme-btn' ? btn : null; },
};
const snap = () => ({theme: attrs['data-theme'], text: btn.textContent, title: btn.title,
  pressed: btn.attrs['aria-pressed'], stored: store[KEY] ?? null});
const out = [];
new Function('window', 'document', src)(window, document);
out.push(snap());
btn.handlers.click(); out.push(snap());
btn.handlers.click(); out.push(snap());
console.log(JSON.stringify(out));
"""


def _theme(mode):
    r = subprocess.run(['node', '-e', THEME_RUNNER, THEME_SCRIPT, mode],
                       capture_output=True, text=True, timeout=20)
    assert r.returncode == 0, r.stderr
    return json.loads(r.stdout)


needs_node = pytest.mark.skipif(shutil.which('node') is None, reason='node 없음')


@needs_node
def test_default_theme_is_light_and_the_button_switches_and_remembers():
    """R2: 기억해 둔 값이 없으면 밝은 테마, 단추를 누르면 바뀌고 브라우저에 기억한다."""
    first, second, third = _theme('empty')
    keys = ('theme', 'text', 'pressed', 'stored')
    assert [first[k] for k in keys] == ['light', '◐ 어두운 테마', 'false', None]
    assert [second[k] for k in keys] == ['dark', '◑ 밝은 테마', 'true', 'dark']
    assert (third['theme'], third['stored']) == ('light', 'light')
    assert '밝은 테마로' in second['title'] and '어두운 테마로' in first['title']


@needs_node
def test_remembered_dark_theme_is_applied_on_load():
    """R2: 기억해 둔 테마가 어두운 테마면 처음부터 어두운 테마로 뜬다."""
    first, second, _ = _theme('dark')
    assert (first['theme'], first['pressed']) == ('dark', 'true')
    assert (second['theme'], second['stored']) == ('light', 'light')


@needs_node
def test_unknown_remembered_value_falls_back_to_light():
    """R2: 기억해 둔 값이 모르는 값이면 밝은 테마다 (추정하지 않는다)."""
    assert _theme('junk')[0]['theme'] == 'light'


@needs_node
@pytest.mark.parametrize('mode', ['throw', 'denied', 'missing', 'readonly'])
def test_page_still_works_when_storage_is_unusable(mode):
    """R2: 기억을 못 쓰는 환경(읽기·쓰기 예외, 접근 거부, 없음)에서도 기본으로 뜨고 단추가 듣는다."""
    first, second, third = _theme(mode)
    assert first['theme'] == 'light'
    assert (second['theme'], third['theme']) == ('dark', 'light')
    assert second['stored'] is None
