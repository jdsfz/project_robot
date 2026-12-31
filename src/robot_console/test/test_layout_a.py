"""
작업 54 묶음 A: 위쪽 줄·로봇 카드 줄·지도의 배치 규칙이 다시 깨지지 않는지 본다.

브라우저 없이 볼 수 있는 것(규칙이 있는지, 뒤에서 덮어쓰는 순서가 맞는지)만 본다.
실제 자리 수치는 `_workspace/54_implementer_notes_layout_a.md`의 측정에 있다.
"""
import pathlib
import re

HTML = pathlib.Path(__file__).resolve().parents[1] / 'web' / 'index.html'
PAGE = HTML.read_text(encoding='utf-8')
STYLE = PAGE[PAGE.index('<style>'):PAGE.index('</style>')]
START = STYLE.index('배치 고침 (작업 54 묶음 A)')
# 이 구역은 다음 구역(테마) 머리 주석 앞에서 끝난다
SECTION = STYLE[START:STYLE.index('── 테마 (작업 47)', START)]


def _inside(head):
    """이 구역 안에서 `head {`로 시작하는 묶음(@media·@container)의 안쪽만 돌려준다."""
    start = SECTION.index(head + ' {') + len(head) + 2
    return SECTION[start:SECTION.index('\n  }', start)]


LOW = _inside('@media (max-height:800px)')
NARROW = _inside('@media (max-width:1600px)')
LOW_STAGE = _inside('@container stage (max-height:420px)')
# 구역 안의 두 번째 낮은 창 묶음(가운데 칸 최소 높이)
LOW_STAGE_ROOM = SECTION[SECTION.rindex('@media (max-height:800px) {'):]
LOW_STAGE_ROOM = LOW_STAGE_ROOM[LOW_STAGE_ROOM.index('{') + 1:LOW_STAGE_ROOM.index('\n  }')]

HIDING = ('display:none', 'overflow:hidden', 'text-overflow:ellipsis', 'line-clamp',
          'visibility:hidden', 'max-height')


def _rules(css, selector):
    """`selector { … }` 규칙의 본문을 나온 순서대로 돌려준다 (쉼표로 묶인 선택자도 센다)."""
    out = []
    for m in re.finditer(r'(?:^|[;{}/])\s*([^{};/]+)\{([^}]*)\}', css, re.M):
        if selector in [part.strip() for part in m.group(1).split(',')]:
            out.append(m.group(2))
    return out


def test_section_comes_after_the_rules_it_overrides():
    """덮어쓰는 구역은 낮은 화면·좁은 화면 규칙보다 뒤에 있다 (같은 세기의 규칙은 뒤가 이긴다)."""
    for earlier in ('.top { height:46px; }',
                    '.fleet { grid-template-columns:repeat(auto-fit,minmax(210px,1fr)); }',
                    '.stage #pane-map.big .map-infos.wide { bottom:32px;',
                    '.stage #pane-map.big .frame { top:auto; bottom:6px;',
                    '.re button { flex:none;', '.rb { display:inline-grid;',
                    '.scan img.sub { inset:auto 10px 34px auto;'):
        assert STYLE.index(earlier) < START, earlier


def test_low_window_does_not_fix_the_top_row_height():
    """A1: 창 높이 800px 이하에서 위쪽 줄 높이를 고정하지 않는다 (고정하면 비상 정지 글이 잘린다)."""
    assert _rules(LOW, '.top')[-1].strip().startswith('height:auto;')
    # 이 구역 뒤에 위쪽 줄 높이를 다시 고정하는 규칙이 없다
    after = STYLE[START + len(SECTION):]
    assert not re.search(r'\.top \{[^}]*\bheight:\d', after)


def test_estop_text_reserves_five_lines_and_is_never_hidden():
    """A2: 비상 정지 글은 다섯 줄 자리를 잡고(끊김 때 글이 길어져도 높이가 같다), 숨기는 규칙은 없다."""
    wide = _rules(SECTION, '#estop .es-txt')
    assert 'min-height:calc(1.3em * 5)' in wide[0]
    low = _rules(LOW, '#estop .es-txt')[0]
    line = re.search(r'line-height:([\d.]+);', low).group(1)
    assert f'min-height:calc({line}em * 5)' in low       # 줄 간격을 줄여도 다섯 줄 자리
    for body in _rules(STYLE, '#estop .es-txt') + _rules(STYLE, '.es-txt'):
        assert not any(word in body for word in HIDING), body


def test_card_text_reserves_the_extra_line_of_the_lost_state():
    """A2: 로봇 카드 글은 단절 때 늘어나는 줄만큼 자리를 미리 잡는다 (넓은 화면 2줄, 좁은 화면 3줄)."""
    assert 'min-height:calc(1.45em * 2)' in _rules(SECTION, '.rc .sub')[0]
    assert 'min-height:calc(1.45em * 3)' in _rules(NARROW, '.rc .sub')[0]
    assert 'line-height:1.45' in _rules(STYLE, '.rc .sub')[0]   # 자리 계산의 줄 높이와 같은 값


def test_robot_stop_buttons_do_not_follow_the_text_height():
    """A2·A4: 로봇별 정지 버튼은 줄의 맨 위에 붙고, 좁으면 글보다 윗줄로 올라간다."""
    row = _rules(SECTION, '.re')[0]
    # 뒤집힌 줄바꿈에서는 flex-end가 위쪽이다: 한 줄일 때 버튼이 위에 붙고, 줄이 나뉘면 버튼 줄이 위다
    assert 'flex-wrap:wrap-reverse' in row and 'align-items:flex-end' in row
    assert 'min-width:0' in row
    group = _rules(SECTION, '.re .re-b')[0]
    assert 'display:flex' in group and 'min-width:0' in group and 'max-width:100%' in group
    button = _rules(STYLE, '.re button')[-1]
    assert 'white-space:normal' in button and 'min-width:0' in button and 'flex:0 1 auto' in button
    assert 'overflow:hidden' not in button and 'ellipsis' not in button   # 「정지」·「해제」를 자르지 않는다


def test_robot_stop_row_keeps_both_buttons_in_one_group():
    """A4: 정지·해제 버튼은 한 묶음 안에 있다 (좁은 칸에서 따로 흩어지지 않는다)."""
    start = PAGE.index('function robotEstopRow(')
    body = PAGE[start:PAGE.index('\n}', start)]
    assert re.search(r'<span class="re-b"><button type="button" class="re-on" data-estop=', body)
    assert re.search(r'class="re-off" data-estop=[^\n]*</button></span></div>`;', body)
    assert body.count('<button') == 2


def test_robot_column_cannot_grow_past_its_track():
    """A4: 로봇 칸(카드·정지 줄)은 내용이 길어도 자기 열 폭을 넘지 않는다."""
    assert 'grid-template-columns:minmax(0,1fr)' in _rules(SECTION, '.rcw')[0]
    assert 'min-width:0' in _rules(SECTION, '.rcw .rce')[0]
    card = _rules(SECTION, '.rc')[0]
    assert 'min-width:0' in card and 'fit-content(45%) minmax(0,1fr) auto' in card


def test_robot_badge_has_no_fixed_height():
    """A4: 로봇 이름표는 높이를 고정하지 않는다 (긴 이름이 두 줄이 되면 위아래가 잘렸다)."""
    last = _rules(STYLE, '.rb')[-1]
    assert 'height:auto' in last and 'min-height:19px' in last and 'overflow-wrap:anywhere' in last


def test_robot_card_name_line_has_full_text_in_title():
    """A4: 카드 이름 줄은 한 줄 말줄임이라 전체 글을 title로 볼 수 있다. 색 없이 상태 낱말이 들어간다."""
    assert 'text-overflow:ellipsis' in _rules(STYLE, '.rc .nm')[-1]
    assert ('<span class="nm" title="${esc(r.name)} · ${lost ? \'단절\' : never ? \'수신 전\' : '
            '\'입력 수신 중\'}">${esc(r.name)} · ${head}</span>') in PAGE


def test_three_robot_cards_fit_one_row_at_1280():
    """A5: 폭 1280에서 가운데 칸(564px, 창 높이 800 초과일 때 가장 좁다)에 카드 3장이 한 줄로 들어간다."""
    fleet = _rules(NARROW, '.fleet')[0]
    least = int(re.search(r'repeat\(auto-fit,minmax\((\d+)px,1fr\)\)', fleet).group(1))
    gap = int(re.search(r'gap:(\d+)px', _rules(STYLE, '.fleet')[0]).group(1))
    # 1280 − 바깥 여백 12×2 − 틀 테두리 1×2 − 본문 여백 10×2 − 왼쪽 290 − 오른쪽 360 − 칸 사이 10×2
    centre = 1280 - 24 - 2 - 20 - 290 - 360 - 20
    body = '.body { grid-template-columns:290px minmax(0,1fr) 360px; gap:10px; padding:10px; }'
    assert body in STYLE
    assert 3 * least + 2 * gap <= centre


def test_narrow_window_wraps_the_top_row_instead_of_widening_the_page():
    """A3: 위쪽 줄이 틀을 창보다 넓히지 않고 줄을 바꾼다 (오른쪽 조작 칸이 창 밖으로 나가지 않게)."""
    assert 'grid-template-columns:minmax(0,1fr)' in _rules(SECTION, '.shell')[0]
    assert 'flex-wrap:wrap' in _rules(SECTION, '.top')[0]
    # 칩 묶음은 200px부터 줄어들 수 있어 1280에서는 한 줄에 남고, 더 좁으면 아랫줄로 내려가 넓어진다
    assert 'flex:1 1 200px' in _rules(SECTION, '.topr')[0]


def test_big_map_summary_chips_stack_with_the_frame_line_and_take_no_clicks():
    """A6: 큰 지도(폭 1600 이하)의 요약 칩은 기준 줄과 차례로 쌓이고 누름을 받지 않는다."""
    pane = _rules(NARROW, '.stage #pane-map.big')[0]
    assert 'display:flex' in pane and 'flex-direction:column' in pane
    assert 'justify-content:flex-end' in pane
    chips = _rules(NARROW, '.stage #pane-map.big .map-infos.wide')[0]
    assert _rules(NARROW, '.stage #pane-map.big .map-infos')[0] == chips    # 넓은 요약도 같은 규칙
    for word in ('position:relative', 'bottom:auto', 'pointer-events:none', 'flex-wrap:wrap',
                 'max-width:calc(100% - max(30%, 170px) - 12px)'):
        assert word in chips, word
    # 둘 다 흐름 안(position:relative)이어야 서로 겹치지 않는다. 문서 순서대로 기준 줄이 위, 칩이 아래다
    assert PAGE.index('id="frame"') < PAGE.index('id="map-infos"')
    assert 'position:relative' in _rules(NARROW, '.stage #pane-map.big .frame')[0]
    buttons = _rules(NARROW, '.stage #pane-map.big .layer')[0]
    assert 'z-index:2' in buttons


def test_big_map_frame_line_wraps_instead_of_ellipsis():
    """A6: 큰 지도의 기준 줄은 말줄임 대신 줄을 바꾼다 (「위치 무효」 경고가 가려지지 않게)."""
    frame = _rules(NARROW, '.stage #pane-map.big .frame')[0]
    for word in ('white-space:normal', 'overflow:visible', 'text-overflow:clip'):
        assert word in frame, word


def test_summary_chips_do_not_look_like_buttons():
    """A6: 요약 칩은 테두리·그림자가 없다 (지도 필터 버튼은 테두리와 그림자가 있다)."""
    button = _rules(STYLE, '.filters button')[0]
    assert 'border:1px solid var(--line)' in button and 'box-shadow:' in button
    wide = _rules(SECTION, '.filters .info')[0]
    assert 'border-color:transparent' in wide and 'box-shadow:none' in wide
    narrow = _rules(NARROW, '.stage #pane-map.big .map-infos .info')[0]
    assert 'border:0' in narrow
    # 좁은 화면의 칩은 .filters 밖(#map-infos)이라 버튼 그림자 규칙을 받지 않는다
    shadowed = ''.join(m.group(0) for m in re.finditer(r'[^{}]*\{[^}]*box-shadow[^}]*\}', STYLE))
    assert '.map-infos' not in shadowed


def test_cctv_thumbnail_moves_beside_the_mini_pane_when_the_stage_is_low():
    """A7: 영상·지도 칸이 낮으면 CCTV 작은 화면을 작은 지도 창 왼쪽에 둔다 (오른쪽 아래면 서로 겹친다)."""
    # `.stage` 규칙이 이 구역에 여럿이라(최소 높이, 컨테이너) 모두 모아 본다
    stage = ' '.join(_rules(SECTION, '.stage'))
    assert 'container-type:size' in stage and 'container-name:stage' in stage
    rule = _rules(LOW_STAGE, '.stage #pane-cam.big .scan img.sub')[0]
    # 위에서 12px(작은 창과 같은 줄), 오른쪽은 작은 창 폭(30%·최소 170px) + 여백만큼 띄운다
    assert 'inset:12px calc(max(30%, 170px) + 22px) auto auto' in rule
    mini = _rules(STYLE, '.stage .pane.mini')[0]
    assert 'right:12px; top:12px; width:30%;' in mini and 'min-width:170px' in mini


def test_stage_keeps_room_for_the_map_and_the_centre_column_scrolls():
    """A6: 영상·지도 칸은 요약 줄 말고도 내용 높이를 남기고, 넘치면 가운데 칸에서 스크롤한다."""
    ctr = _rules(SECTION, '.ctr')[0]
    assert 'overflow-y:auto' in ctr
    # 칸의 최소 높이가 줄 정의(고정 170px)에 묶이지 않고 영상·지도 칸의 min-height를 따른다
    assert 'grid-template-rows:auto minmax(auto,1fr) auto auto' in ctr
    for css in (SECTION, LOW_STAGE_ROOM):
        assert 'calc(var(--kpih) + 104px)' in _rules(css, '.stage')[0]
        assert 'calc(var(--kpih) + 160px)' in _rules(css, '.stage:has(#pane-map.big)')[0]


def test_low_window_reserves_the_scrollbar_so_buttons_do_not_shift_sideways():
    """A2: 낮은 창에서는 스크롤 막대 자리를 늘 비워 끊김 때 버튼 x가 바뀌지 않는다."""
    ctr = _rules(LOW_STAGE_ROOM, '.ctr')[0]
    assert 'scrollbar-gutter:stable' in ctr
    # 막대 자리만큼 칸을 틈 쪽으로 넓혀 내용 폭은 그대로 둔다
    assert 'margin-right:-10px' in ctr
