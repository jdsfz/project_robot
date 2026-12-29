"""
같은 자리 로봇의 지도 이름표와 로봇 카드 줄바꿈 시험 (작업 30 R3·R4).

화면 함수는 index.html에서 꺼내 node로 돌린다 (test_obs_display와 같은 방식). ROS는 쓰지 않는다.
이름표가 실제로 읽히는지는 캡처로 확인한다 (notes). 여기서는 겹침 계산과 화면 구성만 본다.
"""
import json
import pathlib
import re
import shutil
import subprocess

import pytest

HTML = pathlib.Path(__file__).resolve().parents[1] / 'web' / 'index.html'
needs_node = pytest.mark.skipif(shutil.which('node') is None, reason='node 없음')

JS = r"""
const src = require('fs').readFileSync(process.argv[1], 'utf8');
const cases = JSON.parse(process.argv[2]);
const pick = (name) => {
  const i = src.indexOf('function ' + name + '(');
  let d = 0, j = src.indexOf('{', i);
  for (let k = j; ; k++) {
    if (src[k] === '{') d++;
    if (src[k] === '}' && --d === 0) { j = k + 1; break; }
  }
  return src.slice(i, j);
};
const step = src.match(/const TAG_STEP = \d+;/)[0];
eval(step + ['tagWidth', 'tagsOverlap', 'robotTagLifts', 'robotTagGroups'].map(pick).join('')
     + ';globalThis.f = {tagWidth, robotTagLifts, robotTagGroups, TAG_STEP};');
const out = {step: f.TAG_STEP, width: f.tagWidth('R1', '0.00 m/s', '0.00,0.00 0°')};
for (const [k, boxes] of Object.entries(cases)) {
  out[k] = {lifts: f.robotTagLifts(boxes), groups: f.robotTagGroups(boxes)};
}
console.log(JSON.stringify(out));
"""

# 이름표 상자 (왼쪽 위 x·y, 폭). 폭 200은 「R1 0.00 m/s 0.00,0.00 0°」 이름표 어림 폭과 비슷하다
W = 200


def box(x, y, w=W):
    return {'x': x, 'y': y, 'w': w}


CASES = {
    'one': [box(100, 100)],
    'same': [box(100, 100), box(100, 100)],
    'near': [box(100, 100), box(130, 100)],          # 옆으로 조금 떨어졌지만 이름표가 겹친다
    'near_below': [box(100, 100), box(130, 110)],    # 한 칸 올려도(80) 아직 겹쳐 두 칸 올린다
    'apart_x': [box(100, 100), box(100 + W, 100)],   # 옆으로 딱 붙음: 겹치지 않음
    'apart_y': [box(100, 100), box(100, 130)],       # 한 칸(30) 아래: 겹치지 않음
    'three': [box(100, 100), box(100, 100), box(100, 100)],
    'pair_and_far': [box(100, 100), box(600, 400), box(110, 100)],
    'chain': [box(0, 100), box(150, 100), box(300, 100)],   # 0-1, 1-2만 겹침 (0-2는 안 겹침)
}


@pytest.fixture(scope='module')
def result():
    done = subprocess.run(['node', '-e', JS, str(HTML), json.dumps(CASES)],
                          capture_output=True, text=True, check=True)
    return json.loads(done.stdout)


@needs_node
def test_single_and_separated_robots_keep_their_tag_place(result):
    """로봇 1대와 이름표가 겹치지 않는 로봇들은 이름표를 올리지 않고 묶음도 없다 (전과 같은 화면)."""
    for key in ('one', 'apart_x', 'apart_y'):
        assert set(result[key]['lifts']) == {0}, key
        assert result[key]['groups'] == [], key


@needs_node
def test_same_place_robots_get_stacked_tags(result):
    """같은 자리의 두 로봇은 뒤의 이름표가 한 칸 위로 올라가 둘 다 보이고, 한 묶음으로 알려진다."""
    step = result['step']
    assert step >= 26                      # 이름표 높이 26보다 작으면 올려도 겹친다
    assert result['same'] == {'lifts': [0, step], 'groups': [[0, 1]]}
    assert result['near'] == {'lifts': [0, step], 'groups': [[0, 1]]}
    assert result['near_below'] == {'lifts': [0, 2 * step], 'groups': [[0, 1]]}


@needs_node
def test_three_robots_stack_without_overlap(result):
    """같은 자리의 세 로봇은 한 칸씩 차례로 올라간다."""
    step = result['step']
    assert result['three'] == {'lifts': [0, step, 2 * step], 'groups': [[0, 1, 2]]}


@needs_node
def test_only_overlapping_robots_are_grouped(result):
    """겹치는 로봇만 묶고 떨어진 로봇은 그대로 둔다. 건너 겹친 로봇은 한 묶음이다."""
    step = result['step']
    assert result['pair_and_far'] == {'lifts': [0, 0, step], 'groups': [[0, 2]]}
    assert result['chain']['groups'] == [[0, 1, 2]]
    # 0과 2는 서로 겹치지 않으므로 1만 올리면 된다
    assert result['chain']['lifts'] == [0, step, 0]


@needs_node
def test_tag_width_matches_drawn_tag(result):
    """겹침 계산의 폭이 tag()가 그리는 폭 식(이름 칸 + 글자 수)과 같다."""
    # 이름 칸 max(24, 2*8+10)=26, 글자 (8 + 12 + 1) * 7.6 = 159.6, 여백 10 + 8
    assert result['width'] == pytest.approx(26 + 10 + 159.6 + 8)


def test_map_draws_robot_tags_with_lift_and_lists_same_place_robots():
    """지도 그리기가 올린 양을 이름표에 넘기고, 작은 창용 「겹쳐 보임」 목록 요소를 채운다."""
    src = HTML.read_text(encoding='utf-8')
    assert 'id="map-near"' in src
    assert re.search(r'robotTagLifts\(robotTags\)', src)
    assert re.search(r"\$\('map-near'\)\.innerHTML = .*robotTagGroups\(robotTags\)", src)
    assert re.search(r'out\.push\(tag\(v\.x, v\.y, [^)]*lifts\[i\]\)\)', src)
    assert '겹쳐 보임' in src   # 작업 32 R7: 「같은 자리」에서 바꿈
    # 표식 위치는 받은 값 그대로: 올린 양은 이름표 쪽에만 쓴다
    assert not re.search(r'(v\.x|v\.y)\s*[-+]\s*lift', src)


def test_same_place_list_is_shown_only_in_small_map():
    """「겹쳐 보임」 목록은 지도 글자가 읽히지 않는 작은 창에서만 보인다 (크게 본 지도는 쌓인 이름표)."""
    src = HTML.read_text(encoding='utf-8')
    assert re.search(r'^\s*\.map-near \{ display:none; \}', src, re.M)
    assert re.search(r'\.stage \.pane\.mini \.map-near \{ display:flex;', src)


def test_robot_card_text_does_not_break_inside_a_word():
    """로봇 카드 문구는 낱말 사이에서만 줄이 바뀐다 (한글 낱말 중간 끊김 방지)."""
    src = HTML.read_text(encoding='utf-8')
    rule = re.search(r'\.rc \.sub \{([^}]*)\}', src).group(1)
    assert 'word-break:keep-all' in rule
    # 낱말 하나가 카드보다 길면 넘치지 않고 끊는다
    assert 'overflow-wrap:break-word' in rule
