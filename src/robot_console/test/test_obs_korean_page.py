"""작업 16: B 관측 표·지도의 안전모 판정 한글 문구 (페이지 함수를 node로 시험)."""
import json
import pathlib
import re
import shutil
import subprocess

import pytest

HTML = pathlib.Path(__file__).resolve().parents[1] / 'web' / 'index.html'
pytestmark = pytest.mark.skipif(shutil.which('node') is None, reason='node 없음')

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
const table = src.match(/const HELMET_TEXT = [^;]+;/)[0];
eval(table + pick('helmetText') + pick('helmetColor'));
const vals = ['WORN', 'NOT_WORN', 'UNKNOWN', '3', 'worn', '', undefined, null, 'toString',
              '__proto__'];
console.log(JSON.stringify({
  text: vals.map(helmetText), color: vals.map(helmetColor),
}));
"""


def _run():
    r = subprocess.run(['node', '-e', JS, str(HTML)], capture_output=True, text=True, timeout=20)
    assert r.returncode == 0, r.stderr
    return json.loads(r.stdout)


def test_three_values_become_korean_and_unknown_values_stay_as_received():
    t = _run()['text']
    assert t[:3] == ['착용', '미착용', '알 수 없음']
    assert t[3:6] == ['3', 'worn', '']                       # 표에 없는 값은 그대로(추정 금지)
    assert t[6:8] == ['', '']                                # 값이 없으면 빈 칸
    assert t[8:] == ['toString', '__proto__']                # 객체 기본 속성 이름도 변환하지 않음


def test_colors_match_map():
    c = _run()['color']
    assert c[:3] == ['#16a34a', '#dc2626', '#9ca3af']
    assert set(c[3:]) == {'#9ca3af'}


def test_table_and_map_use_the_same_text_table_and_api_codes_untouched():
    html = HTML.read_text(encoding='utf-8')
    assert html.count('const HELMET_TEXT') == 1              # 문구표는 한 곳
    assert "HELMET_TEXT[st] || '알 수 없음'" in html           # 지도 표식도 같은 표
    assert 'helmetText(o.helmet_confirmed)' in html and 'helmetText(o.helmet)' in html
    # 화면 비교 코드는 영문 코드 그대로 (R4)
    assert "o.helmet_confirmed === 'NOT_WORN'" in html
    # 서버 값은 영문 코드 (R4)
    node = (HTML.parents[1] / 'robot_console' / 'console_node.py').read_text(encoding='utf-8')
    assert "PPE_NAMES = {PpeState.UNKNOWN: 'UNKNOWN', PpeState.WORN: 'WORN'" in node
    assert re.search(r"NOT_WORN': |PpeState.NOT_WORN: 'NOT_WORN'", node)


def test_big_approve_button_is_vertical_and_note_ellipsis():
    """작업 16 R9: 큰 승인 버튼은 세로 배치, 보조 글은 한 줄 말줄임, 전체는 title로."""
    html = HTML.read_text(encoding='utf-8')
    assert '.ops #robot-buttons > .ab { flex-direction:column;' in html
    assert ('.ops #robot-buttons > .ab > small { min-width:0; max-width:100%; overflow:hidden; '
            'text-overflow:ellipsis; }') in html
    assert '.ops #robot-buttons > .ab > span { flex:none; max-width:100%; }' in html
    assert '<small title="${esc(String(note)' in html
