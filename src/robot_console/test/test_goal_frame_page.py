"""작업 11: index.html의 목표(G) 프레임 판정·정지 확인 문구 함수를 node로 시험한다 (R1·R3·R5)."""
import json
import pathlib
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
const esc = (x) => String(x);
eval(pick('goalFrameShown') + pick('goalHiddenNote') + pick('goalText') + pick('closeStopHtml'));
const out = {
  show: [[{x: 0, y: 2.8, frame: 'odom'}, 'odom'], [{x: 0, y: 2.8, frame: 'map'}, 'odom'],
         [{x: 0, y: 2.8}, 'odom'], [{x: 0, y: 2.8, frame: 5}, 'odom'],
         [{x: 0, y: 2.8, frame: 'map'}, null],
         [null, 'odom']].map(([g, b]) => goalFrameShown(g, b)),
  text: [goalText({x: 0, y: 2.8, frame: 'map'}), goalText({x: 1, y: 2}),
         goalText(null)],
  stop: [true, false, null, undefined, 'maybe', 3].map(
    (c) => closeStopHtml({close_stop_checked: c})),
  note: [goalHiddenNote({frame: 'map'}, 'odom'), goalHiddenNote({frame: ''}, 'odom'),
         goalHiddenNote({}, 'odom'), goalHiddenNote({frame: 'map'}, null)],
  nostop: closeStopHtml({}),
};
console.log(JSON.stringify(out));
"""


def _run():
    r = subprocess.run(['node', '-e', JS, str(HTML)], capture_output=True, text=True, timeout=20)
    assert r.returncode == 0, r.stderr
    return json.loads(r.stdout)


def test_goal_drawn_only_when_frame_matches_base():
    assert _run()['show'] == [True, False, False, False, False, False]


def test_hidden_goal_keeps_original_coordinates_as_text():
    t = _run()['text']
    assert t[0] == 'map (0.00, 2.80)'
    assert t[1] == '프레임 없음 (1.00, 2.00)'
    assert t[2] == ''


def test_close_stop_checked_texts():
    s = _run()['stop']
    assert '임무 서버가 odom으로 정지 확인' in s[0] and '잠정' in s[0] and '로봇 정지 보고 아님' in s[0]
    assert '운영자 확인만으로 닫음' in s[1] and '임무 서버 정지 확인 없음' in s[1]
    assert s[2] == '' and s[3] == ''
    assert s[4] == 'maybe' and s[5] == '3'      # bool이 아니면 원래 값 그대로
    assert _run()['nostop'] == ''


def test_hidden_goal_note_texts():
    n = _run()['note']
    assert n[0] == '목표(G)는 프레임(map)이 달라 그리지 않음'
    assert n[1] == n[2] == '목표(G)는 프레임(없음)이 달라 그리지 않음'
    assert n[3] == '목표(G)는 지도 기준 프레임 수신 전이라 그리지 않음'
