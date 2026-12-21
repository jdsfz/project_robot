"""작업 13: 가운데 영역(카메라·지도 크게/작게 맞바꿈)의 페이지 로직을 node로 시험한다 (R2·R4·R7)."""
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
// 아주 작은 가짜 DOM: classList·속성만
const mk = (id) => {
  const cls = new Set(), attrs = {};
  return {id, attrs, classList: {
    toggle: (c, on) => (on ? cls.add(c) : cls.delete(c)), contains: (c) => cls.has(c),
    has: (c) => cls.has(c)},
    cls,
    setAttribute: (k, v) => { attrs[k] = String(v); },
    removeAttribute: (k) => { delete attrs[k]; },
    closest(sel) { return sel === '.stage .pane.mini' && cls.has('mini') ? this : null; }};
};
const els = {'pane-cam': mk('pane-cam'), 'pane-map': mk('pane-map')};
const $ = (id) => els[id];
const ui = {big: 'cam'};
eval(pick('swapBig') + pick('applyStage') + pick('stageActivate'));
const snap = () => ({big: ui.big, cam: [...els['pane-cam'].cls].sort(),
  map: [...els['pane-map'].cls].sort(),
  camAttrs: {...els['pane-cam'].attrs}, mapAttrs: {...els['pane-map'].attrs}});
const out = {};
applyStage(); out.start = snap();
out.clickBig = stageActivate(els['pane-cam']);      // 큰 쪽을 눌러도 바뀌지 않음
out.afterBigClick = ui.big;
out.clickMini = stageActivate(els['pane-map']);     // 작은 지도를 누름 → 지도가 큼
out.mapBig = snap();
out.clickMini2 = stageActivate(els['pane-cam']);    // 작은 카메라를 누름 → 원래대로
out.back = snap();
applyStage(); applyStage();                         // 폴링으로 다시 그려도 유지
out.again = snap();
console.log(JSON.stringify(out));
"""


def _run():
    r = subprocess.run(['node', '-e', JS, str(HTML)], capture_output=True, text=True, timeout=20)
    assert r.returncode == 0, r.stderr
    return json.loads(r.stdout)


def test_default_camera_big_map_mini_with_button_attrs():
    s = _run()['start']
    assert s['big'] == 'cam' and s['cam'] == ['big'] and s['map'] == ['mini']
    assert s['mapAttrs'] == {'role': 'button', 'tabindex': '0', 'aria-label': '지도 크게 보기'}
    assert s['camAttrs'] == {}                      # 큰 쪽은 버튼이 아님


def test_click_mini_swaps_and_click_again_restores():
    o = _run()
    assert o['clickBig'] is False and o['afterBigClick'] == 'cam'
    assert o['clickMini'] is True and o['mapBig']['big'] == 'map'
    assert o['mapBig']['map'] == ['big'] and o['mapBig']['cam'] == ['mini']
    assert o['mapBig']['camAttrs']['aria-label'] == '카메라 크게 보기'
    assert o['mapBig']['mapAttrs'] == {}
    assert o['clickMini2'] is True and o['back']['big'] == 'cam'
    assert o['again'] == o['back']                  # 다시 그려도 유지


def test_map_controls_hidden_only_when_map_is_mini_by_css():
    """R4: 필터·3D/평면은 작은 지도일 때만 CSS로 숨기고, 작은 카메라는 보조 줄을 숨긴다."""
    css = HTML.read_text(encoding='utf-8')
    assert '.stage .pane.mini .filters, .stage .pane.mini .layer { display:none; }' in css
    assert '#pane-map.big .layer' in css            # 큰 지도에서는 작은 카메라 옆으로 비킴


def test_single_camera_img_so_request_count_unchanged():
    """R7: 영상 img는 하나뿐이고 요청 코드는 한 곳이다."""
    html = HTML.read_text(encoding='utf-8')
    assert html.count('id="camera"') == 1
    assert html.count('/api/camera.jpg') == 1
