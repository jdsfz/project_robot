"""
인식 표시 일관성 시험 (작업 26): CCTV 쪽 미착용 수를 따로 보이고, 단절인 관측을 지금 값처럼 보이지 않는다.

화면 함수는 index.html에서 꺼내 node로 돌린다 (test_cctv_observations와 같은 방식). ROS는 쓰지 않는다.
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
const hms = (v) => 'HMS' + v;
eval(['obsVerdict', 'notWornCount', 'obsCountHtml', 'obsLostMark'].map(pick).join(''));
const out = {};
for (const [k, ob] of Object.entries(cases)) {
  const n = notWornCount(ob);
  out[k] = {n, count: obsCountHtml(ob, n), mark: obsLostMark(ob)};
}
console.log(JSON.stringify(out));
"""


def target(track, helmet, valid=True):
    return {'track_id': track, 'track_state': 'TRACKED', 'helmet': helmet,
            'helmet_confirmed': helmet, 'helmet_reason': '', 'confidence': 0.8,
            'position': [1.0, 2.0], 'position_valid': valid, 'zone_id': ''}


def item(targets, status='ok'):
    return {'status': status, 'label': 'x', 'age_s': 0.1, 'enabled': True, 'last_received': 7.0,
            'value': {'camera_id': 'c', 'frame_id': 'map', 'session_id': 's', 'stamp': 1.0,
                      'source_status': 'CAMERA_OK', 'observations': targets}}


def run(cases):
    done = subprocess.run(['node', '-e', JS, str(HTML), json.dumps(cases)],
                          capture_output=True, text=True, check=True)
    return json.loads(done.stdout)


# 지시서 「실제」 절의 발행 값: 탑재 41(미착용)·42(착용), CCTV 7(미착용)·41(착용)·8(미착용, 위치 무효)
ONBOARD = [target(41, 'NOT_WORN'), target(42, 'WORN')]
CCTV = [target(7, 'NOT_WORN'), target(41, 'WORN'), target(8, 'NOT_WORN', valid=False)]


@needs_node
def test_not_worn_count_uses_the_same_rule_for_both_sources():
    """미착용(확정) 수는 위치가 유효한 확정 미착용만 세고, 두 영상원에 같은 규칙을 쓴다 (R3)."""
    out = run({'onboard': item(ONBOARD), 'cctv': item(CCTV),
               'unknown': item([target(1, 'UNKNOWN'), target(2, 'WORN')]),
               'empty': item([])})
    assert out['onboard']['n'] == 1
    assert out['cctv']['n'] == 1                  # 8번은 위치 무효라 세지 않음 (탑재 쪽 기존 규칙)
    assert out['unknown']['n'] == 0 and out['empty']['n'] == 0


@needs_node
def test_normal_count_keeps_the_old_markup_and_has_no_lost_mark():
    """정상일 때는 전과 같은 굵은 수만 있고 단절 표시가 없다 (R4: 정상 모양은 그대로)."""
    out = run({'onboard': item(ONBOARD), 'zero': item([])})
    assert out['onboard']['count'] == '<b>1</b>' and out['onboard']['mark'] == ''
    assert out['zero']['count'] == '<b>0</b>' and out['zero']['mark'] == ''


@needs_node
def test_never_received_is_not_shown_as_zero_or_lost():
    """받은 적 없으면 0이나 단절이 아니라 「수신 전」이다 (R3, 수신 전 ≠ 단절)."""
    never = {'status': 'never', 'enabled': True, 'label': 'x'}
    out = run({'never': never})
    assert out['never']['n'] is None
    assert out['never']['count'] == '<b>수신 전</b>' and out['never']['mark'] == ''


@needs_node
def test_stale_count_is_dimmed_and_marked_lost_with_the_last_time():
    """단절이면 마지막 수를 흐리게 하고 옆에 「단절」과 마지막 수신 시각을 붙인다 (R4)."""
    out = run({'onboard': item(ONBOARD, status='stale'), 'cctv': item(CCTV)})
    lost = out['onboard']
    assert lost['n'] == 1                                        # 수는 마지막으로 받은 값 그대로
    assert lost['count'] == '<b class="old">1</b>'
    assert '>단절</em>' in lost['mark'] and 'bad-t' in lost['mark']
    assert '마지막으로 받은 값 (HMS7)' in lost['mark']
    assert out['cctv']['mark'] == '' and 'old' not in out['cctv']['count']   # 다른 영상원은 그대로


def info_line():
    """지도 위 줄(infoSpans)을 만드는 코드 조각."""
    page = HTML.read_text('utf-8')
    start = page.index('const infoSpans =')
    return page[start:page.index("$('filters').innerHTML", start)]


def test_map_line_shows_cctv_not_worn_separately_and_only_when_enabled():
    """CCTV 쪽 미착용 수는 켜져 있을 때만, 탑재 쪽 수와 더하지 않고 따로 보인다 (R3)."""
    line = info_line()
    assert ('▲ 미착용(확정) ${obsCountHtml(ob, notWorn)}'
            '${notWornExcludedHtml(ob)}${obsLostMark(ob)}') in line
    assert ('· 미착용(확정) ${obsCountHtml(cc, notWornCount(cc))}'
            '${notWornExcludedHtml(cc)}${obsLostMark(cc)}') in line
    assert '◆ CCTV 인식 대상 ${obsCountHtml(cc, ccObs.length)}' in line
    cctv_part = line[line.index('(ccOn ?'):]
    assert '◆ CCTV' in cctv_part and cctv_part.rstrip().endswith(": '');")   # 꺼져 있으면 표시 없음
    assert '▲ 미착용' not in cctv_part and 'notWorn)' not in cctv_part       # 탑재 쪽 수를 다시 쓰지 않음
    page = HTML.read_text('utf-8')
    assert 'const notWorn = notWornCount(ob);' in page
    assert not re.search(r'notWorn\s*\+|\+\s*notWorn', page)                  # 두 수를 더하지 않음


def test_onboard_targets_are_dimmed_like_cctv_targets_when_stale():
    """탑재 쪽 관측이 단절이면 지도 표식을 CCTV 쪽과 같은 방식(흐리게·점선 꼬리표)으로 그린다 (R4)."""
    page = HTML.read_text('utf-8')
    assert "const obStale = ob.status === 'stale';" in page
    assert '<g class="onboard-obs"${obStale ? \' opacity=".4"\' : \'\'}>' in page
    assert '<g class="cctv-obs"${ccStale ? \' opacity=".4"\' : \'\'}>' in page
    onboard = page[page.index('// 탑재 카메라 대상:'):page.index('class="onboard-obs"')]
    assert ', obStale));' in onboard and ', false));' not in onboard


def test_description_line_has_no_single_source_pill():
    """「인식 결과」 설명 줄은 한 영상원의 상태 알약을 싣지 않는다 (R5)."""
    page = HTML.read_text('utf-8')
    line = next(x for x in page.split('\n') if "'인식 결과 (공통 입력)" in x)
    assert 'inputPill' not in line and '.textContent =' in line
    assert '아래 영상원 묶음마다' in line
    # 상태는 묶음 머리글마다 그대로 있다 (꺼진 묶음은 알약 없이 「꺼짐」)
    assert "${ob && ob.enabled === false ? '' : inputPill(ob)}" in page


def test_narrow_map_summary_moves_up_only_when_cctv_results_are_on():
    """좁은 화면에서 CCTV 수가 붙은 요약은 프레임 줄과 겹치지 않게 한 줄 위에 두고, 꺼져 있으면 전과 같다."""
    page = HTML.read_text('utf-8')
    assert "$('map-infos').classList.toggle('wide', ccOn);" in page
    assert '.stage #pane-map.big .map-infos.wide { bottom:32px;' in page
    assert ('.stage #pane-map.big .map-infos { display:flex; position:absolute; right:12px; '
            'bottom:6px;') in page
