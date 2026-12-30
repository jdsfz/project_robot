"""
영상 입력 이상 표시 시험 (작업 34, 임무 쪽 협업요청 C-D4).

기대값 출처: _workspace/34_instruction_source_status.md의 R1~R7 완료 조건과
project_robot_interfaces/msg/TargetObservationArray.msg 13~22행 (source_status가 CAMERA_OK가 아니면
observations는 비어 있다. CAMERA_OK에서 비어 있으면 정상 영상의 대상 미검출이다).
정상 빈 화면은 0명, 영상 이상은 「판정 불가」, 수신 만료는 「단절」이고 지도 위 줄·인식 결과 목록·입력 연결 표가
같은 결론을 낸다. 화면 함수는 index.html에서 꺼내 node로 돌린다 (test_display_fixes와 같은 방식).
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
const M = {'&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;'};
const esc = (v) => String(v ?? '').replace(/[&<>"']/g, (c) => M[c]);
const hms = () => 'HMS';
const secs = (v) => v + 's';
const ui = {s: null};
const HELMET_TEXT = {WORN: '착용', NOT_WORN: '미착용', UNKNOWN: '알 수 없음'};
const INPUT_SHORT = {odom: '위치', robot_status: '상태', camera: '카메라', battery: '배터리',
                     stop_reason: '정지 사유'};
const els = {};
const $ = (id) => (els[id] = els[id] || {});
const relayLine = () => '', linkPill = () => '', mapPill = () => 'MAP', badge = (s, r) => r;
eval(['helmetText', 'helmetColor', 'relayWhy', 'inputPill', 'obsVerdict', 'obsSourcePill',
      'obsGroupHtml', 'notWornCount', 'notWornExcluded', 'notWornExcludedHtml', 'obsCountHtml',
      'obsLostMark', 'obsDrawable', 'targetsLayerCount', 'renderInputs'].map(pick).join(''));
// 지도 위 줄: 페이지의 infoSpans 식을 그대로 가져와, renderMap이 만드는 것과 같은 변수로 평가한다
const lineSrc = src.slice(src.indexOf('const infoSpans ='), src.indexOf("$('filters').innerHTML"));
const mapLine = (ob, cc) => {
  const ccOn = !!cc && cc.enabled !== false;
  const ccRecv = ccOn && cc.status !== 'never';
  const ccObs = ccRecv ? obsDrawable(cc) : [];
  const notWorn = notWornCount(ob);
  const lostRobots = 0;
  return eval(lineSrc + '; infoSpans');
};
const text = (h) => h.replace(/<[^>]*>/g, '').replace(/\s+/g, ' ').trim();
const part = (h, mark) => h.split('<span class="info"').map((x) => '<span class="info"' + x)
  .filter((x) => text(x).startsWith(mark))[0] || '';
const out = {};
for (const [k, ob] of Object.entries(cases)) {
  const off = {status: 'never', enabled: false, label: 'CCTV 인식 결과'};
  const onboard = mapLine(ob, off), cctv = mapLine({status: 'never', value: null}, ob);
  const shared = {observations: ob || {status: 'never', label: '인식 결과'},
                  cctv_observations: Object.assign({}, ob || {status: 'never'},
                                                   {label: 'CCTV 인식 결과'})};
  renderInputs({shared, robot_order: [], robots: {}});
  // 실제 상태에는 인식 결과 칸이 늘 있다: 입력이 없는 경우는 목록에 수신 전 칸으로 넣는다
  const listed = ob || {status: 'never', enabled: true};
  const rows = els['inputs-shared'].innerHTML.split('<div><b>').slice(1);
  out[k] = {
    verdict: obsVerdict(ob),
    count: notWornCount(ob), excluded: notWornExcluded(ob),
    onboard: text(part(onboard, '▲')), onboardHtml: part(onboard, '▲'),
    cctv: text(part(cctv, '◆')), cctvHtml: part(cctv, '◆'),
    list: text(obsGroupHtml('탑재 카메라 쪽', listed, false)),
    listHtml: obsGroupHtml('탑재 카메라 쪽', listed, false),
    drawable: obsDrawable(ob).length,
    layer: targetsLayerCount(ob, obsDrawable(ob).length),
    inputs: rows.map(text), inputsHtml: rows,
  };
}
console.log(JSON.stringify(out));
"""


def target(helmet='NOT_WORN', valid=True, track=1):
    return {'track_id': track, 'track_state': 'TRACKED', 'helmet': helmet,
            'helmet_confirmed': helmet, 'helmet_reason': '', 'confidence': 0.8,
            'position': [1.0, 2.0], 'position_valid': valid, 'zone_id': ''}


def item(source, targets=(), status='ok'):
    """인식 결과 입력 하나 (/api/state의 shared.observations와 같은 모양)."""
    if status == 'never':
        return {'status': 'never', 'label': '인식 결과', 'value': None, 'last_received': None,
                'enabled': True}
    return {'status': status, 'label': '인식 결과', 'age_s': 0.1, 'enabled': True,
            'last_received': 7.0,
            'value': {'camera_id': 'cam0', 'frame_id': 'map', 'session_id': 's', 'stamp': 1.0,
                      'source_status': source, 'observations': list(targets)}}


# R1 완료 조건: 네 가지 비정상 값과 모르는 숫자 값. 관제 노드는 모르는 숫자를 숫자 문자열로 준다 (R7)
BAD = {'STALE': '영상 지연 (STALE)', 'DISCONNECTED': '영상 끊김 (DISCONNECTED)',
       'INVALID': '영상 무효 (INVALID)', 'UNKNOWN': '영상 상태 모름 (UNKNOWN)',
       '7': '모르는 영상 상태 (7)'}
CASES = {
    'ok_empty': item('CAMERA_OK'),
    'ok_two': item('CAMERA_OK', [target(), target('WORN', track=2), target(valid=False, track=3)]),
    'never': item(None, status='never'),
    'missing': None,
    'lost_ok': item('CAMERA_OK', [target()], status='stale'),
    'lost_ok_empty': item('CAMERA_OK', status='stale'),
    # 계약 밖: 영상 이상인데 관측이 비어 있지 않게 온 경우
    'bad_with_targets': item('STALE', [target(), target(valid=False, track=2)]),
}
for _name in BAD:
    CASES['bad_' + _name] = item(_name)
    CASES['lost_bad_' + _name] = item(_name, status='stale')
# source_status 키가 없는 값: 정상으로 채우지 않는다
CASES['no_key'] = item('CAMERA_OK')
del CASES['no_key']['value']['source_status']


@pytest.fixture(scope='module')
def page():
    done = subprocess.run(['node', '-e', JS, str(HTML), json.dumps(CASES)],
                          capture_output=True, text=True)
    assert done.returncode == 0, done.stderr
    return json.loads(done.stdout)


def has_zero(text):
    """문구에 수 0이 따로 보이는지 (상태 이름 속 숫자는 세지 않는다)."""
    return ' 0' in text.replace('(7)', '')


@needs_node
@pytest.mark.parametrize('name', sorted(BAD))
def test_map_line_shows_undecidable_instead_of_zero(page, name):
    """영상 이상이면 탑재·CCTV 쪽 모두 미착용 수 대신 「판정 불가」와 받은 상태를 보이고 0을 쓰지 않는다 (R1)."""
    got = page['bad_' + name]
    assert got['count'] is None and got['excluded'] is None
    assert got['onboard'] == f'▲ 미착용(확정) 판정 불가 · {BAD[name]}'
    assert got['cctv'] == f'◆ CCTV 인식 대상 판정 불가 · 미착용(확정) 판정 불가 · {BAD[name]}'
    for line in (got['onboard'], got['cctv']):
        assert not has_zero(line) and '단절' not in line and '수신 전' not in line


@needs_node
def test_normal_empty_frame_is_zero_people(page):
    """정상 영상에서 아무도 없으면 0명이다. 판정 불가·단절과 섞지 않는다 (R2)."""
    got = page['ok_empty']
    assert got['count'] == 0
    assert got['onboard'] == '▲ 미착용(확정) 0'
    assert got['cctv'] == '◆ CCTV 인식 대상 0 · 미착용(확정) 0'
    assert '정상 영상, 대상 미검출 (0명)' in got['list'] and '판정 불가' not in got['list']
    two = page['ok_two']
    assert two['onboard'] == '▲ 미착용(확정) 1 · 위치 무효 1건 제외'      # 기존 규칙 그대로
    assert two['cctv'] == '◆ CCTV 인식 대상 2 · 미착용(확정) 1 · 위치 무효 1건 제외'


@needs_node
def test_three_states_are_not_mixed(page):
    """수신 전은 「수신 전」, 수신 만료는 흐린 마지막 값 + 「단절」, 영상 이상은 「판정 불가」다 (R2)."""
    for name in ('never', 'missing'):
        assert page[name]['onboard'] == '▲ 미착용(확정) 수신 전', name
        assert page[name]['verdict']['kind'] == 'never', name
    assert page['never']['cctv'] == '◆ CCTV 인식 대상 수신 전'
    lost = page['lost_ok']
    assert lost['onboard'] == '▲ 미착용(확정) 1 단절'
    assert '<b class="old">1</b>' in lost['onboardHtml'] and '판정 불가' not in lost['onboard']
    assert page['lost_ok_empty']['onboard'] == '▲ 미착용(확정) 0 단절'     # 마지막 값이 정상 빈 화면
    assert '판정 불가' not in page['lost_ok_empty']['onboard']


@needs_node
@pytest.mark.parametrize('name', sorted(BAD))
def test_lost_input_whose_last_value_was_bad_is_dim_undecidable_not_dim_zero(page, name):
    """단절인데 마지막 값이 영상 이상이면 흐린 「판정 불가」 + 「단절」이다. 흐린 0이 아니다 (R2)."""
    got = page['lost_bad_' + name]
    assert got['onboard'] == f'▲ 미착용(확정) 판정 불가 · {BAD[name]} 단절'
    assert got['cctv'] == (f'◆ CCTV 인식 대상 판정 불가 · 미착용(확정) 판정 불가 · {BAD[name]} 단절')
    assert '<b class="unk-t old"' in got['onboardHtml']
    assert not has_zero(got['onboard']) and not has_zero(got['cctv'])
    assert got['verdict'] == {'kind': 'bad', 'lost': True, 'source': name, 'text': BAD[name]}


@needs_node
def test_excluded_note_is_not_attached_while_undecidable(page):
    """판정 불가인 동안은 「위치 무효 N건 제외」를 붙이지 않는다 (R1)."""
    got = page['bad_with_targets']
    assert got['excluded'] is None and '제외' not in got['onboard'] and '제외' not in got['cctv']
    assert got['onboard'] == '▲ 미착용(확정) 판정 불가 · 영상 지연 (STALE)'


@needs_node
def test_missing_source_status_is_not_filled_in_as_ok(page):
    """source_status가 없는 값은 정상으로 채우지 않고 판정 불가로 본다 (받은 값만 보인다)."""
    got = page['no_key']
    assert got['verdict']['kind'] == 'bad' and got['count'] is None
    assert got['onboard'] == '▲ 미착용(확정) 판정 불가 · 모르는 영상 상태 (값 없음)'


@needs_node
@pytest.mark.parametrize('name', sorted(CASES))
def test_map_line_list_and_input_table_reach_the_same_conclusion(page, name):
    """같은 입력에 지도 위 줄·인식 결과 목록·입력 연결 표가 다른 결론을 내지 않는다 (R3·R4)."""
    got = page[name]
    kind, lost = got['verdict']['kind'], got['verdict']['lost']
    places = {'지도(탑재)': got['onboard'], '지도(CCTV)': got['cctv'], '목록': got['list'],
              '입력 표(인식 결과)': got['inputs'][0], '입력 표(CCTV 인식 결과)': got['inputs'][1]}
    if name == 'missing':
        del places['지도(CCTV)']       # CCTV 칸이 없으면 CCTV 줄 자체를 보이지 않는다 (작업 25)
        assert got['cctv'] == ''
    for where, shown in places.items():
        assert ('판정 불가' in shown) == (kind == 'bad'), (where, shown)
        assert ('수신 전' in shown) == (kind == 'never'), (where, shown)
        assert ('단절' in shown) == lost, (where, shown)
        if kind == 'bad':
            assert got['verdict']['text'] in shown, (where, shown)


@needs_node
@pytest.mark.parametrize('name', sorted(BAD))
def test_input_table_does_not_show_only_green_when_source_is_bad(page, name):
    """입력 연결 표는 수신이 정상이어도 영상 이상이면 초록 알약만 보이지 않는다 (R4)."""
    for row in page['bad_' + name]['inputsHtml']:
        assert 'pill p-ok' in row                       # 수신 자체는 정상
        assert 'pill p-unk src' in row and f'판정 불가 · {BAD[name]}' in row
    for row in page['lost_bad_' + name]['inputsHtml']:
        assert 'pill p-bad' in row and 'pill p-ok' not in row
        assert 'pill p-unk src old' in row                  # 마지막으로 받은 상태라 흐리게
    for row in page['ok_empty']['inputsHtml']:
        assert 'pill p-ok' in row and 'p-unk' not in row


@needs_node
def test_other_shared_inputs_get_no_source_pill():
    """영상 이상 알약은 인식 결과 두 줄에만 붙는다. 다른 공통 입력 줄은 그대로다 (R4)."""
    src = HTML.read_text(encoding='utf-8')
    assert ("inputPill(v) + (k === 'observations' || k === 'cctv_observations' "
            "? obsSourcePill(v) : '')") in src
    assert src.count('obsSourcePill(') == 3             # 정의 1 + 목록 머리글 1 + 입력 연결 표 1


@needs_node
@pytest.mark.parametrize('name', sorted(BAD))
def test_list_says_undecidable_with_the_received_state(page, name):
    """인식 결과 목록은 영상 이상을 「판정 불가」와 받은 상태로 보이고 대상 미검출과 구분한다 (R3)."""
    got = page['bad_' + name]
    assert f'판정 불가 — {BAD[name]}: 관측 없음' in got['list']
    assert '대상 미검출' not in got['list'] and '0명' not in got['list']
    assert f'source {name}' in got['list']              # 받은 이름 그대로


@needs_node
def test_no_target_marks_are_drawn_while_source_is_bad(page):
    """영상 이상인 동안 지도에 그릴 대상이 없고 「대상」 단추에 0을 쓰지 않는다 (R5·R4)."""
    for name in BAD:
        for key in ('bad_' + name, 'lost_bad_' + name):
            assert page[key]['drawable'] == 0 and page[key]['layer'] is None, key
    # 계약 밖(영상 이상인데 관측이 옴): 판정 불가인 동안은 지도에 올리지 않고 목록에는 받은 그대로 보인다
    odd = page['bad_with_targets']
    assert odd['drawable'] == 0 and odd['layer'] is None
    assert '<table class="obs">' in odd['listHtml'] and odd['listHtml'].count('<tr><td') == 2
    assert page['ok_two']['drawable'] == 2 and page['ok_two']['layer'] == 2
    assert page['ok_empty']['layer'] == 0                 # 정상 빈 화면은 0
    assert page['never']['layer'] is None                 # 수신 전도 0이 아니다
    assert page['lost_ok']['drawable'] == 1               # 단절이면 마지막 대상을 흐리게 그린다 (기존)


def test_map_uses_the_drawable_helper_for_both_sources():
    """지도는 두 영상원 모두 같은 함수로 그릴 대상을 고른다 (R5)."""
    src = HTML.read_text(encoding='utf-8')
    assert 'const allObs = obsDrawable(ob);' in src
    assert 'const ccAll = ccRecv ? obsDrawable(cc) : [];' in src
    assert "['targets', '대상', targetsLayerCount(ob, obs.length)]" in src


def test_one_verdict_function_is_the_only_place_that_reads_source_status():
    """판단은 obsVerdict 한 곳에서만 한다: 다른 곳이 source_status를 직접 비교하지 않는다 (R3)."""
    src = HTML.read_text(encoding='utf-8')
    assert src.count("'CAMERA_OK'") == 1
    body = src[src.index('function obsVerdict('):src.index('function obsSourcePill(')]
    assert "source === 'CAMERA_OK'" in body
    for user in ('notWornCount', 'notWornExcluded', 'obsCountHtml', 'obsDrawable',
                 'targetsLayerCount', 'obsSourcePill', 'obsGroupHtml'):
        start = src.index(f'function {user}(')
        assert 'obsVerdict(ob)' in src[start:src.index('\nfunction ', start + 1)], user


# ------------------------------------------------------------------ 노드: /api/state (R6·R7)
def _source_msg(source, sec=5):
    from project_robot_interfaces.msg import TargetObservationArray
    m = TargetObservationArray()
    m.header.stamp.sec = sec
    m.header.frame_id = 'map'
    m.camera_id = 'cam0'
    m.session_id = 's'
    m.source_status = source
    return m


@pytest.mark.parametrize('source,name', [
    (0, 'UNKNOWN'), (1, 'CAMERA_OK'), (2, 'STALE'), (3, 'DISCONNECTED'), (4, 'INVALID'),
    (7, '7'), (255, '255')])
def test_summary_gives_names_and_passes_unknown_numbers_as_digit_strings(source, name):
    """아는 값은 msg 정의의 이름으로, 모르는 숫자는 숫자 문자열로 준다. 정상으로 바꾸지 않는다 (R7)."""
    from robot_console.console_node import summarize_observations
    value = summarize_observations(_source_msg(source))
    assert value['source_status'] == name
    assert value['observations'] == []
    # 기존 키 그대로 (R7: 키는 더하기만)
    assert set(value) == {'stamp', 'frame_id', 'camera_id', 'session_id', 'source_status',
                          'observations'}


def test_state_keeps_keys_and_passes_bad_source_for_both_inputs():
    """영상 이상을 받아도 /api/state의 인식 결과 칸 모양은 같고 수신 상태는 ok다 (R7)."""
    from test_cctv_observations import ON, Rig, TOPIC
    onboard = '/perception/observations'
    rig = Rig(ON, [onboard, TOPIC])
    try:
        rig.publish(onboard, _source_msg(1))
        rig.publish(TOPIC, _source_msg(1))
        before = rig.node.state()
        rig.publish(onboard, _source_msg(3))            # DISCONNECTED
        rig.publish(TOPIC, _source_msg(9))              # msg 정의에 없는 값
        after = rig.node.state()
        assert set(after) == set(before)
        for key, source in (('observations', 'DISCONNECTED'), ('cctv_observations', '9')):
            a, b = after['shared'][key], before['shared'][key]
            assert set(a) == set(b) and set(a['value']) == set(b['value']), key
            assert a['status'] == 'ok'                  # 수신은 정상: 단절이 아니다
            assert a['value']['source_status'] == source and a['value']['observations'] == []
            assert b['value']['source_status'] == 'CAMERA_OK'
        # 영상 이상은 「확인 필요」 목록에 올리지 않는다 (notes J2): 단절 항목도 생기지 않는다
        assert not any(it['kind'] == 'input_stale' for it in after['attention'])
    finally:
        rig.close()


def test_relay_v2_shared_slot_carries_first_robots_bad_source():
    """중계 2판·로봇 2대에서 공통 칸(첫 로봇 것)에 영상 이상이 그대로 들어간다 (R6)."""
    from fake_relay_v2 import FakeRelayV2
    from test_telemetry_v2 import cdr, Rig, TWO, wait_for
    relay = FakeRelayV2(heartbeat_sec=0.1)
    rig = Rig(relay, TWO)
    try:
        assert rig.ready()
        assert relay.send(2, cdr(_source_msg(2, sec=1)), 1)      # 첫 로봇: STALE
        assert relay.send(2, cdr(_source_msg(1, sec=2)), 2)      # 둘째 로봇: 정상
        assert wait_for(lambda: rig.state()['observations_by_robot']['r2']['status'] == 'ok')
        state = rig.state()
        shared = state['shared']['observations']
        assert shared['status'] == 'ok' and shared['value']['source_status'] == 'STALE'
        assert shared['value'] == state['observations_by_robot']['r1']['value']
        # 둘째 로봇의 정상 값이 공통 칸을 덮지 않는다
        assert state['observations_by_robot']['r2']['value']['source_status'] == 'CAMERA_OK'
    finally:
        rig.close()
        relay.stop()
