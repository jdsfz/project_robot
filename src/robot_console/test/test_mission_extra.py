"""작업 39: 임무 서버가 state 전문에 싣는 추가 상태 값의 화면 표시 (페이지 함수를 node로 돌린다)."""
import json
import pathlib
import shutil
import subprocess

import pytest

from robot_console.mission_link import MockMissionLink
from robot_mission import d_link, dock_evidence, onboard_control, p1_battery_policy, ppe_recheck
from robot_mission import dispatch

HTML = pathlib.Path(__file__).resolve().parents[1] / 'web' / 'index.html'
pytestmark = pytest.mark.skipif(shutil.which('node') is None, reason='node 없음')

NONE = '제공 안 됨'
KEYS = ('dock_arrival', 'dock_contact', 'dock_charging', 'locker_enabled', 'loaded',
        'load_started_ms', 'load_timeout_ms', 'ppe_recheck', 'ppe_recheck_ms', 'storage_alarm',
        'a_ready', 'a_session', 'a_session_changed', 'battery_mode', 'onboard_decision',
        'onboard_return', 'onboard_block', 'onboard_hold', 'onboard_reasons', 'dispatch_mode',
        'delivery_mode', 'hold_reasons')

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
const a = src.indexOf('// ---- 임무 서버 추가 상태 (작업 39) ----');
const b = src.indexOf('// 현장 종료 정지 확인 (작업 11 R5)');
if (a < 0 || b < a) throw new Error('작업 39 구역을 찾지 못함');
const labels = {storage_failure: '임무 서버 임무 기록 저장 실패', estop_active: '비상 정지 켜짐'};
const ui = {s: {reason_labels: labels}, hist: {fold: {}}};
const ents = {'&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;'};
const esc = (v) => String(v ?? '').replace(/[&<>"']/g, (c) => ents[c]);
const hms = (t) => 'T' + t;
const input = JSON.parse(process.argv[2]);
const out = {};
eval(pick('reasonText') + src.slice(a, b) + `
  const row = (mv) => Object.fromEntries(input.keys.map((k) => [k, mxItem(mv, k)]));
  out.items = input.values.map(row);
  out.html = input.missions.map((m) => missionExtraHtml(m));
  ui.hist.fold.mx = true;
  out.open = missionExtraHtml(input.missions[0]);
  out.spec = Object.keys(MX_SPEC);
  out.grouped = MX_GROUPS.flatMap((g) => g[1].map((x) => x[0]));
`);
console.log(JSON.stringify(out));
"""


def run(values=(), missions=({'status': 'ok', 'value': {}},)):
    """값 목록마다 키별 표시를, 임무 입력마다 구역 HTML을 돌려준다."""
    data = json.dumps({'values': list(values), 'missions': list(missions), 'keys': KEYS})
    res = subprocess.run(['node', '-e', JS, str(HTML), data], capture_output=True, text=True,
                         timeout=20)
    assert res.returncode == 0, res.stderr
    return json.loads(res.stdout)


def item(key, value):
    """한 키에 한 값을 넣었을 때의 표시."""
    return run([{key: value}])['items'][0][key]


def text_of(key, value):
    return item(key, value)['text']


# 임무 서버 코드의 값 → 화면 문구. 값은 임무 서버 상수를 그대로 가져온다(문구는 이 작업의 문구표).
CODE_CASES = [
    ('dock_arrival', dock_evidence.ARRIVED, '도착 (충전 반경 안에서 정지) (arrived)'),
    ('dock_arrival', dock_evidence.NOT_ARRIVED, '도착 아님 (not_arrived)'),
    ('dock_arrival', dock_evidence.UNSET, '충전 위치 설정 없음 (unset)'),
    ('dock_arrival', dock_evidence.NO_EVIDENCE, '근거 없음 (판단 못 함) (no_evidence)'),
    ('dock_contact', dock_evidence.NOT_PROVIDED,
     '주행 쪽이 접촉 신호를 주지 않음 (not_provided_by_a)'),
    ('dock_charging', dock_evidence.SIM_CHARGING, '충전 중 — 모의 배터리 기준 (sim_charging)'),
    ('dock_charging', dock_evidence.UNCONFIRMED,
     '확인 안 됨 (충전 아님이라는 뜻이 아님) (unconfirmed)'),
    ('dock_charging', dock_evidence.NO_EVIDENCE, '근거 없음 (판단 못 함) (no_evidence)'),
    ('ppe_recheck', '', '없음 (수령 전)'),
    ('ppe_recheck', ppe_recheck.UNKNOWN, '확인 안 됨 (unknown)'),
    ('ppe_recheck', ppe_recheck.WORN, '착용 확인 (worn)'),
    ('ppe_recheck', ppe_recheck.NOT_WORN, '미착용 확인 (not_worn)'),
    ('battery_mode', p1_battery_policy.READY, '출동 가능 (ready)'),
    ('battery_mode', 'charging', '충전 중 (charging)'),
    ('battery_mode', 'return_only', '복귀만 가능 (return_only)'),
    ('battery_mode', 'insufficient_return', '복귀에도 부족 (insufficient_return)'),
    ('battery_mode', p1_battery_policy.UNKNOWN, '알 수 없음 (unknown)'),
    ('battery_mode', p1_battery_policy.INFEASIBLE,
     '설정상 요구량이 가득 충전보다 큼 (infeasible)'),
    ('dispatch_mode', '', '없음 (임무 없음)'),
    ('dispatch_mode', 'operator', '운영자 승인 출동 (operator)'),
    ('dispatch_mode', 'auto', '자동 출동 (auto)'),
    ('delivery_mode', None, '없음 (임무 없음)'),
    ('delivery_mode', d_link._DELIVERY[dispatch.FIXED], '고정 지점 전달 (fixed)'),
    ('delivery_mode', d_link._DELIVERY[dispatch.FOLLOW], '대상 추종 전달 (follow)'),
    ('storage_alarm', '', '없음'),
    ('storage_alarm', 'storage_failure', '임무 서버 임무 기록 저장 실패 (storage_failure)'),
    ('onboard_return', '', '없음'),
    ('onboard_return', onboard_control.INTERNET_LOST, '인터넷 연결 상실 (internet_lost)'),
    ('onboard_return', onboard_control.CCTV_LOST, 'CCTV 영상 상실 (cctv_lost)'),
    ('onboard_return', onboard_control.STALE, '탑재 판단 갱신 멈춤 (onboard_stale)'),
    ('onboard_return', 'battery_return_only', '배터리 정책: 복귀만 가능 (battery_return_only)'),
    ('onboard_block', onboard_control.CHECKING, '탑재 판단 확인 중 (onboard_checking)'),
    ('onboard_block', 'battery_charging', '배터리 정책: 충전 중 (battery_charging)'),
    ('onboard_hold', onboard_control.HOLD, '모델 의견이 진행 아님 (onboard_hold)'),
    ('onboard_hold', onboard_control.NO_MODEL, '모델 의견 없음 (onboard_unavailable)'),
    ('onboard_hold', onboard_control.API_WAIT, 'API 의견 대기 중 (onboard_api_wait)'),
    ('a_session', '', '없음'),
    ('a_session', 'mock-a-12ab', 'mock-a-12ab'),
]


@pytest.mark.parametrize('key,value,want', CODE_CASES)
def test_known_value_shows_label_with_code(key, value, want):
    """아는 값은 문구로 바꾸고 원래 코드를 괄호에 붙인다 (R3). 빈 값·null은 뜻만 보인다."""
    got = item(key, value)
    assert got['state'] == 'ok' and got['text'] == want


@pytest.mark.parametrize('lost', dispatch.ONBOARD_LOST)
def test_every_return_reason_of_the_server_has_a_label(lost):
    """임무 서버가 onboard_return에 내는 사유(dispatch.ONBOARD_LOST)는 모두 문구가 있다."""
    assert text_of('onboard_return', lost).endswith(f'({lost})')


@pytest.mark.parametrize('key,value,want', [
    ('a_ready', True, '준비됨'), ('a_ready', False, '준비 안 됨'),
    ('a_session_changed', True, '임무 중 주행 쪽이 다시 시작됨'),
    ('a_session_changed', False, '다시 시작 안 함'),
    ('locker_enabled', True, '켜짐'), ('locker_enabled', False, '꺼짐'),
    ('loaded', True, '적재 확인됨'), ('loaded', False, '적재 확인 안 됨'),
])
def test_bool_values(key, value, want):
    """true·false는 각각 문구가 있고 「제공 안 됨」과 다르다 (R2)."""
    assert text_of(key, value) == want != NONE


@pytest.mark.parametrize('key', KEYS)
def test_missing_key_is_not_provided(key):
    """키가 없으면 「제공 안 됨」이고 기본값을 지어내지 않는다 (R2)."""
    got = run([{}])['items'][0][key]
    assert got == {'state': 'none', 'text': NONE, 'cls': 'off-t'}


@pytest.mark.parametrize('key,value', [
    ('storage_alarm', ''), ('a_ready', False), ('loaded', False), ('ppe_recheck', ''),
    ('ppe_recheck_ms', 0), ('load_started_ms', 0), ('load_timeout_ms', 0), ('a_session', ''),
    ('hold_reasons', []), ('onboard_reasons', []), ('onboard_decision', None),
    ('dispatch_mode', ''), ('delivery_mode', None), ('onboard_return', ''),
])
def test_empty_values_differ_from_missing(key, value):
    """false·''·0·[]·null은 받은 값이라 「제공 안 됨」으로 보이지 않는다 (R2)."""
    got = item(key, value)
    assert got['state'] == 'ok' and NONE not in got['text']


@pytest.mark.parametrize('key', ['dock_arrival', 'dock_contact', 'dock_charging', 'ppe_recheck',
                                 'battery_mode', 'dispatch_mode', 'delivery_mode',
                                 'storage_alarm', 'onboard_return', 'onboard_block',
                                 'onboard_hold', 'a_session'])
def test_unknown_value_is_shown_as_received(key):
    """문구표에 없는 값은 받은 값 그대로 보인다 (R3)."""
    assert item(key, 'brand_new_value') | {'cls': ''} == {
        'state': 'ok', 'text': 'brand_new_value', 'cls': ''}


@pytest.mark.parametrize('key', KEYS)
@pytest.mark.parametrize('value', [7, {'x': 1}, 'text', True, None, [1]])
def test_wrong_type_never_breaks_and_is_marked(key, value):
    """형이 틀린 값은 「형식 오류」로 보이거나 글자 그대로 보이고, 화면 함수가 죽지 않는다 (R2)."""
    got = item(key, value)
    ok_types = {
        'bool': (bool,), 'ms': (int,), 'code': (str,), 'list': (list,), 'decision': (dict,)}
    kind = ('bool' if key in ('a_ready', 'a_session_changed', 'locker_enabled', 'loaded')
            else 'ms' if key.endswith('_ms') else 'list' if key.endswith('_reasons')
            else 'decision' if key == 'onboard_decision' else 'code')
    right = isinstance(value, ok_types[kind]) and not (kind == 'ms' and isinstance(value, bool))
    if value is None and key in ('delivery_mode', 'onboard_decision'):
        right = True    # null이 뜻이 있는 두 키
    if right:
        assert got['state'] == 'ok'
    else:
        assert got['state'] == 'bad' and got['text'].startswith('형식 오류 (')
        assert json.dumps(value, separators=(',', ':')) in got['text']


def test_wrong_typed_elements_inside_lists_and_decision():
    """목록 안의 글자가 아닌 값, 판단 객체 안의 틀린 값도 죽지 않고 그대로 보인다."""
    assert text_of('hold_reasons', ['internet_lost', 3, '']) == (
        '인터넷 연결 상실 (internet_lost) · 형식 오류 (3) · 형식 오류 ("")')
    got = text_of('onboard_decision', {'action': 5, 'api': None, 'internet_ok': 'yes'})
    assert '결정 5' in got and 'API 의견 null' in got and '인터넷 "yes"' in got
    assert f'로컬 의견 {NONE}' in got and f'CCTV {NONE}' in got


@pytest.mark.parametrize('key', ['ppe_recheck_ms', 'load_started_ms'])
def test_time_values_like_stop_ms(key):
    """시각 값은 stop_ms와 같은 방식(hms(ms/1000))으로 보이고 0은 「없음」이다 (R7, R5)."""
    assert text_of(key, 1_800_000_000_500) == 'T1800000000.5'
    assert text_of(key, 0) == '없음'
    assert item(key, -1)['state'] == 'bad'


def test_load_timeout_is_length_without_remaining_time():
    """제한 시간은 길이만 보이고 남은 시간을 계산하지 않는다 (R5)."""
    got = text_of('load_timeout_ms', 120_000)
    assert got.startswith('120초') and '임무 서버 시계 기준' in got and '남은 시간은 계산하지 않음' in got


def test_hold_reasons_shows_all():
    """보류 사유가 둘 이상이면 모두 보인다 (R8)."""
    got = text_of('hold_reasons', ['cctv_lost', 'onboard_checking', 'alert_not_first'])
    assert got == ('CCTV 영상 상실 (cctv_lost) · 탑재 판단 확인 중 (onboard_checking)'
                   ' · alert_not_first')


def test_decision_object_and_null():
    """탑재 판단: null은 「새 판단 없음」, 객체는 일곱 값을 각각 보인다."""
    assert text_of('onboard_decision', None) == '새 판단 없음'
    got = text_of('onboard_decision', {
        'action': 'operator_needed', 'api': 'unavailable', 'local': 'return_base',
        'internet_ok': False, 'cctv_ok': True, 'mission_id': '', 'phase': 'receipt'})
    assert got == ('결정 운영자 필요 (operator_needed) · API 의견 의견 없음 (unavailable) · '
                   '로컬 의견 대기점 복귀 (return_base) · 인터넷 정상 아님 · CCTV 정상 · '
                   '임무 없음 · 단계 receipt')
    # 임무 서버의 의견 값은 모두 문구가 있다
    for verdict in onboard_control.VERDICTS:
        assert f'({verdict})' in text_of('onboard_decision', {'action': verdict})


def test_dock_judgements_stay_three_separate_lines():
    """도킹 세 판단은 합치지 않고 따로 보이며, 근거 없음·미확인을 「아님」으로 쓰지 않는다 (R4)."""
    mv = {'dock_arrival': 'arrived', 'dock_contact': 'not_provided_by_a',
          'dock_charging': 'unconfirmed'}
    html = run(missions=[{'status': 'ok', 'value': mv}])['html'][0]
    assert '도킹·충전 — 임무 서버 판단 (로봇이 낸 값 아님)' in html
    for label in ('<span>도착</span>', '<span>접촉</span>', '<span>충전</span>'):
        assert html.count(label) == 1
    for code in ('no_evidence', 'unconfirmed', 'not_provided_by_a'):
        for key in ('dock_arrival', 'dock_contact', 'dock_charging'):
            shown = text_of(key, code)
            assert '충전 아님 (' not in shown and not shown.startswith(('아님', '도착 아님'))
    assert '모의' not in html


def test_sim_charging_is_marked_mock():
    """충전이 모의 배터리 값이면 모의 표시가 붙는다 (R4)."""
    assert item('dock_charging', 'sim_charging')['mock'] is True
    html = run(missions=[{'status': 'ok', 'value': {'dock_charging': 'sim_charging'}}])['html'][0]
    assert '<span class="pill p-mock">모의</span>' in html


def test_storage_alarm_row_only_when_not_empty():
    """저장 경보는 값이 있을 때만 접힌 구역 밖에 경고색 줄로 보인다 (R6)."""
    cases = [{'storage_alarm': 'storage_failure'}, {'storage_alarm': ''}, {},
             {'storage_alarm': 'new_alarm'}, {'storage_alarm': 3}]
    html = run(missions=[{'status': 'ok', 'value': v} for v in cases])['html']
    assert html[0].startswith('<div class="row mx-alarm">')
    assert '<b class="bad-t">⚠ 임무 서버 임무 기록 저장 실패 (storage_failure)</b>' in html[0]
    assert 'mx-alarm' not in html[1] and 'mx-alarm' not in html[2]
    assert '<b class="bad-t">⚠ new_alarm</b>' in html[3]
    assert '⚠ 형식 오류 (3)' in html[4]
    # 접힌 구역 안에서는 「없음」과 「제공 안 됨」이 다르다
    assert '<b class="off-t">없음</b>' in html[1] and '<b class="off-t">없음</b>' not in html[2]


def test_all_missing_takes_one_line_per_group():
    """키가 모두 없으면 묶음마다 「제공 안 됨」 한 줄이고 경보 줄·값 줄이 없다 (R9, R11)."""
    out = run()
    html = out['html'][0]
    assert html.startswith('<details class="mx-fold" data-fold="mx">')
    assert '임무 서버 추가 상태 <span class="off-t">· 모두 제공 안 됨</span>' in html
    assert html.count('<div class="mx-g">') == 7 and html.count(NONE) == 8
    assert 'mx-r' not in html and 'mx-alarm' not in html
    assert out['open'].startswith('<details class="mx-fold" data-fold="mx" open>')


def test_never_and_stale_mission_input():
    """임무 서버 수신 전이면 구역을 만들지 않고, 단절이면 마지막 값임을 적는다."""
    html = run(missions=[{'status': 'never', 'value': None},
                         {'status': 'stale', 'value': {'a_ready': True}},
                         {'status': 'ok', 'value': None}])['html']
    assert html[0] == ''
    assert '받은 항목 1 / 22 · 단절 — 마지막 값' in html[1]
    assert '모두 제공 안 됨' in html[2]


def test_html_is_escaped():
    """받은 글자는 그대로 보이되 태그로 쓰이지 않는다."""
    html = run(missions=[{'status': 'ok', 'value': {'a_session': '<b>x</b>',
                                                    'storage_alarm': '<i>'}}])['html'][0]
    assert '&lt;b&gt;x&lt;/b&gt;' in html and '<b>x</b>' not in html and '⚠ &lt;i&gt;' in html


def test_spec_covers_exactly_the_keys():
    """문구표·묶음·시험 키가 같은 22개다."""
    out = run()
    assert sorted(out['spec']) == sorted(KEYS) == sorted(out['grouped'])


def test_existing_mission_card_lines_are_untouched():
    """기존 임무 칸 문구(보류 사유 첫 값, 정지 근거 등)는 그대로이고 새 구역은 끝에 붙는다 (R8, R11)."""
    page = HTML.read_text('utf-8')
    for old in (
            '(mv.hold_reason ? `<div class="row"><span><small>보류 사유</small><br>'
            '<b>${esc(reasonText(mv.hold_reason))}</b></span></div>` : ',
            '<small>임무 서버 비상 정지 판단 (로봇 값 아님)</small>',
            '<small>도착 예상</small><br><b class="off-t">제공 안 됨</b>',
            '<span class="off-t">임무 서버 정지 근거 없음</span>'):
        assert page.count(old) == 1
    call = "$('trip').insertAdjacentHTML('beforeend', missionExtraHtml(m));"
    assert page.count(call) == 1
    assert page.index("$('trip').innerHTML = ") < page.index(call)


def test_mock_link_does_not_invent_these_values():
    """모의 연결은 이 값들을 지어내지 않는다 (R10). 예전부터 있던 delivery_mode만 있다."""
    snap = MockMissionLink().snapshot()
    assert [k for k in KEYS if k in snap] == ['delivery_mode']


def _c_state(**over):
    """임무 서버 mission_state()가 임무 없을 때 주는 꼴에 값을 덮어쓴다 (mission_bridge.py 1509~1531행)."""
    c = {'stamp_ns': 5_000_000_000, 'onboard_return': '', 'onboard_block': '', 'onboard_hold': '',
         'onboard_reasons': [], 'dock_arrival': 'no_evidence', 'dock_contact': 'not_provided_by_a',
         'dock_charging': 'no_evidence', 'storage_alarm': '', 'a_ready': False, 'a_session': '',
         'auto_on': False, 'mission_id': '', 'phase': 'idle'}
    return c | over


def test_real_d_state_output_goes_through_the_page():
    """임무 서버의 실제 변환 함수(d_link.d_state) 출력을 JSON으로 거쳐 그대로 화면 함수에 넣는다."""
    idle = json.loads(json.dumps(d_link.d_state(_c_state(), sent_ms=1_800_000_000_000)))
    busy = json.loads(json.dumps(d_link.d_state(_c_state(
        mission_id='M1', phase='receipt', mode='auto', delivery='follow_target',
        target=['cam0', 's1', 7], received=True, ppe_recheck='not_worn',
        ppe_recheck_ns=4_000_000_000, a_ready=True, a_session='sess-1', a_session_changed=True,
        onboard_return='cctv_lost', onboard_block='onboard_checking',
        onboard_reasons=['cctv_lost', 'onboard_checking'], storage_alarm='storage_failure',
        dock_arrival='arrived', dock_charging='sim_charging', locker_enabled=True, loaded=True,
        load_started_ns=3_000_000_000, load_timeout_ns=120_000_000_000,
        onboard_decision=None, battery_mode='return_only'), sent_ms=1_800_000_000_000)))
    a, b = run([idle, busy])['items']
    # 임무 없음: 보관함 키는 없고(기능 꺼짐), 나머지는 받은 값
    assert [k for k in KEYS if a[k]['state'] == 'none'] == [
        'locker_enabled', 'loaded', 'load_started_ms', 'load_timeout_ms', 'battery_mode',
        'onboard_decision']
    assert a['dock_arrival']['text'] == '근거 없음 (판단 못 함) (no_evidence)'
    assert a['ppe_recheck']['text'] == '없음 (수령 전)' and a['ppe_recheck_ms']['text'] == '없음'
    assert a['storage_alarm']['text'] == '없음' and a['a_ready']['text'] == '준비 안 됨'
    assert a['dispatch_mode']['text'] == '없음 (임무 없음)'
    assert a['delivery_mode']['text'] == '없음 (임무 없음)' and a['hold_reasons']['text'] == '없음'
    # 임무 중: 어떤 값도 형식 오류·제공 안 됨이 아니다
    assert all(b[k]['state'] == 'ok' for k in KEYS)
    assert b['hold_reasons']['text'] == (
        'CCTV 영상 상실 (cctv_lost) · 탑재 판단 확인 중 (onboard_checking)')
    assert b['delivery_mode']['text'] == '대상 추종 전달 (follow)'
    assert b['dispatch_mode']['text'] == '자동 출동 (auto)'
    assert b['ppe_recheck']['text'] == '미착용 확인 (not_worn)'
    assert b['ppe_recheck_ms']['text'] == 'T1799999999'      # 보낸 시각 - (5 s - 4 s)
    assert b['load_started_ms']['text'] == 'T1799999998' and b['loaded']['text'] == '적재 확인됨'
    assert b['load_timeout_ms']['text'].startswith('120초')
    assert b['dock_charging']['mock'] is True and b['battery_mode']['text'].startswith('복귀만 가능')
    assert b['onboard_decision']['text'] == '새 판단 없음'
    assert b['a_session_changed']['text'] == '임무 중 주행 쪽이 다시 시작됨'
