"""
화면 표시 보완 시험 (작업 32): 미착용(확정) 수 옆 제외 건수, 경과 표시의 시계, 「겹쳐 보임」 문구.

기대값은 지시서(_workspace/32_instruction_display_fixes.md)의 R1~R7 완료 조건에서 가져왔다.
화면 함수는 index.html에서 꺼내 node로 돌린다 (test_robot_tags와 같은 방식). ROS는 쓰지 않는다.
글자가 겹치지 않는지는 캡처로 확인한다 (notes).
"""
import json
import pathlib
import re
import shutil
import subprocess

import pytest

from robot_console.console_state import (
    ATT_HOLD, ATT_INPUT_STALE, ATT_RECOVERING, ATT_UNCONFIRMED, ATT_WAITING_A,
    build_attention, build_state, InputMonitor, RequestTracker, Robot,
    ROBOT_INPUTS, SHARED_INPUTS,
)

HTML = pathlib.Path(__file__).resolve().parents[1] / 'web' / 'index.html'
needs_node = pytest.mark.skipif(shutil.which('node') is None, reason='node 없음')
WALL = 1_800_000_000.0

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
const line = (re) => src.match(re)[0];
eval(line(/const pad2 = .*;/) + line(/const hms = .*;/) + line(/const secs = .*;/)
     + ['obsVerdict', 'notWornCount', 'notWornExcluded', 'notWornExcludedHtml', 'obsCountHtml',
        'obsLostMark', 'attentionAgo', 'stageNote'].map(pick).join('')
     + ';globalThis.f = {notWornCount, notWornExcluded, notWornExcludedHtml, obsCountHtml,'
     + ' obsLostMark, attentionAgo, stageNote};');
const text = (h) => h.replace(/<[^>]*>/g, '');
const out = {obs: {}, ago: {}, note: {}};
for (const [k, ob] of Object.entries(cases.obs)) {
  // 지도 위 줄이 만드는 순서 그대로: 수 → 제외 건수 → 단절 표시
  const html = f.obsCountHtml(ob, f.notWornCount(ob)) + f.notWornExcludedHtml(ob)
    + f.obsLostMark(ob);
  out.obs[k] = {count: f.notWornCount(ob), excluded: f.notWornExcluded(ob),
                html: f.notWornExcludedHtml(ob), text: '미착용(확정) ' + text(html)};
}
for (const [k, [s, it]] of Object.entries(cases.ago)) out.ago[k] = f.attentionAgo(s, it);
for (const [k, [s, q]] of Object.entries(cases.note)) out.note[k] = f.stageNote(s, q);
console.log(JSON.stringify(out));
"""


def obs(status, *items):
    """관측 입력 하나. items = (확정 판정, 위치 유효) 쌍."""
    if status == 'never':
        return {'status': 'never', 'value': None, 'last_received': None}
    return {'status': status, 'last_received': WALL,
            'value': {'source_status': 'CAMERA_OK',   # 작업 34: 실제 상태에는 늘 있는 키
                      'observations': [{'helmet_confirmed': h, 'position_valid': v}
                                       for h, v in items]}}


TIMEOUTS = {'c': 3.0, 'a': 10.0}
CASES = {
    'obs': {
        # R1 완료 조건: 확정 미착용 2건, 1건은 위치 무효
        'one_invalid': obs('ok', ('NOT_WORN', True), ('NOT_WORN', False)),
        'both_valid': obs('ok', ('NOT_WORN', True), ('NOT_WORN', True)),
        'all_invalid': obs('ok', ('NOT_WORN', False), ('NOT_WORN', False), ('NOT_WORN', False)),
        # 확정 미착용이 아닌 대상은 위치가 무효여도 제외 건수에 넣지 않는다
        'invalid_but_not_confirmed': obs('ok', ('NOT_WORN', True), ('WORN', False),
                                         ('UNKNOWN', False)),
        'empty': obs('ok'),
        'never': obs('never'),
        'missing': None,
        'stale': obs('stale', ('NOT_WORN', True), ('NOT_WORN', False)),
        'stale_none_excluded': obs('stale', ('NOT_WORN', True)),
    },
    'ago': {
        # 관제가 찍은 시각에서 재는 항목: server_time(벽시계)과 since의 차이를 쓰지 않는다
        'request': [{'server_time': WALL + 5}, {'kind': 'request_waiting_a', 'since': WALL,
                                                'elapsed_s': 5.0}],
        'request_wall_back': [{'server_time': WALL + 2}, {'kind': 'request_waiting_a',
                                                          'since': WALL, 'elapsed_s': 5.0}],
        'request_wall_before_since': [{'server_time': WALL - 3},
                                      {'kind': 'request_unconfirmed', 'since': WALL,
                                       'elapsed_s': 0.4}],
        'stale_wall_back': [{'server_time': WALL - 3}, {'kind': 'input_stale', 'since': WALL,
                                                        'elapsed_s': 12.5}],
        'recovering': [{'server_time': WALL + 5}, {'kind': 'mission_recovering', 'since': None,
                                                   'elapsed_s': None}],
        # 임무 서버가 준 보류 시작은 바꾸지 않는다 (R5): 벽시계 차이 그대로
        'hold': [{'server_time': WALL + 7}, {'kind': 'mission_hold', 'since': WALL,
                                             'elapsed_s': None}],
        'hold_no_since': [{'server_time': WALL + 7}, {'kind': 'mission_hold', 'since': None,
                                                      'elapsed_s': None}],
    },
    'note': {
        'c_wait': [{'server_time': WALL + 1, 'reply_timeouts': TIMEOUTS},
                   {'stage': 'requested', 'sent_wall': WALL, 'c_wall': None,
                    'sent_elapsed_s': 1.0, 'c_elapsed_s': None}],
        'c_wait_wall_back': [{'server_time': WALL - 3, 'reply_timeouts': TIMEOUTS},
                             {'stage': 'requested', 'sent_wall': WALL, 'c_wall': None,
                              'sent_elapsed_s': 1.0, 'c_elapsed_s': None}],
        'a_wait': [{'server_time': WALL + 4, 'reply_timeouts': TIMEOUTS},
                   {'stage': 'c_accepted', 'sent_wall': WALL, 'c_wall': WALL + 1,
                    'sent_elapsed_s': 4.0, 'c_elapsed_s': 3.0}],
        'a_wait_wall_back': [{'server_time': WALL - 2, 'reply_timeouts': TIMEOUTS},
                             {'stage': 'c_accepted', 'sent_wall': WALL, 'c_wall': WALL + 1,
                              'sent_elapsed_s': 4.0, 'c_elapsed_s': 3.0}],
    },
}


@pytest.fixture(scope='module')
def page():
    done = subprocess.run(['node', '-e', JS, str(HTML), json.dumps(CASES)],
                          capture_output=True, text=True, check=True)
    return json.loads(done.stdout)


# --- R1·R2·R3 미착용(확정) 수 옆 「위치 무효 N건 제외」 -------------------------

@needs_node
def test_excluded_count_is_added_next_to_the_count(page):
    """확정 미착용 2건 중 1건이 위치 무효면 「미착용(확정) 1 · 위치 무효 1건 제외」로 보인다 (R1)."""
    got = page['obs']['one_invalid']
    assert (got['count'], got['excluded']) == (1, 1)
    assert got['text'] == '미착용(확정) 1 · 위치 무효 1건 제외'


@needs_node
def test_nothing_is_added_when_no_target_is_excluded(page):
    """빠진 대상이 0건이면 아무것도 덧붙이지 않는다: 지금 화면과 같다 (R1)."""
    for name, count in (('both_valid', 2), ('empty', 0), ('invalid_but_not_confirmed', 1)):
        got = page['obs'][name]
        assert (got['count'], got['excluded'], got['html']) == (count, 0, ''), name
        assert got['text'] == f'미착용(확정) {count}', name


@needs_node
def test_counting_rule_itself_is_unchanged(page):
    """세는 규칙은 그대로다: 위치 무효 대상은 수에 넣지 않고 제외 건수로만 알린다 (R1, 범위 제외 1행)."""
    got = page['obs']['all_invalid']
    assert (got['count'], got['excluded']) == (0, 3)
    assert got['text'] == '미착용(확정) 0 · 위치 무효 3건 제외'


@needs_node
def test_excluded_count_is_not_shown_before_first_receive(page):
    """「수신 전」이면 제외 건수를 붙이지 않는다. 0으로 채우지도 않는다 (R3)."""
    for name in ('never', 'missing'):
        got = page['obs'][name]
        assert (got['count'], got['excluded'], got['html']) == (None, None, ''), name
        assert got['text'] == '미착용(확정) 수신 전', name


@needs_node
def test_excluded_count_of_lost_input_is_last_value_with_lost_mark(page):
    """「단절」이면 마지막 값 기준의 제외 건수를 흐리게 보이고 단절 표시가 함께 붙는다 (R3)."""
    got = page['obs']['stale']
    assert got['text'] == '미착용(확정) 1 · 위치 무효 1건 제외 단절'
    assert 'class="excl old"' in got['html']
    assert page['obs']['stale_none_excluded']['text'] == '미착용(확정) 1 단절'
    assert 'old' not in page['obs']['one_invalid']['html']


def test_both_sources_use_the_same_excluded_text():
    """탑재 카메라 쪽과 CCTV 쪽이 같은 함수로 문구를 붙이고, 두 수를 더하지 않는다 (R2)."""
    src = HTML.read_text(encoding='utf-8')
    assert ('${obsCountHtml(ob, notWorn)}${notWornExcludedHtml(ob)}${obsLostMark(ob)}') in src
    assert ('${obsCountHtml(cc, notWornCount(cc))}${notWornExcludedHtml(cc)}${obsLostMark(cc)}'
            in src)
    assert src.count('notWornExcludedHtml(') == 3   # 정의 1 + 영상원마다 1
    assert not re.search(r'notWornCount\(\w+\)\s*\+\s*notWornCount', src)
    # .filters span 꾸밈(알약 모양)을 받지 않게 span이 아닌 요소로 둔다
    assert '<i class="excl' in src and '.info i.excl {' in src


@needs_node
def test_frame_line_moves_down_only_when_top_row_wraps():
    """지도 위 줄이 두 줄이 될 때만 프레임 줄을 그 아래로 내린다. 한 줄이면 기본 자리 그대로다 (R3)."""
    src = HTML.read_text(encoding='utf-8')
    consts = re.search(r'const FRAME_BASE = \d+, FRAME_PAD = \d+;', src).group(0)
    start = src.index('function frameTop(')
    body = src[start:src.index('\n}\n', start) + 3]
    js = (f'{consts}{body}console.log(JSON.stringify('
          '[frameTop(0), frameTop(29), frameTop(64), frameTop(63.2), frameTop(99)]));')
    done = subprocess.run(['node', '-e', js], capture_output=True, text=True)
    assert done.returncode == 0, done.stderr
    # 숨김(0)·한 줄(잰 값 29px)은 기본 52px 그대로 → 바꾸지 않음. 두 줄(29+6+29=64px)은 그 아래 11px
    assert json.loads(done.stdout) == [None, None, 12 + 64 + 11, 12 + 64 + 11, 12 + 99 + 11]
    assert consts == 'const FRAME_BASE = 52, FRAME_PAD = 23;'
    assert '.frame { position:absolute; left:12px; top:var(--frame-top, 52px);' in src
    # 줄 크기가 바뀔 때(문구·창 너비·큰 화면 맞바꿈)마다 다시 맞춘다
    assert "new ResizeObserver(fitFrame).observe($('filters'));" in src


# --- R4·R5·R6 경과 표시는 서버 단조 값 -------------------------------------

def monitors(robot_ids, timeout=1.0):
    """공통·로봇별 입력 감시기를 만든다 (기한은 모두 timeout초)."""
    shared = InputMonitor({n: (label, timeout) for n, label in SHARED_INPUTS.items()})
    per = {rid: InputMonitor({n: (label, timeout) for n, label in ROBOT_INPUTS.items()})
           for rid in robot_ids}
    return shared, per


def test_request_view_has_monotonic_elapsed():
    """요청 목록에 보낸 뒤·수락 뒤 경과(단조)가 붙는다. 기존 키와 벽시계 값은 그대로다 (R4)."""
    t = RequestTracker(c_reply_timeout=3.0, a_reply_timeout=10.0)
    silent = t.new('auto_off', '', 'D', 10.0, WALL)
    waiting = t.new('cancel', 'M1', 'D', 10.5, WALL + 0.5, 'r1')
    t.on_c_result(waiting.request_id, True, '', 11.5, WALL + 1.5)
    view = {r['request_id']: r for r in t.view(12.0)}
    assert view[silent.request_id]['sent_elapsed_s'] == 2.0
    assert view[silent.request_id]['c_elapsed_s'] is None       # 수락을 받은 적 없음
    assert view[waiting.request_id]['sent_elapsed_s'] == 1.5
    assert view[waiting.request_id]['c_elapsed_s'] == 0.5
    assert view[waiting.request_id]['sent_wall'] == WALL + 0.5
    assert view[waiting.request_id]['c_wall'] == WALL + 1.5
    # now를 주지 않는 기존 호출은 전과 같은 키만 낸다
    old = t.view()[0]
    assert 'sent_elapsed_s' not in old and 'c_elapsed_s' not in old
    assert set(view[waiting.request_id]) - set(old) == {'sent_elapsed_s', 'c_elapsed_s'}


def test_request_without_robot_step_has_no_wait_elapsed():
    """로봇 확인 단계가 없는 요청과 거부된 요청은 로봇 확인 대기 경과가 없다 (지어내지 않음)."""
    t = RequestTracker(c_reply_timeout=3.0, a_reply_timeout=10.0)
    done = t.new('auto_on', '', 'D', 0.0, WALL)
    refused = t.new('cancel', 'M1', 'D', 0.0, WALL, 'r1')
    t.on_c_result(done.request_id, True, '', 1.0, WALL + 1)
    t.on_c_result(refused.request_id, False, 'no_mission', 1.0, WALL + 1)
    view = {r['request_id']: r for r in t.view(2.0)}
    assert view[done.request_id]['c_elapsed_s'] is None
    assert view[refused.request_id]['c_elapsed_s'] is None
    assert view[done.request_id]['sent_elapsed_s'] == 2.0


def test_elapsed_does_not_shrink_when_wall_clock_goes_back():
    """벽시계만 3초 뒤로 가도 /api/state의 경과 값은 줄지 않고 음수가 되지 않는다 (R4 완료 조건)."""
    robots = [Robot('r1', 'R1', '')]
    shared, per = monitors(['r1'])
    t = RequestTracker(c_reply_timeout=3.0, a_reply_timeout=10.0)
    silent = t.new('auto_off', '', 'D', 100.0, WALL)
    waiting = t.new('cancel', 'M1', 'D', 100.0, WALL, 'r1')
    t.on_c_result(waiting.request_id, True, '', 101.0, WALL + 1)
    per['r1'].received('odom', 100.0, WALL, {})

    def snap(now, wall):
        state = build_state(robots, shared, per, t, [], now, wall)
        reqs = {r['request_id']: r for r in state['requests']}
        att = {i['kind']: i for i in state['attention']}
        return state, (reqs[silent.request_id]['sent_elapsed_s'],
                       reqs[waiting.request_id]['c_elapsed_s'],
                       att[ATT_UNCONFIRMED]['elapsed_s'],
                       att[ATT_WAITING_A]['elapsed_s'],
                       att[ATT_INPUT_STALE]['elapsed_s'])

    _, before = snap(104.0, WALL + 4)
    # 단조 시계는 0.5초 앞으로, 벽시계는 3초 뒤로 (요청을 보낸 시각보다도 앞)
    state, after = snap(104.5, WALL + 4 - 3)
    assert before == (4.0, 3.0, 4.0, 3.0, 4.0)
    assert after == (4.5, 3.5, 4.5, 3.5, 4.5)
    assert all(b > a >= 0 for a, b in zip(before, after))
    # 벽시계끼리 빼면 줄어든다: 화면이 이 차이를 쓰면 안 되는 이유
    assert state['server_time'] - WALL == 1.0
    # 기한 판정은 그대로 단조 시계 기준이다 (R6): 벽시계가 뒤로 가도 단계가 바뀌지 않는다
    stages = {r['request_id']: r['stage'] for r in state['requests']}
    assert stages == {silent.request_id: 'no_c_reply', waiting.request_id: 'c_accepted'}
    assert state['robots']['r1']['inputs']['odom']['status'] == 'stale'


def test_attention_elapsed_is_none_for_times_given_by_others():
    """임무 서버가 준 보류 시작과 시각 없는 복구 잠금은 단조 경과를 지어내지 않는다 (R5)."""
    hold = {'hold_id': 'H1', 'robot_id': None, 'since': WALL - 20, 'target_key': 'k'}
    mission = {'status': 'ok', 'value': {'recovering': True, 'mission_id': 'M1'}}
    items = {i['kind']: i for i in build_attention([], {'mission': mission}, {}, [hold])}
    assert items[ATT_HOLD]['elapsed_s'] is None and items[ATT_HOLD]['since'] == WALL - 20
    assert items[ATT_RECOVERING]['elapsed_s'] is None


def test_stale_attention_elapsed_is_the_oldest_input_age():
    """단절 항목의 경과는 끊긴 입력들의 수신 없음 경과 가운데 가장 긴 값이다 (since와 같은 뜻)."""
    shared, per = monitors(['r1'])
    per['r1'].received('odom', 0.0, WALL, {})
    per['r1'].received('camera', 0.5, WALL + 0.5, {})
    per['r1'].received('battery', 2.5, WALL + 2.5, {})   # 아직 정상
    item = build_attention([], shared.view(3.0), {'r1': per['r1'].view(3.0)}, [])[0]
    assert sorted(item['inputs']) == ['camera', 'odom']
    assert item['elapsed_s'] == 3.0 and item['since'] == WALL


@needs_node
def test_page_shows_server_elapsed_not_wall_difference(page):
    """화면의 요청·단절 경과는 서버 값만 쓴다: 벽시계가 뒤로 가도 같은 글자다 (R4)."""
    ago, note = page['ago'], page['note']
    assert ago['request'] == ago['request_wall_back'] == '5.0s'
    assert ago['request_wall_before_since'] == '0.4s'      # 벽시계 차이로는 -3.0s
    assert ago['stale_wall_back'] == '12.5s'
    assert ago['recovering'] == '시각 제공 안 됨'
    assert note['c_wait'] == note['c_wait_wall_back'] == '임무 서버 응답 대기 1.0s / 3.0s'
    assert note['a_wait'] == note['a_wait_wall_back'] == '로봇 확인 대기 3.0s / 10.0s'
    assert not any('-' in v for v in list(ago.values()) + list(note.values()))


@needs_node
def test_hold_elapsed_stays_wall_difference(page):
    """임무 서버가 준 보류 시작의 경과는 바꾸지 않는다. 시각이 없으면 없다고 적는다 (R5)."""
    assert page['ago']['hold'] == '7.0s'
    assert page['ago']['hold_no_since'] == '시각 제공 안 됨'


def test_only_times_given_by_mission_server_are_subtracted_from_wall_clock():
    """화면에 남은 벽시계 뺄셈은 임무 서버 보류 시작 두 곳뿐이다 (R5: notes 목록과 맞춘다)."""
    src = HTML.read_text(encoding='utf-8')
    found = re.findall(r'server_time - ([\w.]+)', src)
    assert found == ['it.since', 'hold.since']
    assert not re.search(r'server_time - \w+\.(sent_wall|c_wall|a_wall|last_received)', src)


# --- R7 「겹쳐 보임」 ---------------------------------------------------------

def test_small_map_says_overlapping_not_same_place():
    """작은 지도 창의 문구는 「겹쳐 보임」이다. 같은 위치라고 단정하는 「같은 자리」는 화면에 없다 (R7)."""
    src = HTML.read_text(encoding='utf-8')
    assert re.search(r"\$\('map-near'\)\.innerHTML = .*\n?.*<span>겹쳐 보임 \$\{", src)
    # 화면에 나가는 글자(템플릿·태그 안)에는 「같은 자리」가 없다. 주석의 설명은 남아도 된다
    shown = [ln for ln in src.splitlines()
             if '같은 자리' in ln and not ln.strip().startswith(('//', '/*'))]
    assert shown == []
