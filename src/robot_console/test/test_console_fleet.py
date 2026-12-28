"""
로봇 ID 키 구조와 확인 필요 목록 시험 (ROS 불필요).

기대값 출처: _workspace/04_analyst_brief_console_f_ui.md 요구 F1–F8,
_workspace/03_ui_design_console.md §8(M1–M8)·§9.
"""
from types import SimpleNamespace as NS

import pytest

from robot_console.console_state import (
    ATT_HOLD, ATT_INPUT_STALE, ATT_UNCONFIRMED, ATT_WAITING_A, build_attention, build_state,
    check_request_target, check_string_list, InputMonitor, LINK_OK, LINK_STALE, odom_value,
    parse_robots,
    RequestTracker, ROBOT_INPUTS, SHARED_INPUTS, STAGE_NO_C_REPLY)
from robot_console.mission_link import MockMissionLink

WALL = 1_800_000_000.0


def monitors(robot_ids, timeout=1.0):
    """공통·로봇별 입력 감시기를 만든다 (기한은 모두 timeout초)."""
    shared = InputMonitor({n: (label, timeout) for n, label in SHARED_INPUTS.items()})
    per = {rid: InputMonitor({n: (label, timeout) for n, label in ROBOT_INPUTS.items()})
           for rid in robot_ids}
    return shared, per


# --- F1 로봇 목록 ---

def test_default_robot_list_uses_existing_topics():
    """기본 1대는 접두어가 비어 지금 토픽을 그대로 쓴다 (F1)."""
    (r1,) = parse_robots(['r1'], ['R1'], [''])
    assert (r1.robot_id, r1.name, r1.prefix) == ('r1', 'R1', '')
    assert r1.topic('/odom') == '/odom'
    assert r1.topic('/camera/image_raw') == '/camera/image_raw'


def test_second_robot_gets_prefixed_topics():
    """두 번째 로봇은 접두어가 붙은 토픽을 쓴다 (F1)."""
    robots = parse_robots(['r1', 'r2'], ['R1', 'R2'], ['', '/r2'])
    assert [r.topic('/safety/stop_reason') for r in robots] == [
        '/safety/stop_reason', '/r2/safety/stop_reason']


@pytest.mark.parametrize('ids,names,prefixes', [
    ([], [], []),                                  # 비어 있음
    (['r1', 'r2'], ['R1'], ['', '/r2']),           # 길이 다름
    (['r1', 'r1'], ['R1', 'R1b'], ['', '/a']),     # ID 중복
    (['r1', 'r2'], ['R1', 'R2'], ['', '']),        # 빈 접두어 둘 = 같은 토픽
    (['r1', 'r2'], ['R1', 'R2'], ['/a', '/a']),    # 접두어 중복
    (['R1'], ['R1'], ['']),                        # 대문자 ID
    (['r1'], [' '], ['']),                         # 빈 표시 이름
    (['r1'], ['R1'], ['r1']),                      # /로 시작하지 않음
    (['r1'], ['R1'], ['/r1/']),                    # 끝에 /
])
def test_bad_robot_list_is_rejected(ids, names, prefixes):
    """잘못된 로봇 목록은 시작할 때 ValueError로 드러난다."""
    with pytest.raises(ValueError):
        parse_robots(ids, names, prefixes)


def test_string_list_is_returned_as_list():
    """문자열 목록(튜플 포함)은 그대로 목록으로 돌려준다. 빈 문자열 하나짜리 목록도 그대로다."""
    assert check_string_list('robots', ('r1', 'r2')) == ['r1', 'r2']
    assert check_string_list('robot_prefixes', ['']) == ['']


# 기대 문구 출처: _workspace/30_instruction_multi_robot_polish.md R1 (어느 인자가 틀렸는지 + 형식 예)
@pytest.mark.parametrize('name, value, example', [
    ('robots', 'r1', 'robots:=[r1,r2]'),
    ('robot_names', 'R1', 'robot_names:=[R1,R2]'),
    ('robot_prefixes', '/r1', 'robot_prefixes:=[/r1,/r2]'),
    ('robot_names', [1, 2], 'robot_names:=[R1,R2]'),
    ('robots', ['r1', 2], 'robots:=[r1,r2]'),
    ('robots', 7, 'robots:=[r1,r2]'),
])
def test_non_string_list_is_rejected_with_name_and_example(name, value, example):
    """목록이 아니거나 문자열이 아닌 항목이 있으면 고쳐서 받지 않고, 인자 이름·받은 값·형식 예를 사유에 담는다."""
    with pytest.raises(ValueError) as info:
        check_string_list(name, value)
    text = str(info.value)
    assert text.startswith(f'{name}={value!r}') and example in text


# --- F2 로봇 × 입력 ---

def test_one_robot_stale_does_not_change_other_robot():
    """2대 중 1대만 기한을 넘기면 그 로봇만 단절이다 (F2, M2)."""
    shared, per = monitors(['r1', 'r2'])
    per['r1'].received('odom', 10.0, WALL, {'x': 0})
    per['r2'].received('odom', 10.0, WALL, {'x': 1})
    per['r2'].received('odom', 11.5, WALL + 1.5, {'x': 2})
    assert per['r1'].status('odom', 12.0) == LINK_STALE
    assert per['r2'].status('odom', 12.0) == LINK_OK


def test_robot_and_shared_inputs_are_split():
    """로봇 입력과 공통 입력 이름이 겹치지 않는다 (F2, M1)."""
    assert set(ROBOT_INPUTS) == {'odom', 'robot_status', 'camera', 'battery', 'stop_reason'}
    assert set(SHARED_INPUTS) == {'mission', 'observations', 'map', 'cctv', 'errors'}


# --- F3 /api/state 형태 ---

def test_state_shape_with_one_robot():
    """1대여도 shared·robots·requests·attention 형태이고 입력 표에 다섯 칸이 있다 (F3)."""
    robots = parse_robots(['r1'], ['R1'], [''])
    shared, per = monitors(['r1'])
    st = build_state(robots, shared, per, RequestTracker(3.0, 10.0), [], 0.0, WALL,
                     operator_default='D')
    assert set(st) >= {'shared', 'robots', 'requests', 'attention', 'server_time',
                       'robot_order', 'operator_default'}
    assert list(st['robots']) == ['r1'] and st['robot_order'] == ['r1']
    odom = st['robots']['r1']['inputs']['odom']
    assert set(odom) >= {'status', 'last_received', 'age_s', 'timeout_s', 'value'}
    assert set(st['shared']) == set(SHARED_INPUTS)
    assert st['reply_timeouts'] == {'c': 3.0, 'a': 10.0}


# --- F4 요청 대상 로봇 ---

@pytest.mark.parametrize('kind', ['cancel', 'pickup'])
def test_robot_request_needs_known_robot(kind):
    """로봇 요청은 목록 안의 robot_id가 있어야 한다 (F4)."""
    assert check_request_target(kind, 'r2', ['r1', 'r2']) == 'r2'
    for bad in (None, '', 'r9', 1, ['r1']):
        with pytest.raises(ValueError):
            check_request_target(kind, bad, ['r1', 'r2'])


def test_approve_target_is_hold_not_robot():
    """
    승인은 hold_id로 대상을 가리켜 robot_id 없이 받되, 주면 목록 안의 ID여야 한다.

    작업 09 R8·C 14절 5: approve의 robot_id 필수 검사를 뺀다 (예전 F4 시험에서 approve를 분리).
    """
    assert check_request_target('approve', None, ['r1', 'r2']) is None
    assert check_request_target('approve', '', ['r1', 'r2']) is None
    assert check_request_target('approve', 'r2', ['r1', 'r2']) == 'r2'
    for bad in ('r9', 1, ['r1']):
        with pytest.raises(ValueError):
            check_request_target('approve', bad, ['r1', 'r2'])


@pytest.mark.parametrize('kind', ['auto_on', 'auto_off'])
def test_fleet_request_takes_no_robot(kind):
    """자동 켜기·끄기는 전체 대상이라 robot_id 없이 받고, 있으면 거부한다 (brief 04 모호점)."""
    assert check_request_target(kind, None, ['r1']) is None
    assert check_request_target(kind, '', ['r1']) is None
    with pytest.raises(ValueError):
        check_request_target(kind, 'r1', ['r1'])


def test_request_view_keeps_robot_id():
    """요청 view에 robot_id가 남는다 (F4)."""
    t = RequestTracker(3.0, 10.0)
    assert t.new('cancel', 'M1', 'D', 0.0, WALL, 'r2').view()['robot_id'] == 'r2'
    assert t.new('auto_on', '', 'D', 0.0, WALL).view()['robot_id'] is None


# --- F5 배정을 추정하지 않음 ---

def test_mock_gives_no_assignment_even_with_one_robot():
    """모의 C는 배정 로봇·후보를 주지 않고, 상태에도 그대로 None으로 남는다 (F5, M7)."""
    link = MockMissionLink('normal', hold_since=WALL)
    snap = link.snapshot()
    assert snap['assigned_robot'] is None and snap['candidates'] is None
    assert link.holds()[0]['candidates'] is None and link.holds()[0]['robot_id'] is None
    robots = parse_robots(['r1'], ['R1'], [''])
    shared, per = monitors(['r1'])
    shared.received('mission', 0.0, WALL, snap)
    st = build_state(robots, shared, per, RequestTracker(3.0, 10.0), link.holds(), 0.5, WALL)
    assert st['shared']['mission']['value']['assigned_robot'] is None
    assert st['attention'][0]['robot_id'] is None


# --- F6 속도 ---

def test_odom_value_has_twist_speed_and_yaw():
    """위치 값에 선속도·각속도와 방향이 들어간다 (F6)."""
    v = odom_value(NS(x=1.234, y=-2.0), NS(x=0.0, y=0.0, z=0.7071068, w=0.7071068),
                   NS(x=0.12, y=0.0), NS(z=-0.5), 'odom', 12.5)
    assert v['x'] == 1.234 and v['y'] == -2.0
    assert v['v'] == 0.12 and v['w'] == -0.5
    assert v['yaw'] == pytest.approx(1.571, abs=1e-3)
    assert v['frame_id'] == 'odom' and v['stamp'] == 12.5


# --- F7 확인 필요 목록 ---

def test_attention_from_unconfirmed_and_waiting_requests_appears_and_clears():
    """C 무응답은 확인 안 됨, C 수락 후는 A 확인 대기로 들어가고 끝나면 빠진다 (F7 ①②)."""
    t = RequestTracker(c_reply_timeout=3.0, a_reply_timeout=10.0)
    silent = t.new('auto_off', '', 'D', 0.0, WALL)
    waiting = t.new('cancel', 'M1', 'D', 0.0, WALL, 'r1')
    t.on_c_result(waiting.request_id, True, '', 1.0, WALL + 1)
    t.tick(4.0)
    items = build_attention(t.view(), {}, {}, [])
    assert [(i['kind'], i['request_id'], i['robot_id']) for i in items] == [
        (ATT_UNCONFIRMED, silent.request_id, None),
        (ATT_WAITING_A, waiting.request_id, 'r1')]
    assert items[0]['stage'] == STAGE_NO_C_REPLY and items[0]['since'] == WALL
    assert items[1]['since'] == WALL + 1
    # 늦은 C 거부(종료)와 A 확인(종료)이 오면 둘 다 빠진다
    t.on_c_result(silent.request_id, False, '늦음', 5.0, WALL + 5)
    t.on_a_result(waiting.request_id, True, '확인', 5.0, WALL + 5)
    assert build_attention(t.view(), {}, {}, []) == []


def test_attention_input_stale_per_robot_and_shared():
    """단절 입력은 로봇별 한 항목과 공통 한 항목으로 모이고, 다시 받으면 빠진다 (F7 ③)."""
    shared, per = monitors(['r1', 'r2'])
    per['r1'].received('odom', 0.0, WALL, {})
    per['r1'].received('camera', 0.5, WALL + 0.5, {})
    per['r2'].received('odom', 0.0, WALL, {})
    shared.received('observations', 0.0, WALL, {})
    per['r2'].received('odom', 2.5, WALL + 2.5, {})          # r2는 다시 받음
    items = build_attention([], shared.view(3.0),
                            {k: m.view(3.0) for k, m in per.items()}, [])
    # 근거 시각이 같으면 로봇 항목(설정 순서)이 공통 항목보다 앞이다
    assert [(i['kind'], i['robot_id'], sorted(i['inputs']), i['since']) for i in items] == [
        (ATT_INPUT_STALE, 'r1', ['camera', 'odom'], WALL),
        (ATT_INPUT_STALE, None, ['observations'], WALL),
    ]
    assert all(i['request_id'] is None for i in items)
    per['r1'].received('odom', 3.0, WALL + 3, {})
    per['r1'].received('camera', 3.0, WALL + 3, {})
    shared.received('observations', 3.0, WALL + 3, {})
    assert build_attention([], shared.view(3.1),
                           {k: m.view(3.1) for k, m in per.items()}, []) == []


def test_never_received_input_is_not_attention():
    """한 번도 받지 않은 입력(수신 전)은 단절이 아니므로 목록에 넣지 않는다 (F7 ③, P2)."""
    shared, per = monitors(['r1'])
    assert build_attention([], shared.view(100.0), {'r1': per['r1'].view(100.0)}, []) == []


def test_attention_hold_from_link_first_and_cleared_by_approve():
    """mission_link의 승인 대기 항목이 맨 앞에 오고, 승인이 A까지 확인되면 빠진다 (F7 ④, F8)."""
    link = MockMissionLink('normal', c_delay=0.5, a_delay=1.5, hold_since=WALL)
    t = RequestTracker(3.0, 10.0)
    silent = t.new('auto_off', '', 'D', 0.0, WALL)
    t.tick(4.0)
    items = build_attention(t.view(), {}, {}, link.holds())
    assert [i['kind'] for i in items] == [ATT_HOLD, ATT_UNCONFIRMED]
    assert items[0]['source'] == 'mock' and items[0]['since'] == WALL
    assert items[0]['request_id'] is None and items[1]['request_id'] == silent.request_id
    req = t.new('approve', items[0]['mission_id'], 'D', 4.0, WALL + 4, 'r1')
    link.submit(req, 4.0)
    link.poll(4.5)
    assert link.holds()                     # C 수락만으로는 풀리지 않음
    link.poll(6.0)
    assert link.holds() == []


# --- F8 모의 표시 ---

def test_mock_marks_source_on_snapshot_and_holds():
    """모의 연결의 임무·승인 대기 값에는 source='mock'이 붙는다 (F8)."""
    link = MockMissionLink('normal', hold_since=WALL)
    assert link.snapshot()['source'] == 'mock'
    assert all(h['source'] == 'mock' for h in link.holds())
    assert MockMissionLink('normal').holds() == []          # 기본은 승인 대기 없음
