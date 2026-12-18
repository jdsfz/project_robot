"""
A 로봇 상태(RobotStatus) 변환 시험 (ROS 불필요).

기대값의 출처: RobotStatus.msg 상수(0 대기·1 이동 중·2 성공·3 실패·4 취소, 정지 사유 0~4),
D 작업 07 지시 R2·R4·R5·R7.
"""
import json
import math
from types import SimpleNamespace as NS

import pytest

from robot_console.console_state import (
    build_state, InputMonitor, RequestTracker, Robot, ROBOT_INPUTS, SHARED_INPUTS)
from robot_console.robot_status import (
    battery_value, SessionWatch, status_value, stop_reason_value)


def make_msg(**kw):
    """RobotStatus와 같은 속성을 가진 가짜 메시지를 만든다."""
    base = {
        'header': NS(stamp=NS(sec=100, nanosec=500_000_000), frame_id='map'),
        'session': 's1', 'nav_state': 1, 'goal_id': 'ab' * 16, 'stop_reason': 0,
        'pose_valid': True,
        'pose': NS(position=NS(x=1.5, y=-2.0, z=0.0),
                   orientation=NS(x=0.0, y=0.0, z=math.sin(math.pi / 4),
                                  w=math.cos(math.pi / 4))),
        'battery_percent': 72.5, 'charging': False}
    base.update(kw)
    return NS(**base)


def test_normal_message_becomes_value():
    """정상 메시지는 이동 중 라벨, 목표, map 위치, 배터리로 바뀐다."""
    v = status_value(make_msg())
    assert v['nav'] == {'code': 1, 'label': '이동 중'}
    assert v['goal_id'] == 'ab' * 16
    assert v['stop_reason'] == {'code': 0, 'label': '없음'}
    assert v['pose_valid'] is True
    assert v['pose'] == {'x': 1.5, 'y': -2.0, 'yaw': 1.571, 'frame_id': 'map'}
    assert v['stamp'] == 100.5
    assert v['battery']['percent'] == 72.5 and v['battery']['charging'] is False


@pytest.mark.parametrize('code,label', [
    (0, '대기'), (1, '이동 중'), (2, '성공'), (3, '실패'), (4, '취소')])
def test_nav_labels(code, label):
    """이동 상태 코드 0~4의 한국어 라벨 (RobotStatus.msg)."""
    assert status_value(make_msg(nav_state=code))['nav']['label'] == label


def test_unknown_codes_are_shown_as_unknown_not_guessed():
    """모르는 nav_state·stop_reason 코드는 「알 수 없음 n」으로 둔다."""
    v = status_value(make_msg(nav_state=9, stop_reason=7))
    assert v['nav'] == {'code': 9, 'label': '알 수 없음 9'}
    assert v['stop_reason'] == {'code': 7, 'label': '알 수 없음 7'}


def test_stop_reason_labels_follow_safety_monitor_codes():
    """정지 사유 0~4 라벨 (safety_monitor 코드와 같은 값)."""
    labels = [stop_reason_value(c)['label'] for c in range(5)]
    assert labels == ['없음', '명령 만료', '비상 정지', '전방 장애물', '센서 끊김']


def test_nan_battery_is_unknown_not_zero():
    """결측(NaN) 배터리는 percent None·unknown이고 0으로 채우지 않으며 JSON이 유효하다."""
    b = status_value(make_msg(battery_percent=float('nan')))['battery']
    assert b['percent'] is None and b['unknown'] is True and b['out_of_range'] is False
    json.dumps(b, allow_nan=False)


@pytest.mark.parametrize('pct', [-0.1, 100.5, 250.0])
def test_out_of_range_battery_keeps_number_and_flag(pct):
    """0 미만·100 초과는 숫자를 그대로 두고 범위 밖 표시를 단다."""
    b = battery_value(pct, True)
    assert b['percent'] == pytest.approx(pct, abs=0.01)
    assert b['out_of_range'] is True and b['unknown'] is False and b['charging'] is True


@pytest.mark.parametrize('pct', [0.0, 100.0])
def test_boundary_battery_is_in_range(pct):
    """0과 100은 범위 안이다."""
    assert battery_value(pct, False)['out_of_range'] is False


def test_pose_invalid_flag_is_passed_through():
    """pose_valid=false는 그대로 전달된다 (화면이 map 위치로 쓰지 않는다)."""
    assert status_value(make_msg(pose_valid=False))['pose_valid'] is False


def test_session_first_value_is_not_restart_and_change_is():
    """처음 받은 session은 재시작이 아니고, 바뀌면 그 시각이 남으며 같은 값이 오면 유지된다."""
    w = SessionWatch()
    assert w.observe('a', 10.0) is None
    assert w.observe('a', 11.0) is None
    assert w.observe('b', 12.0) == 12.0
    assert w.observe('b', 13.0) == 12.0
    assert w.observe('c', 14.0) == 14.0


def _monitor():
    return InputMonitor({n: (label, 2.0) for n, label in ROBOT_INPUTS.items()})


def test_state_has_robot_status_and_battery_and_goes_stale_together():
    """한 메시지가 robot_status·battery를 함께 기록하고 기한(2초) 뒤 둘 다 단절이 된다."""
    robots = [Robot('r1', 'R1', ''), Robot('r2', 'R2', '/r2')]
    mons = {'r1': _monitor(), 'r2': _monitor()}
    value = status_value(make_msg())
    mons['r1'].received('robot_status', 10.0, 1000.0, value)
    mons['r1'].received('battery', 10.0, 1000.0, value['battery'])
    shared = InputMonitor({n: (label, 2.0) for n, label in SHARED_INPUTS.items()})
    tracker = RequestTracker(3.0, 10.0)

    st = build_state(robots, shared, mons, tracker, [], 11.0, 1001.0)
    r1, r2 = st['robots']['r1']['inputs'], st['robots']['r2']['inputs']
    assert r1['robot_status']['status'] == 'ok' and r1['battery']['status'] == 'ok'
    assert r1['robot_status']['value']['nav']['label'] == '이동 중'
    assert r1['battery']['value']['percent'] == 72.5
    # r2는 그대로 수신 전 (R10)
    assert r2['robot_status']['status'] == 'never' and r2['battery']['status'] == 'never'
    json.dumps(st, allow_nan=False)

    st = build_state(robots, shared, mons, tracker, [], 12.5, 1002.5)
    r1 = st['robots']['r1']['inputs']
    assert r1['robot_status']['status'] == 'stale' and r1['battery']['status'] == 'stale'
    assert r1['robot_status']['value']['pose']['x'] == 1.5   # 마지막 값은 남고 단절로 구분된다
    assert {'kind': 'input_stale', 'robot_id': 'r1'}.items() <= st['attention'][0].items()
