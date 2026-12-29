"""mission_queue 시험. 오프라인 모델만 돌린다 (ROS·DB·이동 명령 없음)."""

from pathlib import Path
import sys
from types import SimpleNamespace as NS

import pytest

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[1] / 'src' / 'robot_mission')]

from battery_policy import battery_verdict  # noqa: E402,I100
from mission_queue import DROPPED_KEPT, MissionQueue  # noqa: E402
from robot_mission import dispatch  # noqa: E402

SEC = 1_000_000_000
T0 = 100 * SEC
A, B, C = (('cam', 's1', n) for n in (1, 2, 3))


def ready(target):
    return []


def filled(*targets, capacity=5):
    q = MissionQueue(capacity=capacity, ttl_ns=10 * SEC)
    for target in targets:
        assert q.add(target, now=T0) == ''
    return q


def test_first_in_first_out_one_at_a_time():
    q, order = filled(A, B, C), []
    while q.waiting:
        target, reasons = q.take(ready, now=T0)
        assert reasons == [] and q.active == target
        assert q.take(ready, now=T0) == (None, ['active_mission'])
        assert q.finish(target)
        order.append(target)
    assert order == [A, B, C]
    assert q.take(ready, now=T0) == (None, ['empty'])


def test_a_duplicate_keeps_its_place_and_lives_longer():
    q = filled(A, B)
    assert q.add(A, now=T0 + 6 * SEC) == 'duplicate'
    assert q.waiting == (A, B)
    q.add(C, now=T0 + 10 * SEC)                 # B 는 만료, 다시 본 A 는 남는다
    assert q.waiting == (A, C) and list(q.dropped) == [(B, 'expired')]


def test_the_same_track_number_elsewhere_is_another_target():
    q = filled(A)
    assert q.add(('cam2', 's1', 1), now=T0) == q.add(('cam', 's2', 1), now=T0) == ''
    assert len(q.waiting) == 3


@pytest.mark.parametrize('after,expected', [
    (10 * SEC - 1, (A, [])), (10 * SEC, (None, ['empty'])), (99 * SEC, (None, ['empty']))])
def test_expiry_limit_is_checked_before_the_approval(after, expected):
    q, asked = filled(A), []
    assert q.take(lambda t: asked.append(t) or [], now=T0 + after) == expected
    assert asked == [t for t in expected[:1] if t]          # 만료된 대상은 묻지도 않는다


def test_the_active_target_is_refused_until_it_is_finished_and_never_expires():
    q = filled(A, B)
    q.take(ready, now=T0)
    assert q.add(A, now=T0 + 60 * SEC) == 'active' and q.active == A
    assert not q.finish(B) and not q.finish(None) and q.active == A
    assert q.finish(A) and not q.finish(A)
    assert q.add(A, now=T0 + 60 * SEC) == ''


def test_cancel_only_touches_the_waiting():
    q = filled(A, B, C)
    assert q.cancel(B) and not q.cancel(B)
    assert q.waiting == (A, C)
    q.take(ready, now=T0)
    assert not q.cancel(A) and q.active == A
    assert q.add(B, now=T0) == '' and q.waiting == (C, B)   # 다시 넣으면 맨 뒤


def test_a_replaced_session_is_dropped_and_stays_out():
    other = ('cam2', 's1', 1)
    q = filled(A, B, other, C)
    q.take(ready, now=T0)
    q.replace_session('cam', 's1')                          # 같은 세션이면 그대로
    assert q.waiting == (B, other, C)
    q.replace_session('cam', 's2')
    assert q.waiting == (other,) and q.active == A
    assert list(q.dropped) == [(B, 'session_replaced'), (C, 'session_replaced')]
    assert q.add(B, now=T0) == 'old_session'                # 늦게 온 이전 세션 관측
    assert q.add(('cam', 's2', 2), now=T0) == ''


@pytest.mark.parametrize('call', ['add', 'take'])
def test_a_clock_reversal_drops_the_waiting_only(call):
    q, asked = filled(A, B), []
    q.take(ready, now=T0)
    q.finish(A) if call == 'take' else None
    q.add(C, now=T0)
    if call == 'add':
        assert q.add(C, now=T0 - 1) == 'clock_reversed' and q.active == A
    else:
        assert q.take(asked.append, now=T0 - 1) == (None, ['clock_reversed']) and not asked
    assert q.waiting == ()
    assert list(q.dropped) == [(B, 'clock_reversed'), (C, 'clock_reversed')]
    assert q.add(C, now=T0 - 1) == ''                       # 새 시계로 이어 간다


@pytest.mark.parametrize('now', [0, -1, None, True, 1.5, float('nan')])
def test_an_unusable_clock_changes_nothing(now):
    q = filled(A)
    assert q.add(B, now=now) == 'clock_invalid'
    assert q.take(ready, now=now) == (None, ['clock_invalid'])
    assert q.waiting == (A,) and q.active is None


def test_capacity_refuses_the_new_one():
    q = filled(A, B, capacity=2)
    assert q.add(C, now=T0) == 'full' and q.add(A, now=T0) == 'duplicate'
    assert q.waiting == (A, B)
    q.take(ready, now=T0)                                   # 진행 중은 자리를 쓰지 않는다
    assert q.add(C, now=T0) == ''
    assert q.add(A, now=T0 + 10 * SEC) == 'active'          # 만료가 자리를 비운다
    assert q.waiting == ()


def test_a_held_head_is_not_overtaken():
    q, asked = filled(A, B), []

    def only_b(target):
        asked.append(target)
        return [] if target == B else ['target', 'robot_ready']
    for _ in range(3):
        assert q.take(only_b, now=T0) == (None, ['target', 'robot_ready'])
    assert asked == [A] * 3 and q.waiting == (A, B) and q.active is None


def test_a_broken_check_approves_nothing():
    q = filled(A, B)

    def crash(target):
        raise RuntimeError('no input')
    with pytest.raises(RuntimeError):
        q.take(crash, now=T0)
    for result in (None, True, ''):
        with pytest.raises(TypeError):
            q.take(lambda t, result=result: result, now=T0)
    assert q.waiting == (A, B) and q.active is None


def test_a_target_cancelled_during_the_check_is_not_approved():
    q = filled(A, B)
    assert q.take(lambda t: [] if q.cancel(t) else ['?'], now=T0) == (None, ['queue_changed'])
    assert q.waiting == (B,) and q.active is None


@pytest.mark.parametrize('target', [
    None, ('cam', 's1'), ['cam', 's1', 1], ('', 's1', 1), ('cam', ' ', 1), ('cam', 's1', -1),
    ('cam', 's1', True), ('cam', 's1', '1')])
def test_invalid_targets(target):
    q = filled()
    assert q.add(target, now=T0) == 'invalid_target' and q.waiting == ()


def test_invalid_settings_and_sessions():
    for bad in ({'capacity': 0}, {'ttl_ns': 0}, {'capacity': True}, {'ttl_ns': 1.5}):
        with pytest.raises(ValueError):
            MissionQueue(**({'capacity': 1, 'ttl_ns': 1} | bad))
    with pytest.raises(ValueError):
        filled().replace_session('cam', '')


def test_the_drop_record_is_bounded():
    q = filled()
    for i in range(DROPPED_KEPT + 5):
        q.add(('cam', 's1', i), now=T0 + 10 * SEC * i)
    assert len(q.dropped) == DROPPED_KEPT


def test_low_battery_holds_the_head_until_it_is_enough():
    """통합 예: C 의 실제 출동 조건(dispatch.unmet)으로 선두를 다시 본다. 배터리는 0..1, 값은 시험용."""
    settings = dispatch.Settings(min_battery=0.2, response_timeout_ns=SEC, stop_timeout_ns=SEC,
                                 frame_timeout_ns=SEC)
    helmet = NS(state=dispatch.PPE_NOT_WORN, confirmed_state=dispatch.PPE_NOT_WORN)
    q = filled(A, B)

    def attempt(battery, now):
        inputs = dispatch.Inputs(
            source=A[:2], source_ok=True, handover_point='h1', map_version='m1', loaded=True,
            sensors_ok=True, battery=battery, robot_ready=True, robot_session='a1',
            robot_stamp_ns=now)
        return q.take(lambda target: dispatch.unmet(
            NS(helmet=helmet), target, inputs, settings, now=now, freshness_ns=SEC, auto=False),
            now=now)

    assert attempt(0.12, T0) == (None, ['battery_low'])
    assert attempt(None, T0 + SEC) == (None, ['battery_unknown'])
    assert q.waiting == (A, B)                              # 순서도 대상도 그대로
    assert attempt(0.2, T0 + 2 * SEC) == (A, [])
    assert attempt(0.9, T0 + 3 * SEC) == (None, ['active_mission'])
    q.finish(A)
    assert attempt(0.12, T0 + 4 * SEC) == (None, ['battery_low'])   # B 도 자기 차례에 다시 본다
    assert attempt(0.9, T0 + 10 * SEC) == (None, ['empty'])        # 보류 중에도 만료된다


def test_battery_policy_holds_the_head_and_keeps_the_order():
    """
    통합 예: battery_policy.battery_verdict 로 선두를 다시 본다. 잔량은 0..1, 값은 시험용.

    임무 0.25 + 복귀 소모 0.12(인자 reserve) = 0.37, 대기 60 s 에 0.01. wait_sec 은 앞으로 출발까지 기다릴 시간이다.
    이미 기다리며 쓴 양은 잔량에 나타나 있으므로 다시 더하지 않는다.
    """
    q, asked = filled(A, B, C), []

    def attempt(battery, wait_sec=0):
        def check(target):
            asked.append(target)
            verdict = battery_verdict(battery, job=0.25, reserve=0.12, idle_per_sec=0.01 / 60,
                                      wait_sec=wait_sec)
            return [] if verdict == 'ready' else ['battery_' + verdict]
        return q.take(check, now=T0)

    for battery, wait_sec, reason in (
            (0.3699, 0, 'battery_charge'),
            (0.37, 60, 'battery_charge'),                   # 대기 소모까지 0.38 이 필요
            (None, 0, 'battery_unknown'), (float('nan'), 0, 'battery_unknown'),
            (37.0, 0, 'battery_unknown'),                   # 백분율을 그대로 넣은 단위 실수
            (1.0, 3781, 'battery_infeasible')):             # 가득 차도 모자란다
        assert attempt(battery, wait_sec) == (None, [reason])
        assert q.waiting == (A, B, C) and q.active is None
    assert set(asked) == {A}                                # 뒤 대상은 묻지도 않았다

    assert attempt(0.38, 60) == (A, [])                     # 대기 소모를 더해도 정확히 충족
    q.finish(A)
    assert attempt(0.3699) == (None, ['battery_charge'])    # 다음 대상도 자기 차례에 다시 본다
    assert attempt(0.37) == (B, [])                         # 정확히 37 %
    q.finish(B)
    assert attempt(0.9) == (C, []) and q.waiting == ()
