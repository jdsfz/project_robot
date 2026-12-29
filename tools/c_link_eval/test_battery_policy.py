"""battery_policy 시험. 숫자는 시험용 잠정값이다 (C 임의, 다른 파트 미합의, 팀이 정한 값이 아님)."""

from pathlib import Path
import sys

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from battery_policy import battery_verdict  # noqa: E402,I100

# 시험용 잠정값: job = 복귀를 뺀 임무 한 번 25 %, reserve = 복귀에 드는 양 12 %, 대기 중 60 초에 1 %.
# 요구량은 대기가 없으면 0.25 + 0.12 = 0.37, 60 초 기다리면 0.38. 도착 뒤 남길 여유분은 미정이라 없다.
POLICY = {'job': 0.25, 'reserve': 0.12, 'idle_per_sec': 0.01 / 60, 'wait_sec': 0}
NAN, INF = float('nan'), float('inf')


def verdict(battery, **change):
    return battery_verdict(battery, **(POLICY | change))


@pytest.mark.parametrize('battery,expected', [
    (1.0, 'ready'), (0.5, 'ready'), (0.37, 'ready'),        # 요구량 0.37 과 같으면 ready (남는 양 0)
    (0.3700001, 'ready'), (0.3699999, 'charge'), (0.2, 'charge'), (0.0, 'charge'), (0, 'charge'),
    (1, 'ready')])
def test_ready_or_charge_at_the_boundary(battery, expected):
    assert verdict(battery) == expected


@pytest.mark.parametrize('job,reserve,battery', [
    (0.1, 0.2, 0.3), (0.7, 0.1, 0.8), (0.15, 0.15, 0.3), (0.58, 0.12, 0.7), (0.06, 0.01, 0.07)])
def test_the_boundary_is_decimal_not_binary(job, reserve, battery):
    assert 0.1 + 0.2 != 0.3 and 0.7 + 0.1 != 0.8        # float 합으로 비교하면 어긋나는 경우
    assert verdict(battery, job=job, reserve=reserve) == 'ready'
    assert verdict(battery - 1e-9, job=job, reserve=reserve) == 'charge'


@pytest.mark.parametrize('wait_sec,battery,expected', [
    (0, 0.37, 'ready'), (60, 0.37, 'charge'), (60, 0.38, 'ready'), (600, 0.46, 'charge'),
    (600, 0.47, 'ready'), (3780, 1.0, 'ready'), (3781, 1.0, 'infeasible')])
def test_waiting_costs_battery(wait_sec, battery, expected):
    assert verdict(battery, wait_sec=wait_sec) == expected


def test_idle_rate_and_wait_multiply():
    assert verdict(0.5, idle_per_sec=0.001, wait_sec=130) == 'ready'        # 0.37 + 0.13
    assert verdict(0.5, idle_per_sec=0.001, wait_sec=131) == 'charge'
    assert verdict(0.37, idle_per_sec=0.5, wait_sec=0) == 'ready'
    assert verdict(0.37, idle_per_sec=0, wait_sec=10**6) == 'ready'


@pytest.mark.parametrize('change,expected', [
    ({'job': 0.88}, 'ready'),                   # 요구량이 정확히 1: 가득 차 있으면 된다
    ({'job': 0.8800001}, 'infeasible'), ({'job': 1.5}, 'infeasible'),
    ({'reserve': 0.76}, 'infeasible'), ({'job': 0.5, 'reserve': 0.5}, 'ready'),
    ({'job': 0.0, 'reserve': 0.0}, 'ready')])
def test_a_need_above_a_full_battery_is_infeasible(change, expected):
    assert verdict(1.0, **change) == expected
    if expected == 'infeasible':        # 잔량과 무관하다. 충전하라고 하지 않는다
        assert {verdict(b, **change) for b in (0.0, 0.5, None, NAN, 7)} == {'infeasible'}
    else:
        assert verdict(0.99, **change) in ('charge', 'ready')


@pytest.mark.parametrize('battery', [None, NAN, INF, -INF, -0.01, 1.01, 37, 37.0, '0.5', True,
                                     False, [0.5], b'1'])
def test_an_unknown_battery_is_never_ready(battery):
    assert verdict(battery) == 'unknown'


@pytest.mark.parametrize('name', sorted(POLICY))
@pytest.mark.parametrize('value', [None, NAN, INF, -INF, -0.001, -1, '0.1', True, False, [0.1]])
def test_an_unset_or_abnormal_policy_value_is_unknown(name, value):
    for battery in (1.0, 0.0, None):
        assert verdict(battery, **{name: value}) == 'unknown'


HUGE = [10**400, -10**400, 10**19, 1e308, -1e308, 1.7976931348623157e308]


@pytest.mark.parametrize('value', HUGE)
def test_a_huge_number_raises_nothing(value):
    """math.isfinite(10**400) 은 OverflowError 다. 큰 정수도 예외 없이 같은 규칙으로 판정한다."""
    assert verdict(value) == 'unknown'                      # 잔량은 0..1 밖
    for name in POLICY:
        for battery in (1.0, 0.0, None, value):
            found = verdict(battery, **({'wait_sec': 1} | {name: value}))   # 대기 0 초면 곱이 0
            assert found == ('unknown' if value < 0 else 'infeasible'), (name, battery)
    assert verdict(1.0, idle_per_sec=0, wait_sec=abs(value)) == 'ready'     # 0 × 큰 수 = 0
    assert verdict(1.0, idle_per_sec=abs(value), wait_sec=abs(value)) == 'infeasible'


def test_integers_compare_exactly():
    assert verdict(1, job=1, reserve=0) == 'ready' and verdict(0, job=0, reserve=0) == 'ready'
    assert verdict(1, job=1, reserve=0, idle_per_sec=1, wait_sec=1) == 'infeasible'
    assert verdict(2**53 + 1) == 'unknown' and verdict(1, job=2**53 + 1) == 'infeasible'
    assert verdict(True, job=0, reserve=0) == 'unknown'     # bool 은 여전히 수가 아니다
    assert verdict(1, job=False, reserve=0) == 'unknown'


def test_every_policy_value_is_required_and_keyword_only():
    with pytest.raises(TypeError):
        battery_verdict(1.0)
    with pytest.raises(TypeError):
        battery_verdict(1.0, 0.25, 0.12, 0.0, 0.0)
    for name in POLICY:
        with pytest.raises(TypeError):
            battery_verdict(1.0, **{k: v for k, v in POLICY.items() if k != name})


def test_only_the_four_answers_and_ready_only_when_enough():
    values = [None, NAN, -1, 0, 0.1, 0.37, 0.5, 1, 2]
    for battery in values:
        for job in values:
            for wait_sec in values:
                found = verdict(battery, job=job, wait_sec=wait_sec)
                assert found in ('ready', 'charge', 'unknown', 'infeasible')
                if found == 'ready':
                    assert 0 <= battery <= 1
                    assert battery + 1e-9 >= job + 0.12 + wait_sec * 0.01 / 60


def test_same_scale_as_c_and_pure_policy():
    """C 의 a_link.readiness 는 percent / 100 을 쓴다. 공통 정책은 ROS와 무관하다."""
    assert verdict(37.0 / 100) == 'ready' and verdict(36.9 / 100) == 'charge'
    source = HERE.parents[1] / 'src/robot_mission/robot_mission/p1_battery_policy.py'
    text = source.read_text(encoding='utf-8')
    imports = [line for line in text.splitlines() if line.startswith(('import ', 'from '))]
    assert imports == ['from fractions import Fraction', 'import math']
    for number in ('0.25', '0.12', '25', '12'):         # 잠정값은 시험에만 둔다
        assert number not in text
