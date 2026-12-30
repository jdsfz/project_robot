"""hil_gate 단위시험. 가짜 시각과 값만 쓴다 (실물·ROS·네트워크 없음)."""
import math

from hil_gate import Gate
from hil_receiver import LIMIT, ZERO
import pytest

SPEED = (.05, .02, .2)
STAMPED = ('clock', 'odom')
# hil_gate.target 의 만료 시간을 따로 적어 둔다: 값이 바뀌면 이 시험이 실패한다 (C 임의, 다른 파트 미합의)
TTL = {'clock': .25, 'odom': .25, 'safe': .25, 'reason': .25,
       'image': .8, 'info': .8, 'scan': .8, 'map': 8.}


def feed(gate, now, sim=None, skip=()):
    """모든 입력을 now 에 한 번씩 넣는다. 시뮬 시각은 기본으로 now 와 같다."""
    for name in TTL:
        if name not in skip:
            stamp = (now if sim is None else sim) if name in STAMPED else None
            gate.update(name, now, stamp)


@pytest.fixture
def gate():
    """배속 1로 정상 입력을 받아 SPEED 로 움직이는 중인 Gate (현재 시각 10.2)."""
    g = Gate()
    g.safe = g.odom = SPEED
    feed(g, 9.9)
    feed(g, 10.2)
    assert g.target(10.2, True) == pytest.approx(SPEED) and g.fault == ''
    return g


def assert_latched(gate, fault):
    """입력이 모두 정상으로 돌아와도 정지가 풀리지 않고 첫 원인이 남는다."""
    gate.reason, gate.safe, gate.odom = 0, SPEED, SPEED
    for now in (20., 20.2, 20.4):
        feed(gate, now)
        assert gate.target(now, True) == ZERO
        assert gate.target(now, False) == ZERO
    assert gate.fault == fault


def test_nothing_received_is_zero():
    assert Gate().target(10., False) == ZERO
    g = Gate()
    assert g.target(10., True) == ZERO and g.fault == 'stale_clock'


# ---- stale

@pytest.mark.parametrize('name', TTL)
def test_each_stale_input_stops_and_latches(gate, name):
    last, edge = 10.2, 10.2 + TTL[name]
    for now in (edge - .01, edge + .01):
        # 나머지 입력은 최신으로 두고 name 하나만 10.2 에 멈춘다
        feed(gate, now, skip=(name,))
        assert gate.seen[name] == last
        moving = gate.target(now, True) != ZERO
        # 시계가 멈추면 배속 갱신도 없으므로 앞 구간은 그대로 움직인다
        assert moving == (now < edge)
    assert gate.fault == 'stale_' + name
    assert_latched(gate, 'stale_' + name)


@pytest.mark.parametrize('name', STAMPED)
def test_repeated_stamp_does_not_refresh_the_input(gate, name):
    """메시지는 계속 와도 시각표가 그대로면 멈춘 입력이다."""
    for now in (10.3, 10.4, 10.5):
        feed(gate, now, skip=(name,))
        gate.update(name, now, 10.2)
    assert gate.seen[name] == 10.2
    assert gate.target(10.5, True) == ZERO and gate.fault == 'stale_' + name


def test_stale_while_inactive_is_zero_without_a_fault(gate):
    assert gate.target(30., False) == ZERO and gate.fault == ''


# ---- rewind

@pytest.mark.parametrize('name', STAMPED)
@pytest.mark.parametrize('stamp', [10.1, -1., math.nan, math.inf, -math.inf])
def test_rewound_or_non_finite_stamp_latches(gate, name, stamp):
    gate.update(name, 10.21, stamp)
    assert gate.fault == 'rewind_' + name
    assert gate.stamps[name] == 10.2 and gate.seen[name] == 10.2
    assert gate.target(10.21, True) == ZERO
    assert_latched(gate, 'rewind_' + name)


# ---- stop

@pytest.mark.parametrize('reason', [1, 2, 3])
def test_stop_reason_while_active_latches(gate, reason):
    gate.reason = reason
    assert gate.target(10.2, True) == ZERO
    assert_latched(gate, f'safety_{reason}')


def test_only_estop_latches_while_inactive(gate):
    gate.reason = 1
    assert gate.target(10.2, False) == ZERO and gate.fault == ''
    gate.reason = 0
    assert gate.target(10.2, True) == pytest.approx(SPEED)
    gate.reason = 2
    assert gate.target(10.2, False) == ZERO
    assert_latched(gate, 'safety_2')


def test_inactive_is_zero_without_a_fault(gate):
    assert gate.target(10.2, False) == ZERO and gate.fault == ''


# ---- NaN, 범위 밖

@pytest.mark.parametrize('source', ['safe', 'odom'])
@pytest.mark.parametrize('axis', range(3))
@pytest.mark.parametrize('bad', [math.nan, math.inf, -math.inf, 'over', 'under'])
def test_invalid_velocity_latches(gate, source, axis, bad):
    value = {'over': LIMIT[axis] + .001, 'under': -LIMIT[axis] - .001}.get(bad, bad)
    velocity = list(SPEED)
    velocity[axis] = value
    setattr(gate, source, tuple(velocity))
    assert gate.target(10.2, True) == ZERO
    assert_latched(gate, 'invalid_velocity')


def test_values_at_the_limit_are_allowed(gate):
    for limit in (LIMIT, tuple(-v for v in LIMIT)):
        gate.safe = gate.odom = limit
        assert gate.target(10.2, True) == pytest.approx(limit) and gate.fault == ''


# ---- 정지 후 재개, 출력 크기

def test_first_fault_is_kept_when_another_follows(gate):
    gate.reason = 2
    gate.target(10.2, True)
    gate.reason, gate.safe = 0, (math.nan, 0., 0.)
    assert gate.target(99., True) == ZERO and gate.fault == 'safety_2'


def test_no_catch_up_after_a_stop_command(gate):
    gate.safe = ZERO                      # 정지 명령: 오도메트리에 속도가 남아도 0
    assert gate.target(10.2, True) == ZERO
    gate.safe, gate.odom = SPEED, ZERO    # 명령만 있고 시뮬 로봇이 서 있으면 0
    assert gate.target(10.2, True) == ZERO
    assert gate.fault == ''


def test_output_never_exceeds_either_input_and_drops_opposite_motion(gate):
    gate.safe, gate.odom = (.05, .03, .1), (.02, -.03, .3)
    assert gate.target(10.2, True) == pytest.approx((.02, 0., .1))


def test_speed_follows_sim_rate_but_is_capped_at_real_time(gate):
    feed(gate, 10.5, sim=10.35)           # 벽시계 0.3초에 시뮬 0.15초
    assert gate.rate == pytest.approx(.5)
    assert gate.target(10.5, True) == pytest.approx(tuple(v / 2 for v in SPEED))
    feed(gate, 10.8, sim=11.85)           # 밀린 시뮬이 5배속으로 따라잡아도 1배
    assert gate.rate == 1. and gate.target(10.8, True) == pytest.approx(SPEED)
