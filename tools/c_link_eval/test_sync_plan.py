"""Synthetic observations only. No ROS graph or device access."""
import math

import pytest

from sync_plan import Plan, ZERO


def test_complete_run():
    plan = Plan()
    x, vel, reason = 3., ZERO, 0
    phases = []
    for tick in range(350):
        x += vel[0] * .1
        result = plan.step(tick / 10, x, vel, vel, reason, .20)
        phase = result['phase']
        if not phases or phases[-1] != phase:
            phases.append(phase)
        vel = result['cmd']
        reason = 2 if result['estop'] else 0
        if phase == 'estop':
            assert reason == 2 and vel == ZERO
        if result['done']:
            break
    assert phases == ['ready', 'forward', 'stop', 'left', 'stop_left', 'right', 'estop']
    assert not plan.fault and result['done']
    assert plan.step(50, x, ZERO, ZERO, 0, 1.) == result


@pytest.mark.parametrize('change', [
    dict(now=.25), dict(now=-.1), dict(now=0.), dict(now=math.nan),
    dict(battery_fraction=None), dict(battery_fraction=math.nan), dict(battery_fraction=.199),
    dict(battery_fraction=1.1), dict(odom_x=math.inf), dict(odom_velocity_tuple=(0., 0., .36)),
    dict(safe_tuple=(.081,0.,0.)), dict(safe_tuple=(0.,0.)), dict(reason_int=2),
    dict(reason_int=1), dict(reason_int=False), dict(odom_velocity_tuple=(.01,0.,0.))])
def test_fault_is_terminal(change):
    plan = Plan()
    plan.step(0., 0., ZERO, ZERO, 0, 1.)
    inputs = dict(now=.1, odom_x=0., odom_velocity_tuple=ZERO, safe_tuple=ZERO,
                  reason_int=0, battery_fraction=.8)
    result = plan.step(**(inputs | change))
    assert result['phase'] == 'fault' and result['cmd'] == ZERO and result['done']
    assert plan.fault and plan.step(.2, 0., ZERO, ZERO, 0, .8) == result


@pytest.mark.parametrize('fault, expected', [('stalled', 'timeout'), ('no_stop', 'stop_not_held'),
                                             ('no_turn', 'turn_not_observed'),
                                             ('no_estop', 'stop_not_held'),
                                             ('obstacle', 'safety_3')])
def test_failed_motion(fault, expected):
    plan = Plan()
    x, vel = 0., ZERO
    for tick in range(360):
        if fault == 'stalled' or (fault == 'no_turn' and plan.phase == 'left'):
            vel = ZERO
        if fault == 'no_stop' and plan.phase == 'stop':
            vel = (.004, 0., 0.)
        x += vel[0] * .1
        reason = 2 if plan.estop and fault != 'no_estop' else 0
        if fault == 'obstacle' and plan.phase == 'forward':
            reason = 3
        result = plan.step(tick/10, x, vel, vel, reason, .9)
        vel = result['cmd']
        if result['done']:
            break
    assert plan.fault == expected and vel == ZERO
    if fault == 'no_estop':
        assert result['estop']
