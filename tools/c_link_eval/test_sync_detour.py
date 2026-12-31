import math
from types import SimpleNamespace

import pytest

from hil_receiver import ZERO
from sync_detour import Detour, candidates, points
from sync_trial import peer


def lidar():
    return SimpleNamespace(angle_min=-math.pi, angle_increment=math.tau/359,
                           ranges=[3.]*360, range_min=.12, range_max=8.)


def test_corridor():
    assert set(candidates([(.35, 0.)])) == {'left', 'right'}
    assert set(candidates([(.35, 0.), (.05, .65)])) == {'right'}
    assert not candidates([(.35, 0.), (.05, .65), (.6, -1.)])
    for v in (math.nan, -math.inf, .01):
        scan = lidar()
        scan.ranges[20] = v
        with pytest.raises(ValueError):
            points(scan)


def step(plan, now, scan, y=0., x=.33, reason=0):
    return plan.step_scene(now, x, y, 0., ZERO, ZERO, reason, 1., scan, 1.)


def waiting(speed=.06):
    plan = Detour(speed=speed)
    scan = lidar()
    scan.ranges[180] = .34
    step(plan, 0, scan)
    plan._enter('approach', 0.)
    assert step(plan, .1, scan)['phase'] == 'thinking'
    plan.info.update(choice='waiting', options={'left':1.05,'right':1.05})
    for i in range(2,8):
        assert step(plan,i/10,scan)['cmd'] == ZERO
    return plan, scan


@pytest.mark.parametrize('choice,sign', [('left',1),('right',-1)])
@pytest.mark.parametrize('speed', [.04, .06])
def test_bypass_and_stop(choice,sign,speed):
    p,s = waiting(speed)
    p.answer = choice, .1
    assert step(p,.8,s)['cmd'] == ZERO
    x, y, yaw, velocity = .33, 0., 0., ZERO
    phases = set()
    for i in range(9,1000):
        result = p.step_scene(i/10,x,y,yaw,velocity,velocity,0,1.,lidar(),1.)
        phases.add(result['phase'])
        velocity = result['cmd']
        vx,vy,w = velocity
        assert vy == 0 and vx in (0.,speed) and not (vx and w)
        if result['phase'] == 'cross':
            assert abs(yaw-sign*math.pi/2) < .02
        yaw += .1*w
        x += .1*vx*math.cos(yaw)
        y += .1*vx*math.sin(yaw)
        if p.done:
            break
    assert {'turn_out','cross','turn_back','bypass','finish'} <= phases
    assert p.done and not p.fault and velocity == ZERO
    assert abs(yaw)<.02 and abs(y-sign*1.05)<.03 and x>1.37


def test_new_blockage_or_unsafe_choice():
    for answer in [('hold',1),('forward',1),('left',16),('error',1),('left',1)]:
        p,s = waiting()
        p.answer = answer
        s.ranges[270] = .6
        assert step(p,.8,s)['cmd'] == ZERO
        assert p.fault
    p,s = waiting()
    p.answer = 'right',1
    step(p,.8,s)
    s.ranges[90] = .17
    assert step(p,.9,s)['cmd'] == ZERO
    assert p.fault == 'clearance'


def test_no_driver_or_operational_domain(monkeypatch):
    for domain,output in [('40',None),('219',None),('154',object())]:
        monkeypatch.setenv('ROS_DOMAIN_ID',domain)
        with pytest.raises(RuntimeError,match='simulation only'):
            peer(output,detour=True)


def test_reduced_speed_and_detour_lease():
    p = Detour(speed=.04)
    s = lidar()
    step(p, 0., s)
    p._enter('approach', 0.)
    assert step(p, .1, s)['cmd'] == (.04, 0., 0.)
    p.sign, p.stop_x = -1, .33
    p._enter('turn_out', .1)
    assert step(p, .2, s)['cmd'] == (0., 0., -.2)
    p._enter('bypass', .2)
    assert step(p, .3, s, -1.05)['cmd'] == (.04, 0., 0.)
    assert step(p, .58, s, -1.05)['cmd'] == (.04, 0., 0.)
    assert step(p, .931, s, -1.05)['cmd'] == ZERO
    assert p.fault == 'clock_or_lease'
    with pytest.raises(ValueError):
        Detour(speed=.08)


def test_turn_requires_heading_feedback():
    p, s = waiting(.04)
    p.answer = 'left', .1
    step(p,.8,s)
    for i in range(9,131):
        cmd = step(p,i/10,s)['cmd']
        assert cmd[:2] == ZERO[:2]
    assert p.fault == 'turn_drift' and cmd == ZERO
