import math

import pytest
import gazebo_loop as link
from sync_trial import Trace, Trial


def test_onboard_only():
    assert set(link.INPUT) - set(link.SYNC_INPUT) == {'/cctv/image_raw', '/cctv/camera_info'}
    assert all('cctv' not in str(row) for row in link.inputs(link.SYNC_INPUT))
    assert '/camera/image_raw' in link.SYNC_INPUT
    assert len(link.inputs()) == len(link.INPUT)


def test_distance_and_turns():
    trace = Trace([.03, .0586, .0679])
    a = trace.sample(1., 0., 0., (.06, 0., 0.))
    b = trace.sample(2., .06, 0., (0., 0., .2))
    c = trace.sample(3., 0., 0., (0., 0., 0.))
    assert a['turns'] == [0.]*4
    assert b['turns'] == pytest.approx([2/math.tau]*4)
    assert c['distance'] == .12 and c['displacement'] == 0
    assert c['turns'][0] > c['signed_turns'][0]
    assert c['turns'][2] == c['signed_turns'][2]
    assert c['physical_turns'] is None


def test_trial_rejects_missing_input_and_overheat():
    trial = Trial()
    with pytest.raises(RuntimeError, match='temperature'):
        trial.process({}, 0., 65.)
    with pytest.raises(ValueError, match='unexpected'):
        trial.process({}, 0., 50.)


def test_follow_requires_gazebo_motion_and_limits():
    from hil_gate import follow
    from hil_receiver import ZERO
    demand = (.06, 0., 0.)
    assert follow(ZERO, demand, 1.) == ZERO
    assert follow(demand, ZERO, 1.) == ZERO
    assert follow((-.06, 0., 0.), demand, 1.) == ZERO
    assert follow((.04, 0., .01), demand, .8) == pytest.approx((.032, 0., 0.))


def test_hil_guard_rejects_field_domain(monkeypatch):
    import sync_hil
    monkeypatch.setenv('ROS_DOMAIN_ID', '40')
    with pytest.raises(RuntimeError):
        sync_hil.launch('lifted')
    with pytest.raises(RuntimeError):
        with sync_hil.stack('lifted'):
            pytest.fail('may never enter')


def test_sync_transfer_is_lossless_and_bounded():
    sample = {'/scan': 'aaa' * 4000, '/clock': 'a'}
    data = link.sync_payload(sample)
    assert len(data) < len(sample['/scan'])
    assert link.sync_samples(data) == sample
    with pytest.raises(ValueError):
        link.sync_samples(data[:-4])


def test_raw_receipt_expiry():
    now = [10000.]
    samples = link.Samples({'/clock': link.Clock}, clock=lambda: now[0])
    stamp = link.Clock()
    samples.add('/clock', stamp)
    now[0] += .251
    samples.add('/clock', stamp)
    assert samples.missing(now[0]) == ['/clock']


def test_raw_response_expires_before_slow_timer(monkeypatch):
    import json
    from types import SimpleNamespace
    from hil_receiver import LIMIT
    raw = [10000.]
    monkeypatch.setattr(link, 'raw_clock', lambda: raw[0])
    monkeypatch.setattr(link.rclpy, 'ok', lambda: True)
    sent = []
    monkeypatch.setattr(link, 'send', lambda pipe, *args: sent.append(pipe))
    samples = SimpleNamespace(pending={'/clock','/odom'}, stamps={'/clock':1},
                              pack=lambda:{}, missing=lambda _:[])
    def reply(*args):
        raw[0] += .251
        return json.dumps(dict(seq=1, reason=0, safe=[0,0,0], rx_ns=samples.stamps, sync={}))
    with pytest.raises(TimeoutError, match='late safety'):
        link.run(None,samples,SimpleNamespace(stdin='peer'),
                 SimpleNamespace(pending=lambda:True,read=reply),LIMIT,2.,'sink',
                 SimpleNamespace(topic_info=lambda _:([1],[1])),sync=True)
    assert sent == ['peer']


def test_detour_lease_is_independent_of_hil_and_sensor_age():
    from hil_receiver import LEASE
    assert link.sync_profile(True) == (.350, {'ready':'detour-1', 'lease_ms':350})
    assert link.sync_profile(False) == (.250, {'ready':'sync-1'})
    assert link.sync_profile(False, 'mock') == (.350, {'ready':'mock-1', 'lease_ms':350})
    with pytest.raises(ValueError):
        link.sync_profile(True, 'mock')
    assert link.sync_profile(False, 'lifted') == (.350, {'ready':'lifted-1','lease_ms':350})
    with pytest.raises(ValueError):
        link.sync_profile(True,'lifted')
    assert LEASE == link.FAST == .250
    assert link.SLOW == .8


@pytest.mark.parametrize('delay,admit', [(.325, True), (.350, False)])
def test_detour_raw_deadline(monkeypatch,delay,admit):
    import json
    from types import SimpleNamespace
    from hil_receiver import LIMIT
    raw = [0.]
    monkeypatch.setattr(link, 'raw_clock', lambda: raw[0])
    monkeypatch.setattr(link.rclpy, 'ok', lambda: True)
    sent = []
    monkeypatch.setattr(link, 'send', lambda pipe, *args: sent.append(pipe))
    samples = SimpleNamespace(pending={'/clock','/odom'}, stamps={'/clock':1},
                              pack=lambda:{}, missing=lambda _:[])
    def reply(*args):
        raw[0] += delay
        return json.dumps(dict(seq=1,reason=0,safe=[0,0,0],rx_ns=samples.stamps,
                               sync=dict(done=True,fault='')))
    def run():
        link.run(None,samples,SimpleNamespace(stdin='peer'),
                 SimpleNamespace(pending=lambda:True,read=reply),LIMIT,2.,'sink',
                 SimpleNamespace(topic_info=lambda _:([1],[1])),sync=True,detour=True)
    if admit:
        run()
        assert sent == ['peer','sink']
    else:
        with pytest.raises(TimeoutError, match='late safety'):
            run()
        assert sent == ['peer']


@pytest.mark.parametrize('mode',['mock','lifted'])
def test_only_explicit_driver_relaxes_communication(mode):
    from sync_plan import Plan
    for mock, ms, ok in [(True, 325, True), (True, 350, False), (False, 251, False)]:
        plan = Plan(driver=mode if mock else None)
        for t in (0., ms/1000):
            plan.step(t,0.,(0.,)*3,(0.,)*3,0,1.)
        assert (not plan.fault) == ok
