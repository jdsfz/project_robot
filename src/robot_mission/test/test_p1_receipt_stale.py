"""P1-4. Short camera delays, distinct from a missing track or connection."""

import pytest
from test_follow_mission import CANCEL1, MOVE1, MS, SEC, make  # noqa: F401
from test_mission_safety import receipt, refused_receipt

from robot_mission import observation_intake as intake
from robot_mission.dispatch import Settings

STALE = {'source_status': intake.SOURCE_STALE, 'observations': []}
MISSED = {'ob': {'track_state': intake.TRACK_TEMPORARILY_LOST}}


@pytest.fixture
def waiting(make):  # noqa: F811
    return receipt(make(receipt_stale_grace_ns=SEC, receipt_grace_ns=SEC, auto=True))


@pytest.mark.parametrize('value', [-1, SEC + 1, True, 0.01, '100'])
def test_invalid_setting(value):
    with pytest.raises(ValueError, match='receipt_stale_grace_ns'):
        Settings(receipt_stale_grace_ns=value)


@pytest.mark.parametrize('value', [None, 0])
def test_default_policy(make, value):  # noqa: F811
    r = receipt(make(receipt_stale_grace_ns=value, receipt_grace_ns=SEC))
    r.see(**STALE)
    assert (r.phase, r.state.reason) == ('operator_wait', 'input_lost')


def test_approach_cancels_without_waiting(make):  # noqa: F811
    r = make(receipt_stale_grace_ns=SEC).moving()
    r.see(**STALE)
    assert r.sentlist == [MOVE1, CANCEL1]
    assert r.phase == 'halting'


@pytest.mark.parametrize('gap', [SEC - 1, SEC, SEC + 1])
def test_repeated_delays_do_not_restart_timer(waiting, gap):
    r = waiting
    r.see(inputs={'source_ok': False}, **STALE)
    start = r.now
    assert r.controller.receipt_stale_pending(start)
    assert r.phase == 'receipt' and not r.controller.auto['on']
    for _ in range(10):
        r.now += 88 * MS
        r.send('stopped')
        r.see(after=MS, inputs={'source_ok': False}, **STALE)
        assert r.phase == 'receipt'
    r.now += 50 * MS
    r.send('stopped')
    r.see(after=start + gap - r.now)
    assert r.now == start + gap
    assert not r.controller.receipt_stale_pending(r.now)
    assert r.sentlist == [MOVE1] and not r.controller.auto['on']
    if gap < SEC:
        assert r.phase == 'receipt'
        r.receive()
        assert r.state.received and r.state.point == 'base'
    else:
        assert (r.phase, r.state.reason) == ('operator_wait', 'input_lost')


def test_receipt_cannot_bypass_watch(waiting):
    r = waiting
    r.see(**STALE)
    assert refused_receipt(r, r.frame(**STALE)) == ['input_lost']
    assert refused_receipt(r, r.frame()) == ['input_lost']
    assert r.sentlist == [MOVE1]


@pytest.mark.parametrize('change', [
    {'source_status': intake.SOURCE_DISCONNECTED, 'observations': []},
    {'source_status': intake.SOURCE_INVALID, 'observations': []},
    {'source_status': intake.SOURCE_STALE},  # invalid non-empty observations
    {'session_id': 'new', **STALE},
    {'session_id': 'new'},
    {'ob': {'track_id': 8}},
    {'observations': []},
    {'inputs': {'robot_session': 'new'}, **STALE},
    {'inputs': {'onboard_return': 'internet_lost'}, **STALE},
    {'inputs': {'onboard_return': 'cctv_lost'}, **STALE},
    {'inputs': {'source': ('cam', 'another')}, **STALE},
    {'inputs': {'robot_stamp_ns': None}, **STALE},
    MISSED])
def test_no_extension_or_reassignment(waiting, change):
    r = waiting
    r.see(**STALE)
    r.see(**change)
    assert r.phase == 'operator_wait' and not r.state.received
    assert r.sentlist == [MOVE1]


def test_track_loss_then_stale_cannot_combine_intervals(waiting):
    r = waiting
    r.see(**MISSED)
    assert r.phase == 'receipt'
    r.see(**STALE)
    assert r.phase == 'operator_wait'


def test_stale_needs_fresh_stop_evidence(waiting):
    r = waiting
    r.see(**STALE)
    r.see(after=100 * MS, **STALE)
    assert r.phase == 'operator_wait'


def test_silent_camera_has_an_earlier_deadline(waiting):
    r = waiting
    r.see(**STALE)
    r.now += 499 * MS
    r.send('stopped')
    r.watch(source_ok=False)
    assert r.phase == 'operator_wait' and r.sentlist == [MOVE1]


@pytest.mark.parametrize('change', [
    'recover', 'camera_off', 'internet_off', 'known_loss', 'timeout', 'not_receipt'])
def test_camera_interlock_across_node_and_onboard_control(waiting, change):
    """Run the ROS node's actual adapter without starting a ROS graph or using any Pi."""
    from types import SimpleNamespace as NS

    from robot_mission import onboard_control as oc
    from robot_mission.p0_observations import P0Observations, CCTV_ID, WALL_LIMIT_NS

    pytest.importorskip('project_robot_interfaces.msg')
    from robot_mission.mission_node import MissionNode

    r = waiting
    r.see(**STALE)
    dual = P0Observations()
    sim = NS(camera_up=True)
    node = NS(dual=dual, p0=sim, bridge=NS(controller=r.controller), now=lambda: r.now)
    judge = NS(update=lambda context: {'internet_ok': sim.internet})
    feed = NS(submit=lambda event: None)
    mono = r.now
    control = oc.OnboardControl(judge, feed, base_xy=(0., 0.), start_mono=mono - 60 * SEC)
    control.cctv = NS(state=lambda stamp: MissionNode.state(node, stamp))
    sim.internet = True
    context = dict(mission_id=r.state.mid, phase='receipt', robot_xy=(1., 0.))
    assert dual.cctv(r.frame(camera_id=CCTV_ID, **STALE), r.now, mono)
    event = control.update(mono, **context)
    assert not event['cctv_ok'] and event['action'] == 'hold'
    assert control.block(mono) == ('', oc.CHECKING, '')
    mono += MS
    if change == 'recover':
        r.see(after=MS)
        assert dual.cctv(r.frame(camera_id=CCTV_ID), r.now, mono)
        assert control.update(mono, **context)['action'] == 'proceed'
        assert not control.lost
        return
    if change == 'camera_off':
        sim.camera_up = False
    elif change == 'internet_off':
        sim.internet = False
    elif change == 'known_loss':
        control.lost = oc.CCTV_LOST
    elif change == 'timeout':
        mono += WALL_LIMIT_NS
    elif change == 'not_receipt':
        context['phase'] = 'moving'
    assert control.update(mono, **context)['action'] == 'return_base'
    assert control.lost == (oc.INTERNET_LOST if change == 'internet_off' else oc.CCTV_LOST)
