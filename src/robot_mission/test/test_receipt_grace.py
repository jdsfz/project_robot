"""
Short target loss during the receipt wait (settings.receipt_grace_ns).

Agreed with B (12-20), approved by the user (12-24). Only a target that B itself reports as
TEMPORARILY_LOST is sat out, only while the robot stands in the receipt wait.
"""

import pytest
from test_follow_mission import make, MOVE1, MS, SEC  # noqa: F401 - make is a fixture
from test_mission_safety import receipt, refused_receipt

from robot_mission import observation_intake as intake

LOST = {'ob': {'track_state': intake.TRACK_TEMPORARILY_LOST}}


@pytest.fixture
def waiting(make):  # noqa: F811
    return receipt(make(receipt_grace_ns=SEC))


def test_the_same_track_back_in_time_goes_on_and_is_received(waiting):
    r = waiting
    r.see(**LOST)
    r.see(after=990 * MS, **LOST)
    assert r.phase == 'receipt' and r.state.reason == ''
    r.see(after=9 * MS)             # 999 ms after the loss, just in time
    r.send('stopped')               # the standing robot keeps proving its stop
    r.receive()
    assert r.state.received and r.state.point == 'base'


def test_the_limit_ends_in_the_operator_wait(waiting):
    r = waiting
    r.see(**LOST)
    r.see(after=SEC - MS, **LOST)
    assert r.phase == 'receipt'
    r.see(after=MS, **LOST)
    assert (r.phase, r.state.reason) == ('operator_wait', 'target_lost')
    assert r.sentlist == [MOVE1]        # nothing moved


def test_each_loss_counts_from_its_own_start(waiting):
    r = waiting
    for _ in range(3):
        r.see(**LOST)
        r.see(after=900 * MS, **LOST)
        r.see()
    assert r.phase == 'receipt'


def test_no_receipt_while_the_target_is_lost(waiting):
    r = waiting
    r.see(**LOST)
    r.now += MS
    assert refused_receipt(r, r.frame(**LOST)) == ['target_lost']


@pytest.mark.parametrize('change,reason', [
    ({'source_status': intake.SOURCE_STALE, 'observations': []}, 'input_lost'),
    ({'source_status': intake.SOURCE_DISCONNECTED, 'observations': []}, 'input_lost'),
    ({'session_id': 's2'}, 'target_changed'),
    ({'ob': {'track_id': 8}}, 'target_changed'),
    ({'observations': []}, 'target_lost'),
    ({'ob': {'track_state': intake.TRACK_EXPIRED}}, 'target_expired'),
    ({'ob': {'position_valid': False}}, 'position_invalid')])
@pytest.mark.parametrize('lost_first', [False, True])
def test_every_other_loss_still_asks_at_once(waiting, change, reason, lost_first):
    r = waiting
    if lost_first:
        r.see(**LOST)
        assert r.phase == 'receipt'
    r.see(**change)
    assert (r.phase, r.state.reason) == ('operator_wait', reason)


def test_silent_b_during_the_grace_is_an_input_loss(waiting):
    r = waiting
    r.see(**LOST)
    r.now += 500 * MS                   # frame_timeout_ns of the harness
    r.watch()
    assert (r.phase, r.state.reason) == ('operator_wait', 'input_lost')


def test_a_moving_robot_still_stops_at_once(make):  # noqa: F811
    r = make(receipt_grace_ns=SEC).moving()
    r.see(**LOST)
    assert (r.phase, r.state.reason) == ('halting', 'target_lost')


@pytest.mark.parametrize('grace', [None, 0])
def test_off_without_the_setting(make, grace):  # noqa: F811
    r = receipt(make(receipt_grace_ns=grace))
    r.see(**LOST)
    assert (r.phase, r.state.reason) == ('operator_wait', 'target_lost')


# The limit is measured on the clock, not on how often C happens to look. All times are ns;
# r.now right after the first LOST frame is the start of the grace.

@pytest.mark.parametrize('watched', [False, True])
@pytest.mark.parametrize('gap,expected', [
    (SEC - MS, ('receipt', '')),
    (SEC, ('operator_wait', 'target_lost')),
    (SEC + MS, ('operator_wait', 'target_lost'))])
def test_the_same_track_back_at_the_limit(waiting, gap, expected, watched):
    r = waiting
    r.see(**LOST)
    since = r.now
    if watched:
        r.see(after=990 * MS, **LOST)   # still in time; the next look is the good frame
        assert r.phase == 'receipt'
    r.see(after=since + gap - r.now)    # tracked again, nothing looked at in between
    assert r.now - since == gap
    assert (r.phase, r.state.reason) == expected
    assert r.sentlist == [MOVE1]


@pytest.mark.parametrize('back', [True, False])
def test_an_estop_neither_ends_nor_extends_the_grace(waiting, back):
    r = waiting
    r.see(**LOST)
    since = r.now
    r.now += 300 * MS
    r.sent(r.controller.estop(True, now=r.now))
    r.see(after=0, inputs={'sensors_ok': False}, **LOST)
    assert (r.phase, r.state.reason) == ('receipt', '')
    r.now += 300 * MS
    r.sent(r.controller.estop(False, now=r.now))
    r.see(after=0, **LOST)              # released
    assert (r.phase, r.state.reason) == ('receipt', '')
    r.see(after=since + SEC - MS - r.now, **({} if back else LOST))
    assert (r.phase, r.state.reason) == ('receipt', '')
    r.see(after=MS, **({} if back else LOST))   # 1 s after the loss, not after the release
    assert (r.phase, r.state.reason) == (
        ('receipt', '') if back else ('operator_wait', 'target_lost'))
    assert r.sentlist == [MOVE1]        # nothing moved, nothing to cancel


@pytest.mark.parametrize('seen', [LOST, {}])
def test_a_new_robot_session_ends_the_grace_at_once(waiting, seen):
    r = waiting
    r.see(**LOST)
    r.see(inputs={'robot_session': None}, **LOST)   # unknown is not a change
    assert r.phase == 'receipt'
    r.see(inputs={'robot_session': 'a2'}, **seen)
    assert (r.phase, r.state.reason) == ('operator_wait', 'robot_session_changed')
    assert r.sentlist == [MOVE1]


@pytest.mark.parametrize('with_inputs', [False, True])      # MissionBridge passes inputs
@pytest.mark.parametrize('gap,received', [(SEC - MS, True), (SEC, False), (SEC + MS, False)])
def test_a_direct_receipt_does_not_get_past_the_limit(waiting, gap, received, with_inputs):
    """Controller.handle('receive') on a good frame, with no watch since the loss."""
    r = waiting
    r.see(**LOST)
    since = r.now
    r.now = since + gap - 2 * MS
    r.send('stopped')                   # fresh stop evidence: only the grace can refuse
    r.send('receive', frame=r.frame(), ready=True, inputs=r.inputs() if with_inputs else None)
    assert r.now - since == gap
    assert r.state.received is received
    assert r.state.point == ('base' if received else 'handover')
    assert r.sentlist == [MOVE1]
    if not received:
        r.see()                         # at the latest the next look asks the operator
        assert (r.phase, r.state.reason) == ('operator_wait', 'target_lost')
