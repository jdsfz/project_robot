"""Second review of the mission logic: cancel always works, uncertainty blocks new moves."""
# flake8: noqa: F811

from copy import deepcopy
import json

import pytest
from test_follow_mission import (  # noqa: F401 - make is a fixture
    CANCEL1, CANCEL2, LOSS, make, MOVE1, MOVE2, MS, SEC, SETTINGS, stamp, TARGET)

from robot_mission import observation_intake as intake
from robot_mission.dispatch import FIXED, FOLLOW, Settings
from robot_mission.fixed_mission import Controller

BASE, CANCEL_BASE = ('move', 'm1/base'), ('cancel', 'm1/base')


def fail_storage(r, on=True):
    r.controller.db.execute(f'PRAGMA query_only={"ON" if on else "OFF"}')


def receipt(r):
    r.moving()
    r.send('success')
    r.send('stopped')
    assert r.phase == 'receipt'
    return r


def returning(r):
    receipt(r)
    r.receive()
    r.send('claim', ready=True, inputs=r.inputs())
    r.send('accepted')
    assert r.sentlist[-1] == BASE
    return r


def try_everything(r):
    """Events that could produce a move if the mission were not blocked."""
    for _ in range(3):
        r.see(9.0, after=250 * MS)
        r.claim(r.frame(9.0))
        r.send('claim', ready=True, inputs=r.inputs())


def cancel(r, mission='m1', **kw):
    r.now += MS
    result = r.controller.cancel(mission, now=r.now, **kw)
    r.sent(result.command)
    return result


def idle(r):
    r.send('cancel')
    assert r.phase == 'cancelled'
    r.now += 60 * MS
    return r


def approve(r, mid='m2', **kw):
    args = {'session': 'a1', 'now': r.now, 'inputs': r.inputs(), 'delivery': FIXED}
    return r.controller.approve(mid, TARGET, kw.pop('frame', None) or r.frame(), **(args | kw))


# 1. Clock reversal ------------------------------------------------------------

@pytest.mark.parametrize('back', [5 * MS, 5 * SEC])
def test_01_reversal_locks_and_cancels_live_goal_once(make, back):
    r = make().moving()
    r.now -= back
    r.watch(r.frame())
    assert (r.state.recovering, r.state.reason) == (True, 'clock_reversed')
    assert r.sentlist == [MOVE1, CANCEL1]
    r.see(**LOSS['lost'])
    r.now += back
    try_everything(r)
    assert r.sentlist == [MOVE1, CANCEL1]


def test_01_recovery_works_on_the_new_clock(make):
    r = make().moving()
    r.now -= 50 * SEC
    r.watch(r.frame())
    for event in ('canceled', 'stopped'):
        r.send(event)
    r.send('recover', ready=True)
    assert r.phase == 'cancelled'


def test_01_operator_cancel_is_handled_before_the_time_check(make):
    r = make().moving()
    r.now -= 5 * SEC
    r.send('cancel')
    assert r.phase == 'cancelling'
    assert r.state.recovering
    assert r.sentlist == [MOVE1, CANCEL1]


def test_01_reversal_on_return_trip(make):
    r = returning(make())
    r.now -= SEC
    r.watch()
    assert r.state.recovering
    assert r.sentlist[-1] == CANCEL_BASE


def test_01_reversal_revokes_unissued_approval(make):
    r = make()
    r.now -= 5 * SEC
    r.watch(r.frame())
    assert (r.phase, r.state.reason) == ('cancelled', 'clock_reversed')
    r.now += 5 * SEC
    try_everything(r)
    assert r.commands == []


def test_01_reversal_seen_by_a_call_without_command_is_kept(make):
    r = make().moving()
    r.now -= 10 * MS
    assert not approve(r)
    r.now += 20 * MS
    r.watch(r.frame())
    assert r.state.reason == 'clock_reversed'
    assert r.sentlist == [MOVE1, CANCEL1]


# 2. Storage failure -----------------------------------------------------------

@pytest.mark.parametrize('trip', ['handover', 'base'])
def test_02_operator_cancel_without_storage(make, trip):
    r = make().moving() if trip == 'handover' else returning(make())
    goal = r.state.goal
    fail_storage(r)
    r.send('cancel')
    assert r.sentlist[-1] == ('cancel', goal)
    assert r.controller.alarm['reason'] == 'storage_failure'
    assert r.controller.cancel('other', now=r.now).status == 'other_mission'


@pytest.mark.parametrize('how', ['loss', 'robot', 'clock', 'timeout'])
def test_02_automatic_cancel_without_storage_is_sent_once(make, how):
    r = make()
    r.claim()
    if how != 'timeout':
        r.send('accepted')
    fail_storage(r)
    for _ in range(3):
        if how == 'loss':
            r.see(**LOSS['lost'])
        elif how == 'robot':
            r.see(inputs={'robot_stamp_ns': None})
        elif how == 'clock':
            r.now -= 50 * MS
            r.watch(r.frame())
        else:
            r.see(after=2 * SEC)
    assert r.sentlist == [MOVE1, CANCEL1]
    assert r.controller.alarm


@pytest.mark.parametrize('cancelled', [False, True])
def test_02_no_move_until_storage_and_operator_recovery(make, cancelled):
    r = make().moving()
    fail_storage(r)
    r.send('cancel') if cancelled else r.see(**LOSS['lost'])
    fail_storage(r, False)
    r.see()
    assert r.controller.alarm is None
    assert (r.state.recovering, r.state.reason) == (True, 'storage_failure')
    try_everything(r)
    assert r.sentlist == [MOVE1, CANCEL1]
    for event in ('canceled', 'stopped'):
        r.send(event)
    r.send('recover', ready=True)
    assert r.phase == 'cancelled'


def test_02_failed_claim_is_not_retried_after_recovery(make):
    r = make()
    fail_storage(r)
    with pytest.raises(Exception, match='readonly'):
        r.claim(r.frame())
    fail_storage(r, False)
    r.claim(r.frame())
    assert r.state.recovering
    assert r.commands == []


def test_02_idle_failure_turns_auto_off(make):
    r = idle(make())
    assert r.controller.enable_auto('on', 'op', r.inputs(), now=r.now) == []
    r.now -= 5 * MS
    fail_storage(r)
    r.watch()
    assert r.controller.alarm
    fail_storage(r, False)
    r.now += 10 * MS
    r.watch()
    assert not r.controller.auto['on']
    assert r.controller.auto['reasons'] == ['storage_failure']


# 3. Cancel by mission ---------------------------------------------------------

@pytest.mark.parametrize('ref', ['m1', 'm1/handover/1', 'm1/handover', 'm1/base'])
def test_03_cancel_applies_to_the_current_goal(make, ref):
    r = make().replacing()
    for event in ('canceled', 'stopped'):
        r.send(event)
    r.claim(r.frame(5.0))
    r.send('cancel', goal=ref)
    assert r.phase == 'cancelling'
    assert r.sentlist == [MOVE1, CANCEL1, MOVE2, CANCEL2]


def test_03_cancel_of_another_mission_is_distinguishable(make):
    r = make().moving()
    for ref in ('m2', 'm10/handover/1', 'm1x', 'm1/other', ''):
        assert cancel(r, ref).status == 'other_mission'
    assert r.phase == 'moving'
    assert len(r.log('ignored_cancel')) == 5
    assert cancel(r).status == 'requested'
    assert cancel(r).status == 'requested'
    for event in ('canceled', 'stopped'):
        r.send(event)
    assert cancel(r).status == 'closed'
    assert r.sentlist == [MOVE1, CANCEL1, CANCEL1]


# 4. Cancel recorded but lost --------------------------------------------------

@pytest.mark.parametrize('how', ['operator', 'automatic'])
def test_04_operator_can_resend_a_lost_cancel(make, how):
    r = make().moving()
    r.send('cancel') if how == 'operator' else r.see(**LOSS['lost'])
    r.commands.pop()  # C stopped before A got it.
    r.restart()
    r.see(**LOSS['lost'])
    assert r.sentlist == [MOVE1]
    r.send('cancel')
    assert r.sentlist == [MOVE1, CANCEL1]
    r.send('canceled')
    r.send('cancel')
    assert r.sentlist == [MOVE1, CANCEL1]


# 5. Cancel while locked -------------------------------------------------------

@pytest.mark.parametrize('loss', LOSS)
def test_05_loss_while_locked_cancels_once(make, loss):
    r = make().moving()
    r.restart()
    r.see()
    assert r.sentlist == [MOVE1]
    for _ in range(3):
        r.see(**LOSS[loss])
    assert r.state.recovering
    assert r.sentlist == [MOVE1, CANCEL1]


def test_05_silence_after_restart_cancels_after_the_limit(make):
    r = make().moving()
    r.restart()
    r.watch()
    r.now += 499 * MS
    r.watch()
    assert r.sentlist == [MOVE1]
    r.now += MS
    r.watch()
    assert r.sentlist == [MOVE1, CANCEL1]


def test_05_response_timeout_cancels_once(make):
    r = make()
    r.claim()
    r.see(after=2 * SEC)
    assert r.state.reason == 'response_timeout'
    r.see(**LOSS['lost'])
    assert r.sentlist == [MOVE1, CANCEL1]


# 6. A state -------------------------------------------------------------------

@pytest.mark.parametrize('trip', ['handover', 'base'])
@pytest.mark.parametrize('change,reason', [
    ({'robot_stamp_ns': None}, 'robot_state_lost'), ({'robot_stamp_ns': 1}, 'robot_state_lost'),
    ({'robot_session': 'a2'}, 'robot_session_changed')])
def test_06_robot_loss_locks_and_cancels(make, trip, change, reason):
    r = make().moving() if trip == 'handover' else returning(make())
    goal, count = r.state.goal, len(r.commands)
    for _ in range(3):
        r.see(inputs=change)
    assert (r.state.recovering, r.state.reason) == (True, reason)
    try_everything(r)
    assert r.sentlist[count:] == [('cancel', goal)]


def test_06_robot_loss_without_active_goal_does_not_lock(make):
    r = receipt(make())
    r.see(inputs={'robot_stamp_ns': None})
    assert (r.phase, r.state.recovering) == ('receipt', False)


# 7. On-site recovery ----------------------------------------------------------

def close(r, request='c1', operator='op', evidence='로봇 정지를 눈으로 확인', stopped=True,
          **inputs):
    r.now += MS
    return r.controller.close_on_site(request, operator, evidence, stop_confirmed=stopped,
                                      now=r.now, inputs=r.inputs(**inputs))


def test_07_close_on_site_when_the_result_is_gone(make):
    r = make().moving()
    r.see(inputs={'robot_session': 'a2'})
    r.send('recover', ready=True)
    assert r.state.recovering
    assert close(r, operator=' ') == ['evidence_required']
    assert close(r, evidence='') == ['evidence_required']
    assert close(r, stopped=None, robot_session='a2') == ['stop_evidence']
    assert r.state.recovering
    assert close(r) == ['duplicate_request']
    count = len(r.commands)
    assert close(r, 'c2', robot_session='a2') == []
    assert (r.phase, r.state.recovering) == ('cancelled', False)
    assert r.state.basis['closed_on_site'] == {
        'operator': 'op', 'evidence': '로봇 정지를 눈으로 확인', 'stop_confirmed': True,
        'robot_moving': None, 'result_known': False, 'result_lost': 'robot_session_changed'}
    try_everything(r)
    assert len(r.commands) == count


def test_07_close_on_site_needs_a_lock_and_a_cancel(make):
    r = make().moving()
    assert close(r) == ['not_locked']
    r.restart()
    assert close(r, 'c2') == ['cancel_required']
    r.send('cancel')
    assert close(r, 'c3') == ['result_pending']
    r.see(after=2 * SEC)
    assert close(r, 'c4') == []


# 8. Receipt -------------------------------------------------------------------

@pytest.mark.parametrize('state', [intake.PPE_WORN, intake.PPE_UNKNOWN])
def test_08_receive_ignores_ppe(make, state):
    r = receipt(make())
    r.now += MS
    frame = r.frame()
    helmet = frame.observations[0].helmet
    helmet.state, helmet.confidence = state, 0.9 if state else 0.0
    r.send('receive', frame=frame, ready=True)
    assert r.state.received


@pytest.mark.parametrize('change', [
    {'ob': {'track_id': 8}}, {'ob': {'position_valid': False}}, {'session_id': 's2'},
    {'ob': {'track_state': intake.TRACK_TEMPORARILY_LOST}}])
def test_08_receive_still_checks_the_target(make, change):
    r = receipt(make())
    r.receive(**change)
    assert not r.state.received


def test_08_receive_still_checks_expiry_and_stop(make):
    r = receipt(make())
    r.now += 450 * MS
    r.send('stopped')
    r.send('receive', ready=True)
    assert not r.state.received
    r.now += 150 * MS
    r.receive()
    assert not r.state.received


# 9. Missing limits ------------------------------------------------------------

@pytest.mark.parametrize('name', ['response_timeout', 'stop_timeout', 'frame_timeout'])
def test_09_missing_limit_holds_every_dispatch(make, name):
    r = make().waiting()
    r.controller.settings = Settings(**(SETTINGS | {f'{name}_ns': None}))
    reason = f'{name}_unset'
    assert r.resume() == [reason]
    r.send('cancel')
    r.now += 60 * MS
    assert not approve(r)
    assert r.log('hold')[-1]['reasons'] == [reason]
    assert r.controller.enable_auto('on', 'op', r.inputs(), now=r.now) == []
    r.now += MS
    assert r.controller.auto_dispatch('m3', TARGET, r.frame(), r.inputs(), now=r.now) == [reason]
    assert r.sentlist == [MOVE1, CANCEL1]


# 10. Failed return ------------------------------------------------------------

@pytest.mark.parametrize('events', [['aborted'], ['canceled']])
def test_10_failed_return_stays_locked_after_cancel(make, events):
    r = returning(make())
    for event in (*events, 'stopped', 'cancel', 'stopped'):
        r.send(event)
    assert r.state.recovering
    assert 'recovery_lock' in r.controller.enable_auto('on', 'op', r.inputs(), now=r.now)
    assert not approve(r)
    r.send('recover', ready=True)
    assert r.phase == 'cancelled'
    assert r.state.received


def test_10_rejected_return_can_be_closed_on_site(make):
    r = receipt(make())
    r.receive()
    r.send('claim', ready=True, inputs=r.inputs())
    r.send('rejected')
    assert (r.phase, r.state.recovering) == ('failed', True)
    assert close(r) == []


# 11. Frame order without a mission --------------------------------------------

@pytest.mark.parametrize('auto', [False, True])
def test_11_older_frame_cannot_dispatch(make, auto):
    r = idle(make())
    if auto:
        assert r.controller.enable_auto('on', 'op', r.inputs(), now=r.now) == []
    r.see(ob={'track_state': intake.TRACK_TEMPORARILY_LOST})
    old = r.frame(at=r.now - 5 * MS)
    r.now += MS
    if auto:
        assert 'old_frame' in r.controller.auto_dispatch(
            'm2', TARGET, old, r.inputs(), now=r.now)
    else:
        assert not approve(r, frame=old)
        assert r.log('hold')[-1]['reasons'] == ['old_frame']
    assert r.phase == 'cancelled'
    assert approve(r, 'm3')


def test_11_restarted_session_replaces_the_old_one(make):
    r = idle(make())
    r.see()
    old = r.frame(at=r.now)
    r.see(session_id='s2')
    assert not approve(r, frame=old)
    r.now += MS
    new = r.frame(session_id='s2')
    assert r.controller.approve('m3', ('cam', 's2', 7), new, session='a1', now=r.now,
                                inputs=r.inputs(source=('cam', 's2')))


def test_11_other_camera_does_not_block(make):
    r = idle(make())
    frame = r.frame()
    r.now += 5 * MS
    r.watch(r.frame(camera_id='cam2'))
    assert approve(r, frame=frame)


# 12. Stop evidence before every later move ------------------------------------

@pytest.mark.parametrize('kind', ['replace', 'resume', 'base'])
def test_12_later_moves_need_fresh_stop_evidence(make, kind):
    if kind == 'replace':
        r = make().replacing()
        r.send('canceled')
        r.send('stopped')
    elif kind == 'resume':
        r = make().waiting()
        assert r.resume() == []
    else:
        r = receipt(make())
        r.receive()
    count = len(r.commands)

    def claim():
        if kind == 'base':
            r.send('claim', ready=True, inputs=r.inputs())
        else:
            r.now += MS
            r.claim(r.frame(5.0))
    r.see(5.0, after=150 * MS)
    claim()
    assert len(r.commands) == count
    assert r.phase == 'pending'
    assert r.log('hold')[-1]['reasons'] == ['stop_evidence']
    r.send('stopped')
    claim()
    assert len(r.commands) == count + 1
    assert r.commands[-1].kind == 'move'


# 13, 14. Receipt decisions ----------------------------------------------------

def test_13_cancel_in_receipt_asks_the_operator(make):
    r = receipt(make())
    assert cancel(r, request_id='x').status == 'recorded'
    assert (r.phase, r.state.reason) == ('operator_wait', 'operator_cancel')
    assert (again := cancel(r, request_id='x')).status == 'recorded'
    assert again.duplicate
    assert r.phase == 'operator_wait'
    assert cancel(r, request_id='y').status == 'recorded'
    assert r.phase == 'cancelled'
    assert r.sentlist == [MOVE1]


def unreceived(r, request='u1', **inputs):
    r.now += MS
    return r.controller.return_unreceived(request, 'op', r.inputs(**inputs), now=r.now)


def test_14_return_without_receipt(make):
    r = receipt(make())
    assert unreceived(r, 'u0') == ['not_waiting']
    r.send('cancel')
    assert unreceived(r) == []
    assert unreceived(r) == ['duplicate_request']
    r.send('claim', ready=True, inputs=r.inputs())
    for event in ('accepted', 'success', 'stopped'):
        r.send(event)
    assert r.phase == 'unreceived'
    assert not r.state.received
    assert r.sentlist == [MOVE1, BASE]
    r.now += 60 * MS
    assert approve(r)


@pytest.mark.parametrize('change,reason', [
    ({'robot_ready': None}, 'robot_ready'), ({'robot_session': 'a2'}, 'robot_session'),
    ({'robot_stamp_ns': None}, 'robot_state_stale'), ({}, 'stop_evidence')])
def test_14_return_needs_robot_and_stop(make, change, reason):
    r = receipt(make())
    r.send('cancel')
    if not change:
        r.now += 150 * MS
    assert unreceived(r, **change) == [reason]
    assert r.phase == 'operator_wait'


def test_14_failed_unreceived_return_locks(make):
    r = receipt(make())
    r.send('cancel')
    assert unreceived(r) == []
    r.send('claim', ready=True, inputs=r.inputs())
    r.send('rejected')
    assert (r.phase, r.state.recovering) == ('failed', True)


@pytest.mark.parametrize('limit', [None, 300 * MS])
def test_14_receipt_timeout(make, limit):
    r = receipt(make(receipt_timeout_ns=limit))
    for _ in range(4):
        r.see(after=100 * MS)
        r.send('stopped')  # Fresh evidence must not restart the wait.
    if limit:
        assert (r.phase, r.state.reason) == ('operator_wait', 'receipt_timeout')
    else:
        assert r.phase == 'receipt'


# 15. Mock approval ------------------------------------------------------------

def test_15_approval_without_inputs_must_be_enabled(make, tmp_path):
    r = idle(make())
    assert not approve(r, inputs=None, ready=True)
    mock = Controller(tmp_path / 'mock.db', freshness_ns=100 * MS, mock_approval=True)
    args = {'session': 'a1', 'now': r.now, 'ready': True}
    assert not mock.approve('m1', TARGET, r.frame(), delivery=FOLLOW, **args)
    assert mock.approve('m1', TARGET, r.frame(), **args)
    mock.close()


# 16. Result time --------------------------------------------------------------

@pytest.mark.parametrize('event', ['success', 'aborted', 'canceled', 'rejected'])
@pytest.mark.parametrize('locked', [False, True])
def test_16_result_outside_claim_and_now_is_ignored(make, event, locked):
    r = make()
    r.claim()
    claimed = r.state.claim_ns
    if locked:
        r.restart()
    before = r.state
    r.send(event, stamp=claimed - 1)
    r.send(event, stamp=r.now + 2 * MS)
    assert r.state == before
    assert [e['stamp'] for e in r.log('late_result')][0] == claimed - 1
    r.send(event, stamp=claimed)
    assert r.state.result == event


# Third review -----------------------------------------------------------------

@pytest.mark.parametrize('why', ['operator', 'halting', 'replacing', 'base', 'locked'])
def test_n1_operator_cancel_is_always_sent_again(make, why):
    r = returning(make()) if why == 'base' else make().moving()
    if why == 'halting':
        r.see(**LOSS['lost'])
    elif why == 'replacing':
        r.see(5.0, after=200 * MS)
    elif why == 'locked':
        r.see(inputs={'robot_stamp_ns': None})
    else:
        cancel(r)
    goal, count = r.state.goal, len(r.commands)
    for _ in range(3):
        assert cancel(r).status == 'requested'
        r.see(**LOSS['lost'])
    assert r.sentlist[count:] == [('cancel', goal)] * 3
    r.send('canceled')
    assert cancel(r).command is None


def test_n1_resent_cancel_does_not_postpone_the_timeout(make):
    r = make().moving()
    for _ in range(4):
        cancel(r)
        r.see(after=500 * MS)
    assert (r.state.recovering, r.state.reason) == (True, 'response_timeout')


@pytest.mark.parametrize('change,proof', [
    ({'robot_session': 'a2'}, 'robot_session_changed'),
    ({'robot_stamp_ns': None}, 'robot_state_lost'), (None, 'response_timeout')])
def test_n2_close_on_site_needs_proof_that_the_result_is_lost(make, change, proof):
    r = make().moving()
    r.restart()
    r.send('cancel')
    assert close(r) == ['result_pending']
    assert r.log('refused')[-1]['reasons'] == ['result_pending']
    if change is None:
        r.see(after=2 * SEC)
    assert close(r, 'c2', **(change or {})) == []
    assert r.phase == 'cancelled'
    assert r.state.basis['closed_on_site']['result_lost'] == proof
    assert r.log('close_on_site')[-1]['result_lost'] == proof


def test_n2_timeout_counts_from_the_latest_cancel(make):
    r = make().moving()
    r.restart()
    r.send('cancel')
    r.see(after=1900 * MS)
    r.send('cancel')
    r.see(after=200 * MS)
    assert close(r) == ['result_pending']
    r.see(after=1800 * MS)
    assert close(r, 'c2') == []


def test_n2_known_result_needs_no_proof(make):
    r = make().moving()
    r.restart()
    r.send('cancel')
    r.send('canceled')
    assert close(r) == []


@pytest.mark.parametrize('unreceived_trip', [False, True])
def test_n3_return_claim_needs_current_inputs(make, unreceived_trip):
    r = receipt(make())
    if unreceived_trip:
        r.send('cancel')
        assert unreceived(r) == []
    else:
        r.receive()
    for inputs, reason in ((None, 'inputs'), (r.inputs(robot_session='a2'), 'robot_session'),
                           (r.inputs(robot_stamp_ns=1), 'robot_state_stale')):
        r.send('claim', ready=True, inputs=inputs)
        assert r.log('hold')[-1]['reasons'] == [reason]
        assert r.phase == 'pending'
    r.send('claim', ready=True, inputs=r.inputs())
    assert r.sentlist == [MOVE1, BASE]


@pytest.mark.parametrize('restart', [False, True])
def test_n4_closed_mission_does_not_block_after_a_clock_reset(make, restart):
    r = idle(make())
    r.now -= 90 * SEC
    if restart:
        r.restart()
    r.watch(r.frame())
    r.now += MS
    assert r.controller.enable_auto('on', 'op', r.inputs(), now=r.now) == []
    r.now += MS
    reasons = r.controller.auto_dispatch('m2', TARGET, r.frame(), r.inputs(), now=r.now)
    assert reasons == ['redispatch_time_unknown']
    r.now += MS
    assert approve(r)
    r.now += MS
    r.claim(r.frame())
    assert r.sentlist[-1] == ('move', 'm2/handover')


def test_n4_reset_does_not_shorten_the_redispatch_limit(make):
    r = idle(make())
    closed = r.state.last_ns
    r.now = closed - SEC
    r.watch()
    r.now += MS
    assert r.controller.enable_auto('on', 'op', r.inputs(), now=r.now) == []
    for now, expected in ((closed - 1, ['redispatch_time_unknown']),
                          (closed + 49 * MS, ['redispatch_wait']), (closed + 50 * MS, [])):
        r.now = now
        assert r.controller.auto_dispatch(
            'm2', TARGET, r.frame(), r.inputs(), now=r.now) == expected


@pytest.mark.parametrize('kind', ['replace', 'resume', 'base'])
def test_n5_stop_evidence_names_the_goal_that_ended(make, kind):
    r = make().replacing() if kind == 'replace' else (
        make().waiting() if kind == 'resume' else receipt(make()))
    if kind == 'replace':
        r.send('canceled')
        r.send('stopped')
    elif kind == 'resume':
        assert r.resume() == []
    else:
        r.receive()
    ended, before = 'm1/handover/1', r.state.stop_ns
    assert r.phase == 'pending'
    r.now += 150 * MS
    for goal in (r.state.goal, 'm1/handover', 'm1/handover/9'):
        r.send('stopped', goal=goal)
    r.sent(r.controller.handle('stopped', ended, 'a2', now=r.now, stamp=r.now))
    r.send('stopped', goal=ended, stamp=r.state.ended_ns)
    assert r.state.stop_ns == before
    r.send('stopped', goal=ended)
    assert r.state.stop_ns == r.now
    r.now += MS
    r.claim(r.frame()) if kind != 'base' else r.send('claim', ready=True, inputs=r.inputs())
    assert r.commands[-1].kind == 'move'


def test_n5_earlier_goal_is_not_the_one_that_ended(make):
    r = make().replacing()
    for event in ('canceled', 'stopped'):
        r.send(event)
    r.now += MS
    r.claim(r.frame(5.0))
    for event in ('success', 'stopped'):
        r.send(event)
    r.receive(5.0)
    before = r.state.stop_ns
    r.send('stopped', goal='m1/handover/1')
    assert r.state.stop_ns == before
    r.send('stopped', goal='m1/handover/2')
    assert r.state.stop_ns == r.now


@pytest.mark.parametrize('how', ['approve', 'auto', 'resume', 'claim'])
def test_n6_conflicting_frame_is_not_used(make, how):
    r = make() if how == 'claim' else make().waiting() if how == 'resume' else idle(make())
    if how == 'auto':
        assert r.controller.enable_auto('on', 'op', r.inputs(), now=r.now) == []
    r.now += MS
    first, second = r.frame(), r.frame(9.0)
    r.watch(first)
    count = len(r.commands)

    def use(frame, n):
        if how == 'approve':
            return approve(r, f'm{n}', frame=frame)
        if how == 'auto':
            return r.controller.auto_dispatch(
                f'm{n}', TARGET, frame, r.inputs(), now=r.now) == []
        if how == 'resume':
            return r.resume(f'r{n}', frame) == []
        r.claim(frame)
        return len(r.commands) > count
    assert not use(second, 2)
    assert not use(first, 3)  # Which of the two is right is unknown.
    assert 'conflicting_frame' in r.log('refused' if how == 'resume' else 'hold')[-1]['reasons']
    r.now += MS
    assert use(r.frame(), 4)


def test_n6_resent_frame_is_accepted(make):
    r = idle(make())
    frame = r.frame()
    r.watch(frame)
    r.watch(deepcopy(frame))
    assert approve(r, frame=deepcopy(frame))


def test_n6_mock_approval_is_checked_too(make, tmp_path):
    r = idle(make())
    mock = Controller(tmp_path / 'mock.db', freshness_ns=100 * MS, mock_approval=True)
    mock.watch(r.inputs(), now=r.now, frame=r.frame())
    args = {'session': 'a1', 'ready': True}
    assert not mock.approve('m1', TARGET, r.frame(9.0), now=r.now, **args)
    r.now += MS
    assert mock.approve('m1', TARGET, r.frame(), now=r.now, **args)
    assert mock.handle('claim', 'm1/handover', 'a1', now=r.now, ready=True,
                       frame=r.frame(9.0)) is None
    r.now += MS
    assert mock.handle('claim', 'm1/handover', 'a1', now=r.now, ready=True, frame=r.frame())
    mock.close()


def test_n7_late_request_does_not_cancel_a_new_goal(make):
    r = receipt(make())
    assert cancel(r, request_id='X').status == 'recorded'
    r.send('stopped')
    assert r.resume() == []
    for phase in ('pending', 'sent'):
        again = cancel(r, request_id='X')
        assert (again.status, again.command, again.duplicate) == ('recorded', None, True)
        assert r.phase == phase
        r.now += MS
        r.claim(r.frame())
    assert r.sentlist == [MOVE1, MOVE2]
    fail_storage(r)
    assert cancel(r, request_id='X').command is None
    assert cancel(r, request_id='Y').command


def test_n7_same_unfinished_goal_is_cancelled_again(make):
    r = make().moving()
    for _ in range(2):
        result = cancel(r, request_id='X')
        assert (result.status, result.duplicate) == ('requested', False)
    r.send('canceled')
    assert cancel(r, request_id='X').duplicate
    assert r.sentlist == [MOVE1, CANCEL1, CANCEL1]


def test_frame_helper_matches_snapshot_format(make):
    """Snapshots from before these fields existed must still load."""
    r = make()
    text, = r.controller.db.execute('SELECT snapshot FROM events LIMIT 1').fetchone()
    data = json.loads(text)
    for name in ('unreceived', 'delivery', 'issued', 'reason', 'basis'):
        data.pop(name)
    r.controller.db.execute('UPDATE events SET snapshot=?', (json.dumps(data),))
    assert r.state.unreceived is False
    assert stamp(SEC).sec == 1


# Receipt order, restart reason, A restart in receipt (12-19) ------------------

def refused_receipt(r, frame, ready=True):
    r.send('receive', frame=frame, ready=ready)
    assert not r.state.received and r.phase == 'receipt'
    return r.controller.receive_refusal


def test_receipt_needs_an_observation_captured_after_the_stop(make):
    r = receipt(make())
    since = r.state.since_ns
    assert refused_receipt(r, r.frame(at=since - 50 * MS)) == ['old_observation']
    assert refused_receipt(r, r.frame(at=since)) == ['old_observation']
    # A new frame that only repeats the earlier capture of the target does not count.
    held = r.frame(ob={'last_seen': stamp(since)})
    assert refused_receipt(r, held) == ['old_observation']
    r.receive()
    assert r.state.received and r.state.point == 'base'


@pytest.mark.parametrize('change,reason', [
    ({'ob': {'valid_until': stamp(0)}}, 'input_invalid'),
    ({'ob': {'position_valid': False}}, 'position_invalid'),
    ({'header': 'odom'}, 'position_invalid'),
    ({'ob': {'track_id': 8}}, 'target_changed'), ({'session_id': 's2'}, 'target_changed'),
    ({'ob': {'track_state': intake.TRACK_TEMPORARILY_LOST}}, 'target_lost'),
    ({'observations': []}, 'target_lost'),
    ({'source_status': intake.SOURCE_STALE, 'observations': []}, 'input_lost')])
def test_receipt_refusal_names_the_reason(make, change, reason):
    r = receipt(make())
    r.now += MS
    frame = r.frame(**({} if 'header' in change else change))
    if 'header' in change:
        frame.header.frame_id = change['header']
    assert refused_receipt(r, frame) == [reason]


def test_receipt_refusal_on_expiry_stop_and_readiness(make):
    r = receipt(make())
    r.now += MS
    frame = r.frame(ob={'valid_until': stamp(r.now + 20 * MS)})
    r.now += 30 * MS
    assert refused_receipt(r, frame) == ['target_expired']
    r.now += MS
    assert refused_receipt(r, r.frame(), ready=False) == ['robot_not_ready']
    r.now += 150 * MS                          # the stop evidence is older than 100 ms
    assert refused_receipt(r, r.frame()) == ['stop_evidence']


def test_receipt_evidence_is_stored_with_the_receipt_and_survives_a_restart(make):
    r = receipt(make())
    stop, since, approved = r.state.stop_ns, r.state.since_ns, r.state.basis['observation_id']
    r.now += MS
    seen, frame = r.now, r.frame(4.5, 0.5)
    r.send('receive', frame=frame, ready=True)
    expected = {
        'observation_id': frame.observations[0].observation_id, 'captured_ns': seen,
        'position': [4.5, 0.5, 0.0], 'frame_id': 'map', 'stop_ns': stop,
        'stop_goal': 'm1/handover/1', 'waiting_since_ns': since, 'received_ns': r.now}
    (event, text), = r.controller.db.execute(
        'SELECT event,snapshot FROM events ORDER BY seq DESC LIMIT 1').fetchall()
    data = json.loads(text)
    assert event == 'receive' and data['received'] and data['basis']['receipt'] == expected
    assert data['basis']['observation_id'] == approved != expected['observation_id']
    r.restart()
    assert r.state.received and r.state.basis['receipt'] == expected


def test_restart_lock_names_its_reason(make):
    r = make().moving()
    r.restart()
    assert r.state.recovering and r.state.reason == 'restart'
    r = make().waiting()                       # a reason left from before the lock
    assert r.state.reason == 'target_lost'
    r.restart()
    assert r.state.recovering and r.state.reason == 'restart'
    r = make().moving()                        # an earlier lock keeps its own cause
    r.see(inputs={'robot_session': 'a2'})
    assert r.state.reason == 'robot_session_changed'
    r.restart()
    assert r.state.recovering and r.state.reason == 'robot_session_changed'


def test_a_restart_during_receipt_asks_the_operator(make):
    r = receipt(make())
    r.see(inputs={'robot_session': None})      # unknown is not a change
    r.see(inputs={'robot_stamp_ns': 1})        # an outage alone is not one either
    assert r.phase == 'receipt'
    r.see(inputs={'robot_session': 'a2'})
    assert (r.phase, r.state.reason) == ('operator_wait', 'robot_session_changed')
    assert not r.state.recovering and r.sentlist == [MOVE1]
    assert 'robot_session' in r.resume(robot_session='a2')
    r.send('cancel')
    assert r.phase == 'cancelled' and r.sentlist == [MOVE1]


@pytest.mark.parametrize('moving,refused', [(True, True), (False, False), (None, False)])
def test_close_on_site_is_refused_only_while_c_sees_motion(make, moving, refused):
    r = make().moving()
    r.see(inputs={'robot_session': 'a2'})
    args = {'stop_confirmed': True, 'now': r.now, 'inputs': r.inputs(robot_session='a2')}
    out = r.controller.close_on_site('c1', 'op', 'seen', robot_moving=moving, **args)
    assert out == (['robot_moving'] if refused else [])
    assert (r.phase == 'cancelled') is not refused
    if refused:
        assert r.log('refused')[-1]['robot_moving'] is True
        assert r.controller.close_on_site('c2', 'op', 'seen', robot_moving=False, **args) == []


@pytest.mark.parametrize('first', ['watch', 'stopped', 'claim'])
def test_p2_unreceived_return_missing_stop_locks_at_deadline(make, first):
    r = receipt(make(stop_timeout_ns=4 * SEC))
    r.controller.return_timeout_ns = 45 * SEC
    r.send('cancel')
    assert unreceived(r) == []
    deadline = r.now + 4 * SEC
    r.now = deadline - MS
    r.watch()
    assert not r.state.recovering
    if first == 'watch':
        r.now = deadline
        r.watch()
    elif first == 'claim':
        r.send('claim', ready=True, inputs=r.inputs())
    else:
        r.send('stopped')
    assert r.state.recovering and r.state.reason == 'stop_timeout'
    r.send('stopped')
    r.send('claim', ready=True, inputs=r.inputs())
    assert r.sentlist == [MOVE1]


def test_p2_unreceived_return_refreshed_before_deadline(make):
    r = receipt(make(stop_timeout_ns=4 * SEC))
    r.controller.return_timeout_ns = 45 * SEC
    r.send('cancel')
    assert unreceived(r) == []
    r.now += 4 * SEC - 2 * MS
    r.send('stopped')
    r.send('claim', ready=True, inputs=r.inputs())
    assert r.sentlist == [MOVE1, BASE]
