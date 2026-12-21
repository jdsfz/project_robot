"""C-A9 #8: a return cancelled by A's emergency stop continues on one operator resume.

Rules and names (operator_wait with point base, reasons estop / estop_return, goal ID
<mission>/base/<n>, on_estop) are C provisional, not agreed with A or D.
"""

import json

MS = 1_000_000

import pytest

from test_mission_node import _receipt, Run


@pytest.fixture
def make(tmp_path):
    runs = []

    def factory(*, file=False):
        runs.append(Run(str(tmp_path / 'm.db') if file else ':memory:'))
        return runs[-1]

    yield factory
    for run in runs:
        run.bridge.close()


def est(r, active):
    r.bridge.on_estop(active, r.now, r.mono)


def returning(make, *, file=False):
    """A mission whose return goal <mid>/base A has accepted."""
    r = make(file=file)
    r.step()
    assert r.approve()[0]
    r.reply('accepted')
    _receipt(r)
    est(r, False)
    assert r.bridge.receive(r.now, r.mono)[0]
    assert r.state.goal == r.state.mid + '/base'
    r.reply('accepted')
    assert r.state.phase == 'moving' and moves(r) == 2
    return r


def moves(r):
    return r.kinds().count('move')


def resume(r):
    return r.bridge.resume(r.now, r.mono)


def waiting(r, reason='estop_return'):
    m = r.state
    assert (m.phase, m.point, m.recovering, m.reason) == (
        'operator_wait', 'base', False, reason)


def locked(r):
    m = r.state
    assert (m.phase, m.recovering, m.reason) == ('failed', True, 'return_failed')


def release(r):
    """Release, then a stop report after it: what a resume needs."""
    est(r, False)
    r.reply('stopped')
    est(r, False)


@pytest.mark.parametrize('order', ['estop_canceled_stopped', 'canceled_estop_stopped',
                                   'estop_on_off_then_canceled'])
def test_event_orders_that_wait_for_the_operator(make, order):
    r = returning(make)
    if order == 'estop_canceled_stopped':
        est(r, True)
        r.reply('canceled')
    elif order == 'canceled_estop_stopped':
        r.reply('canceled')
        est(r, True)
    else:
        est(r, True)
        est(r, False)
        r.reply('canceled')
    r.reply('stopped')
    waiting(r)
    assert moves(r) == 2
    for _ in range(10):  # no automatic restart, not even on release
        r.step()
        est(r, False)
    assert moves(r) == 2


def test_one_resume_sends_one_new_return_goal_and_completes(make):
    r = returning(make)
    old = r.state.goal
    est(r, True)
    r.reply('canceled')
    r.reply('stopped')
    ok, message = resume(r)
    assert not ok and 'estop_active' in message
    est(r, False)
    ok, message = resume(r)   # the stop evidence predates the release
    assert not ok and 'stop_evidence' in message
    r.reply('stopped')
    est(r, False)
    r.bridge.frame = None     # no B frame or target is needed for a return
    ok, message = resume(r)
    assert ok, message
    new = r.state.goal
    assert new == r.state.mid + '/base/1' and new != old
    assert moves(r) == 3
    assert r.sent[-1]['goal'] == new
    assert r.sent[-1]['point'] == 'base' and r.state.phase == 'sent'
    r.step()                  # B is back; the wait is still over
    ok, message = resume(r)   # single: the wait is over
    assert not ok and 'not_waiting' in message
    assert moves(r) == 3
    row = r.bridge.controller.db.execute(
        "SELECT data FROM dispatch_log WHERE kind='resume_return'").fetchall()
    assert len(row) == 1 and json.loads(row[0][0])['previous_goal'] == old
    r.reply('accepted')
    r.reply('success')
    r.reply('stopped')
    assert r.state.phase == 'completed' and r.state.received


def test_late_events_of_the_old_return_goal_are_ignored(make):
    r = returning(make)
    old = r.state.goal
    est(r, True)
    r.reply('canceled')
    r.reply('stopped')
    release(r)
    assert resume(r)[0]
    for event in ('canceled', 'success', 'stopped', 'aborted'):
        r.reply(event, goal=old)
        assert r.state.phase == 'sent' and not r.state.result
    r.reply('accepted')
    assert r.state.phase == 'moving'


def test_a_second_emergency_stop_waits_again(make):
    r = returning(make)
    est(r, True)
    r.reply('canceled')
    r.reply('stopped')
    release(r)
    assert resume(r)[0]
    r.reply('accepted')
    est(r, True)
    r.reply('canceled')
    r.reply('stopped')
    waiting(r)
    release(r)
    assert resume(r)[0]
    assert r.state.goal.endswith('/base/2') and moves(r) == 4


@pytest.mark.parametrize('case', ['no_estop', 'estop_after_stopped', 'aborted',
                                  'estop_before_claim'])
def test_ordinary_failures_still_lock(make, case):
    r = returning(make)
    if case == 'no_estop':
        r.reply('canceled')
        r.reply('stopped')
    elif case == 'estop_after_stopped':
        r.reply('canceled')
        r.reply('stopped')
        est(r, True)
    elif case == 'aborted':
        est(r, True)
        r.reply('aborted')
        r.reply('stopped')
    else:
        # The emergency stop came and went before the return was claimed.
        m = r.state
        r.bridge.controller.db.execute(
            "UPDATE events SET snapshot=json_set(snapshot,'$.estop_ns',?) "
            'WHERE seq=(SELECT max(seq) FROM events)', (m.claim_ns - 1,))
        r.reply('canceled')
        r.reply('stopped')
    locked(r)
    release(r)
    ok, message = resume(r)
    assert not ok and 'not_waiting' in message
    assert moves(r) == 2


def test_rejected_return_with_estop_still_locks(make):
    r = make()
    r.step()
    assert r.approve()[0]
    r.reply('accepted')
    _receipt(r)
    assert r.bridge.receive(r.now, r.mono)[0]
    est(r, True)
    r.reply('rejected')
    locked(r)


def test_operator_cancel_during_the_estop_closes_as_before(make):
    r = returning(make)
    est(r, True)
    assert r.cancel() == (True, 'requested')
    r.reply('canceled')
    r.reply('stopped')
    assert r.state.phase == 'cancelled'
    release(r)
    ok, message = resume(r)
    assert not ok
    assert r.kinds()[-1] == 'cancel' and moves(r) == 2


def _wait(make):
    r = returning(make)
    est(r, True)
    r.reply('canceled')
    r.reply('stopped')
    waiting(r)
    return r


def test_resume_refused_when_estop_unknown(make):
    r = _wait(make)
    for _ in range(7):  # no estop report for 0.7 s > freshness
        r.step()
    r.reply('stopped')
    ok, message = resume(r)
    assert not ok and 'estop_unknown' in message
    assert moves(r) == 2


def test_resume_refused_with_stale_stop(make):
    r = _wait(make)
    est(r, False)
    r.reply('stopped')
    for _ in range(6):
        r.step()
        est(r, False)
    ok, message = resume(r)
    assert not ok and 'stop_evidence' in message


def test_resume_refused_when_a_not_ready(make):
    r = _wait(make)
    release(r)
    r.ready = False
    ok, message = resume(r)
    assert not ok and 'robot_ready' in message
    assert moves(r) == 2


def test_resume_refused_after_a_restarted(make):
    r = _wait(make)
    r.now += 20 * 1_000_000
    r.status('heartbeat', session='a2')
    release(r)
    ok, message = resume(r)
    assert not ok and 'robot_session' in message
    assert moves(r) == 2


def test_wait_does_not_accept_return_unreceived_or_handover_resume(make):
    r = _wait(make)
    release(r)
    ok, message = r.bridge.return_unreceived(r.now, r.mono)
    assert not ok and 'not_waiting' in message
    assert not r.state.unreceived
    c = r.bridge.controller
    assert c.resume('x1', 'op', r.bridge.frame, r.bridge.inputs(r.mono), now=r.now) == [
        'not_waiting']


def test_cancel_ends_the_wait(make):
    r = _wait(make)
    assert r.cancel()[0]
    assert r.state.phase == 'cancelled'


def test_c_restart_turns_the_wait_into_the_lock(make):
    r = returning(make, file=True)
    est(r, True)
    r.reply('canceled')
    r.reply('stopped')
    r.restart()
    assert r.state.recovering and r.state.reason == 'restart'
    r.step()
    release(r)
    ok, message = resume(r)
    assert not ok and 'not_waiting' in message


def test_pending_return_behind_an_active_estop_waits_for_the_operator(make):
    r = make()
    r.step()
    assert r.approve()[0]
    r.reply('accepted')
    _receipt(r)
    handover = r.state.goal
    est(r, True)
    assert r.bridge.receive(r.now, r.mono)[0]
    waiting(r, 'estop')
    assert r.kinds() == ['move']
    for _ in range(5):
        r.step()
        est(r, False)
    assert moves(r) == 1   # the release starts nothing
    r.reply('stopped', goal=handover)
    est(r, False)
    ok, message = resume(r)
    assert ok, message
    assert r.state.goal.endswith('/base/1') and moves(r) == 2


def test_initial_handover_claim_is_retried_on_tick(make):
    """Characterization (not changed here): an approved first goal that could not be
    claimed stays pending and starts on a later tick once its full recheck passes."""
    r = make()
    r.step()
    target = ('fake_cctv_0', 's0', 1)
    c = r.bridge.controller
    assert c.approve('m-1', target, r.bridge.frame, session='a1', now=r.now,
                     inputs=r.bridge.inputs(r.mono, r.now))
    r.ready = False
    r.step()
    assert r.kinds() == [] and r.state.phase == 'pending'
    r.ready = True
    r.step()
    assert r.kinds() == ['move']


def test_estop_report_is_validated(make):
    r = make()
    r.bridge.on_estop('true', r.now, r.mono)
    assert r.bridge.estop_state(r.mono) == ('unknown', 0)
    est(r, True)
    assert r.bridge.estop_state(r.mono)[0] == 'active'
    assert r.bridge.mission_state(r.now, r.mono)['estop'] == 'active'
    r.freeze(600 * 1_000_000)
    assert r.bridge.estop_state(r.mono) == ('unknown', 0)


def test_full_path_from_a_link_reports(make):
    """ALink.estop_report -> MissionBridge.on_estop, as mission_node passes each report."""
    from types import SimpleNamespace as NS

    from robot_mission import a_link
    link = a_link.ALink({'handover': [0.2, 2.9, 0.0], 'base': [-1.6, 2.9, 0.0]},
                        log=lambda level, text: None)

    def report(reason):
        link.on_status(NS(session='a1', battery_percent=80.0, pose_valid=True,
                          stop_reason=reason, charging=False,
                          pose=NS(position=NS(x=0.0, y=0.0)), goal_id='', nav_state=0),
                       r.now, r.mono)
        active = link.estop_report(r.mono)
        if active is not None:
            r.bridge.on_estop(active, r.now, r.mono)

    r = returning(make)
    report(a_link.STOP_ESTOP)
    r.reply('canceled')
    report(a_link.STOP_ESTOP)
    r.reply('stopped')
    waiting(r)
    report(a_link.STOP_ESTOP)
    assert 'estop_active' in resume(r)[1]
    report(a_link.STOP_NONE)
    r.reply('stopped')
    report(a_link.STOP_NONE)
    ok, message = resume(r)
    assert ok, message
    assert moves(r) == 3 and r.sent[-1]['goal'].endswith('/base/1')


def test_estop_before_a_accepts_the_resumed_return_cancels_it(make):
    """A cancels only goals live when its stop comes on; C cancels the rest (C-A9 #3)."""
    r = _wait(make)
    release(r)
    assert resume(r)[0]
    before = r.kinds()
    est(r, True)                       # the new goal is sent, not yet accepted
    assert r.kinds() == before + ['cancel']
    assert r.sent[-1]['goal'] == r.state.goal
    r.reply('accepted')
    for _ in range(3):
        r.step()
        est(r, True)
    assert r.kinds() == before + ['cancel']   # one automatic cancel
    r.reply('canceled')
    r.reply('stopped')
    waiting(r)                          # C's own cancel still counts as the estop's
    release(r)
    assert resume(r)[0] and r.state.goal.endswith('/base/2')


def test_first_goal_approved_but_unclaimed_is_dropped_by_the_estop(make):
    """On the real link an estop is also sensors_ok False: a first goal approved but not
    claimed would start by itself after the release. The estop drops the approval."""
    r = make()
    flag = {'ok': True}
    r.bridge.robot_inputs = lambda mono: {'battery': 1.0, 'sensors_ok': flag['ok'],
                                          'robot_xy': None}
    r.step()
    c = r.bridge.controller
    assert c.approve('m-1', ('fake_cctv_0', 's0', 1), r.bridge.frame, session='a1',
                     now=r.now, inputs=r.bridge.inputs(r.mono, r.now))
    flag['ok'] = False
    est(r, True)
    assert (r.state.phase, r.state.reason) == ('cancelled', 'estop')
    flag['ok'] = True
    for _ in range(5):
        r.step()
        est(r, False)
    assert r.kinds() == []


# Handover and follow_target (task 20261221T102713-0366f31a) -------------------

def _handover_moving(make):
    r = make()
    r.step()
    est(r, False)
    assert r.approve()[0]
    r.reply('accepted')
    assert r.state.phase == 'moving'
    return r


def test_handover_estop_halts_cancels_once_and_waits(make):
    r = _handover_moving(make)
    goal = r.state.goal
    est(r, True)
    assert r.kinds() == ['move', 'cancel'] and r.sent[-1]['goal'] == goal
    assert (r.state.phase, r.state.reason) == ('halting', 'estop')
    for _ in range(3):
        r.step()
        est(r, True)
    assert r.kinds() == ['move', 'cancel']
    r.reply('canceled')
    r.reply('stopped')
    assert (r.state.phase, r.state.reason) == ('operator_wait', 'estop')
    ok, message = resume(r)
    assert not ok and 'estop_active' in message
    for _ in range(5):          # the release starts nothing
        r.step()
        est(r, False)
    assert r.kinds() == ['move', 'cancel']
    r.reply('stopped')
    est(r, False)
    r.step()
    est(r, False)
    ok, message = resume(r)     # explicit operator resume still works
    assert ok, message
    assert r.kinds() == ['move', 'cancel', 'move']


def test_handover_estop_before_acceptance_cancels(make):
    r = make()
    r.step()
    est(r, False)
    assert r.approve()[0]
    est(r, True)                  # sent, not yet accepted by A
    assert r.kinds() == ['move', 'cancel'] and r.state.phase == 'halting'
    r.reply('accepted')
    assert r.state.phase == 'halting'
    r.reply('canceled')
    r.reply('stopped')
    assert r.state.phase == 'operator_wait'


def test_operator_cancel_during_a_handover_estop_closes(make):
    r = _handover_moving(make)
    est(r, True)
    assert r.cancel()[0]
    r.reply('canceled')
    r.reply('stopped')
    assert r.state.phase == 'cancelled'


def test_approve_auto_and_return_unreceived_refused_while_estop_on(make):
    r = make()
    r.step()
    est(r, True)
    assert r.approve() == (False, 'estop_active')
    assert r.kinds() == [] and r.state is None
    r2 = _handover_moving(make)
    r2.reply('aborted')
    r2.reply('stopped')
    assert r2.state.phase == 'operator_wait'
    est(r2, True)
    ok, message = r2.bridge.return_unreceived(r2.now, r2.mono)
    assert not ok and 'estop_active' in message


def test_auto_dispatch_waits_while_estop_on(make):
    r = make()
    r.step()
    est(r, True)
    assert r.bridge.auto_on(r.now, r.mono)[0]
    for _ in range(3):
        r.step()
        est(r, True)
    assert r.kinds() == [] and r.state is None
    assert r.bridge.mission_state(r.now, r.mono)['auto_hold_reasons'] == ['estop_active']


@pytest.fixture
def follow(tmp_path):
    from test_follow_mission import Run as FollowRun
    runs = []

    def build(**kw):
        runs.append(FollowRun(tmp_path / f'f{len(runs)}.db', **kw))
        return runs[-1]
    yield build
    for f in runs:
        f.controller.close()


def test_follow_replacing_behind_estop_never_issues_the_next_goal(follow):
    f = follow().replacing()
    before = list(f.sentlist)
    f.sent(f.controller.estop(True, now=f.now + 1))
    f.now += 1
    assert (f.phase, f.state.reason) == ('halting', 'estop')
    assert f.sentlist == before          # its cancel was sent already
    f.send('canceled')
    f.send('stopped')
    assert f.phase == 'operator_wait'
    f.claim(f.frame(5.0))
    f.watch(f.frame(5.0))
    assert f.sentlist == before          # no replacement goal


def test_follow_pending_replacement_waits_for_the_operator(follow):
    f = follow().replacing()
    f.send('canceled')
    f.send('stopped')
    assert f.phase == 'pending' and f.state.issued == 1
    before = list(f.sentlist)
    f.now += 1
    f.sent(f.controller.estop(True, now=f.now))
    assert (f.phase, f.state.reason) == ('operator_wait', 'estop')
    f.claim(f.frame(5.0))
    assert f.sentlist == before


def test_follow_moving_estop_halts_with_one_cancel(follow):
    f = follow().moving()
    f.now += 1
    f.sent(f.controller.estop(True, now=f.now))
    assert f.sentlist[-1][0] == 'cancel' and f.phase == 'halting'
    f.see(5.0, after=200 * MS)           # a moved target replaces nothing now
    assert f.phase == 'halting' and [k for k, _ in f.sentlist].count('cancel') == 1


# D TCP resume after A's own emergency stop (task 20261221T105303-4be65d6e) --------

def test_external_estop_then_d_tcp_resume_sends_one_new_base_goal(tmp_path):
    """stop_reason 2 from A (no operator cancel) -> estop wait -> D 'resume' over the
    console protocol, with no camera data, -> exactly one new return goal."""
    from types import SimpleNamespace as NS

    from robot_mission import a_link
    from test_d_link import Glue, request

    g = Glue()
    r = g.r
    link = a_link.ALink({'handover': [0.2, 2.9, 0.0], 'base': [-1.6, 2.9, 0.0]},
                        log=lambda level, text: None)

    def report(reason):
        link.on_status(NS(session='a1', battery_percent=80.0, pose_valid=True,
                          stop_reason=reason, charging=False,
                          pose=NS(position=NS(x=0.0, y=0.0)), goal_id='', nav_state=0),
                       r.now, r.mono)
        r.bridge.on_estop(link.estop_report(r.mono), r.now, r.mono)

    def beat():   # heartbeat only: no B frame from here on
        r.now += 100 * MS
        r.status('heartbeat')

    try:
        r.step()
        report(a_link.STOP_NONE)
        assert g.send(request('D-1', 'approve'))[0]['accepted']
        r.reply('accepted')
        _receipt(r)
        assert g.send(request('D-2', 'pickup', g.mid))[0]['accepted']
        r.reply('accepted')
        assert g.of('state', g.step())[-1]['state'] == 'RETURNING'
        old = r.state.goal
        moves = [c['goal'] for c in r.sent if c['kind'] == 'move']

        report(a_link.STOP_ESTOP)           # A's own e-stop; D sent no cancel
        r.reply('canceled')
        report(a_link.STOP_ESTOP)
        r.reply('stopped')
        state = g.of('state', g.step())[-1]
        assert state['state'] == 'OPERATOR_WAIT' and r.state.reason == 'estop_return'

        [reply] = g.send(request('D-3', 'resume', g.mid))
        assert not reply['accepted'] and 'estop_active' in reply['reasons']

        r.bridge.frame = None               # camera gone for the rest of the test
        beat()
        report(a_link.STOP_NONE)
        r.reply('stopped')
        report(a_link.STOP_NONE)
        assert [c['goal'] for c in r.sent if c['kind'] == 'move'] == moves  # no restart

        [reply] = g.send(request('D-4', 'resume', g.mid))
        assert reply['accepted'], reply
        new = [c for c in r.sent if c['kind'] == 'move'][len(moves):]
        assert len(new) == 1 and new[0]['point'] == 'base'
        assert new[0]['goal'] == g.mid + '/base/1' != old
        [reply] = g.send(request('D-4', 'resume', g.mid))   # a resend runs nothing
        assert len([c for c in r.sent if c['kind'] == 'move']) == len(moves) + 1

        r.reply('accepted')
        [a] = g.of('a_result', g.step())
        assert a['request_id'] == 'D-4' and a['ok'] and a['goal_id'] == new[0]['goal']
        r.reply('success')
        r.reply('stopped')
        beat()
        assert g.of('state', g.step())[-1]['state'] == 'SUCCEEDED'
        assert len([c for c in r.sent if c['kind'] == 'move']) == len(moves) + 1
    finally:
        r.bridge.close()
