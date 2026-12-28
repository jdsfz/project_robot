"""
A handover goal that Nav2 aborted, e.g. behind a near obstacle (A: 3/3 ABORTED).

C stops at the operator's decision and never sends the goal again by itself. One operator
resume per mission may retry it; a later one is refused as abort_retry_used. The rule and
the name are C provisional for mock and Gazebo only, not agreed with A or D; env=real keeps
the rule without a limit.
"""

from dataclasses import fields
import json

import pytest
from robot_mission.fixed_mission import Mission
from robot_mission.mission_bridge import MissionBridge
from test_mission_node import _receipt, GAZEBO, MS, ros, Run  # noqa: F401 - ros is a fixture


class LimitRun(Run):
    """Run with the simulation limit on, as env=mock and env=gazebo start it."""

    limit = True

    def make(self, once):
        return MissionBridge(
            self.path, publish=self.sent.append,
            log=lambda level, text: self.logs.append(text),
            command_ready=lambda: self.ready,
            limit_abort_retry=self.limit)


class RealRun(LimitRun):
    limit = False


@pytest.fixture(name='make')
def run_factory(tmp_path):
    runs = []

    def factory(*, file=False, limit=True):
        kind = LimitRun if limit else RealRun
        runs.append(kind(str(tmp_path / 'm.db') if file else ':memory:'))
        return runs[-1]

    yield factory
    for run in runs:
        run.bridge.close()


def moves(r):
    return r.kinds().count('move')


def resume(r, request_id=None):
    return r.bridge.resume(r.now, r.mono, request_id=request_id)


def refused(r, *reasons, request_id=None):
    """Check that a resume is refused for exactly these reasons and moves nothing."""
    before = r.state, moves(r)
    ok, message = resume(r, request_id)
    assert not ok
    assert message.removeprefix('refused: ').split(',') == list(reasons), message
    assert (r.state, moves(r)) == before


def moving(make, **kw):
    r = make(**kw)
    r.step()
    assert r.approve()[0]
    r.reply('accepted')
    return r


def fresh(r):
    """Report what a resume needs: a new B frame and a new stop, both after the wait began."""
    r.step()
    r.reply('stopped')


def abort(r, stop=True):
    """End the current handover goal as aborted; with stop, up to the operator wait."""
    r.reply('aborted')
    if stop:
        r.reply('stopped')
        m = r.state
        assert (m.phase, m.reason, m.recovering) == ('operator_wait', 'goal_aborted', False)


def retried(make, **kw):
    """Return a run whose one retry was aborted as well."""
    r = moving(make, **kw)
    abort(r)
    fresh(r)
    assert resume(r)[0]
    r.reply('accepted')
    abort(r)
    fresh(r)
    return r


def test_abort_never_retries_by_itself(make):
    r = moving(make)
    abort(r)
    for _ in range(50):
        fresh(r)
    assert r.kinds() == ['move'] and r.state.phase == 'operator_wait'


def test_one_retry_then_further_resumes_are_refused(make):
    r = moving(make)
    first = r.state.goal
    abort(r)
    fresh(r)
    ok, message = resume(r)
    assert ok, message
    assert moves(r) == 2 and r.state.goal != first
    r.reply('accepted')
    abort(r)
    for n in range(3):
        fresh(r)
        refused(r, 'abort_retry_used', request_id=f'again-{n}')
    log = r.bridge.controller.db.execute(
        "SELECT data FROM dispatch_log WHERE kind='refused' ORDER BY seq DESC LIMIT 1").fetchone()
    assert json.loads(log[0])['reasons'] == ['abort_retry_used']


def test_resume_clears_the_reason_and_the_log_keeps_it(make):
    r = moving(make)
    abort(r)
    fresh(r)
    assert resume(r)[0]
    assert r.state.phase == 'sent' and r.state.reason == ''
    r.reply('accepted')
    assert (r.state.phase, r.state.reason) == ('moving', '')
    log = r.bridge.controller.db.execute(
        "SELECT data FROM dispatch_log WHERE kind='resume' ORDER BY seq DESC LIMIT 1").fetchone()
    assert json.loads(log[0])['waited_for'] == 'goal_aborted'


def test_refused_resume_keeps_the_reason(make):
    r = moving(make)
    abort(r)          # no newer observation yet
    assert not resume(r)[0]
    assert (r.state.phase, r.state.reason) == ('operator_wait', 'goal_aborted')


def test_resent_retry_request_runs_once(make):
    r = moving(make)
    abort(r)
    fresh(r)
    assert resume(r, 'same')[0]
    refused(r, 'duplicate_request', request_id='same')
    r.reply('accepted')
    abort(r)
    fresh(r)
    refused(r, 'duplicate_request', request_id='same')
    assert moves(r) == 2


def test_repeated_abort_report_does_not_use_the_retry(make):
    r = moving(make)
    abort(r)
    for _ in range(3):
        r.reply('aborted')
    fresh(r)
    assert resume(r)[0]


def test_retry_needs_a_confirmed_stop(make):
    r = moving(make)
    abort(r, stop=False)
    r.step()
    refused(r, 'not_waiting')                # still waiting for the stop
    r.reply('stopped')
    for _ in range(6):                       # 0.6 s: the stop is older than the freshness
        r.step()
    refused(r, 'stop_evidence')
    r.reply('stopped')
    assert resume(r)[0]


def test_retry_needs_a_new_observation(make):
    r = moving(make)
    abort(r)
    refused(r, 'old_observation')            # the frame is from before the wait
    fresh(r)
    assert resume(r)[0]


@pytest.mark.parametrize('frame', [
    {'tracks': (2,)}, {'tracks': ()}, {'session': 's9'}, {'position_valid': False}])
def test_retry_needs_the_same_target(make, frame):
    r = moving(make)
    abort(r)
    r.step(**frame)
    r.reply('stopped')
    assert not resume(r)[0]
    assert moves(r) == 1


def test_retry_needs_a_ready(make):
    r = moving(make)
    abort(r)
    fresh(r)
    r.ready = False
    refused(r, 'robot_ready')
    r.ready = True
    assert resume(r)[0]                      # a refusal does not use the retry


def test_retry_refused_during_an_emergency_stop(make):
    r = moving(make)
    abort(r)
    fresh(r)
    r.bridge.on_estop(True, r.now, r.mono)
    refused(r, 'estop_active')


def test_resume_whose_move_never_went_out_does_not_use_the_retry(make):
    """The claim after the resume refuses: the robot got no goal, so the retry is left."""
    r = moving(make)
    abort(r)
    fresh(r)
    claim, r.bridge._claim = r.bridge._claim, lambda now, mono: None
    assert resume(r)[0]
    r.bridge._claim = claim
    assert r.state.phase == 'pending'
    r.now += 20 * MS
    r.frame(tracks=())                       # target lost before the claim
    assert r.state.phase == 'operator_wait' and moves(r) == 1
    fresh(r)
    assert resume(r)[0] and moves(r) == 2


def test_the_retry_counts_however_it_ends(make):
    r = moving(make)
    abort(r)
    fresh(r)
    assert resume(r)[0]
    r.reply('accepted')
    r.step(tracks=())                        # target lost on the retry, no second abort
    r.reply('canceled')
    r.reply('stopped')
    assert r.state.phase == 'operator_wait' and r.state.reason != 'goal_aborted'
    fresh(r)
    refused(r, 'abort_retry_used')


def test_resumes_without_an_abort_are_not_limited(make):
    r = moving(make)
    for n in range(3):
        r.step(tracks=())
        r.reply('canceled')
        r.reply('stopped')
        fresh(r)
        assert resume(r)[0], n
        r.reply('accepted')
    abort(r)                                 # the first abort still leaves its one retry
    fresh(r)
    assert resume(r)[0]


def test_retry_that_arrives_goes_on_as_usual(make):
    r = moving(make)
    abort(r)
    fresh(r)
    assert resume(r)[0]
    r.reply('accepted')
    _receipt(r)
    assert r.bridge.receive(r.now, r.mono)[0]
    assert r.state.point == 'base' and moves(r) == 3


def test_cancel_still_ends_the_mission(make):
    r = retried(make)
    assert r.cancel()[0]
    assert r.state.phase == 'cancelled' and moves(r) == 2


def test_return_without_receipt_is_still_possible(make):
    r = retried(make)
    ok, message = r.bridge.return_unreceived(r.now, r.mono)
    assert ok, message
    assert r.state.point == 'base' and r.sent[-1]['point'] == 'base'


def test_aborted_return_stays_locked(make):
    r = retried(make)
    assert r.bridge.return_unreceived(r.now, r.mono)[0]
    r.reply('accepted')
    r.reply('aborted')
    r.reply('stopped')
    m = r.state
    assert (m.phase, m.recovering, m.reason) == ('failed', True, 'return_failed')
    fresh(r)
    refused(r, 'not_waiting')


@pytest.mark.parametrize('build', ['aborted', 'retried'])
def test_restart_locks_and_gives_no_new_retry(make, build):
    r = (retried if build == 'retried' else _aborted)(make, file=True)
    c = r.bridge.controller
    used, before = c._abort_retried(r.state), moves(r)
    assert used is (build == 'retried')
    r.restart()
    assert (r.state.recovering, r.state.reason) == (True, 'restart')
    assert r.bridge.controller._abort_retried(r.state) is used  # from events
    for _ in range(3):
        fresh(r)
    refused(r, 'not_waiting')
    assert moves(r) == before
    # Existing rule: the new process does not take the stop of a goal that had ended
    # before, so recover stays refused and the operator closes the mission on site.
    assert 'stop_evidence' in r.bridge.recover(r.now, r.mono)[1]
    ok, message = r.bridge.close_on_site(True, r.now, r.mono)
    assert ok, message
    assert r.state.phase == 'cancelled' and moves(r) == before


def _aborted(make, **kw):
    r = moving(make, **kw)
    abort(r)
    return r


@pytest.mark.parametrize('file', [False, True])
def test_without_the_flag_resumes_stay_unlimited(make, file):
    """env=real: the rule before the limit, also on a database the simulation wrote."""
    r = retried(make, file=file, limit=file)
    if file:                                 # same history, opened without the flag
        refused(r, 'abort_retry_used')
        r.bridge.controller.limit_abort_retry = False
    for n in range(3):
        fresh(r)
        ok, message = resume(r)
        assert ok, message
        assert moves(r) == 3 + n
        r.reply('accepted')
        abort(r)


def test_off_unless_asked_for(tmp_path):
    kw = {'publish': None, 'log': lambda *a: None, 'command_ready': None}
    for given, value in (({}, False), ({'limit_abort_retry': True}, True),
                         ({'limit_abort_retry': 'real'}, False)):
        bridge = MissionBridge(':memory:', **kw, **given)
        assert bridge.controller.limit_abort_retry is value
        bridge.close()


def test_snapshot_has_no_new_field(make):
    """D and older versions read the snapshot: its fields stay as they were."""
    names = {f.name for f in fields(Mission)}
    r = retried(make)
    assert not [n for n in names | set(r.state.basis) if 'abort' in n]
    assert 'abort' not in ' '.join(r.bridge.mission_state(r.now, r.mono))


class NoOnboard:
    """Stands in for the onboard judge and the decision feed: no thread, no network."""

    closed = False

    def update(self, context):
        return {}

    def submit(self, event):
        return False

    def close(self):
        self.closed = True


@pytest.mark.parametrize('env, limit', [('mock', True), ('gazebo', True), ('real', False)])
def test_node_sets_the_flag_from_env(ros, monkeypatch, env, limit):  # noqa: F811
    make, mission_node = ros
    made = []
    # A real node would start the internet check and the feed sender: never in a test.
    monkeypatch.setattr(mission_node, 'onboard_parts',
                        lambda: made.append((NoOnboard(), NoOnboard())) or made[-1])
    params = [] if env == 'mock' else [p for p in GAZEBO if p[0] != 'env'] + [('env', env)]
    if env == 'real':
        params = [p for p in params if p[0] != 'use_sim_time']
    node = make(params)
    try:
        assert node.env == env
        assert node.bridge.controller.limit_abort_retry is limit
        assert len(made) == (env == 'real') and (node.onboard is not None) == (env == 'real')
    finally:
        node.close_onboard()
    assert all(part.closed for parts in made for part in parts)


def test_clock_and_time_do_not_restore_the_retry(make):
    r = retried(make)
    for _ in range(100):
        r.step()
    r.now += 20 * MS
    fresh(r)
    refused(r, 'abort_retry_used')
