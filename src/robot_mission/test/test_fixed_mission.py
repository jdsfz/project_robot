"""Virtual clock, B replay and mock A command sink."""

from copy import deepcopy
import json
from pathlib import Path
import sqlite3
from types import SimpleNamespace

import pytest

from robot_mission.fixed_mission import Controller
from robot_mission.observation_intake import time_to_ns


class Rehearsal:
    def __init__(self, path):
        self.path = path
        replay = Path(__file__).parent / 'fixtures/day2_observation_replay.json'
        cases = json.loads(replay.read_text(), object_hook=lambda d: SimpleNamespace(**d)).cases
        case = next(c for c in cases if c.name == 'normal')
        self.frame = case.frame
        self.target = (case.frame.camera_id, case.frame.session_id, 1)
        self.now = time_to_ns(case.now)
        self.commands = []
        self.controller = Controller(path, freshness_ns=100_000_000, mock_approval=True)
        assert self.approve()

    def approve(self, mid='m1'):
        return self.controller.approve(mid, self.target, self.frame, session='a1',
                                       now=self.now, ready=True)

    def send(self, event, **updates):
        self.now += 1_000_000
        if event == 'receive' and 'frame' not in updates:
            updates['frame'] = self.seen_again()
        args = dict(goal=self.controller.state.goal, session='a1', stamp=self.now,
                    frame=self.frame, ready=True, now=self.now)
        cmd = self.controller.handle(event, **(args | updates))
        if cmd:
            self.commands.append((cmd.kind, cmd.goal))

    def seen_again(self):
        """Return the same target captured now: a receipt needs a view after the stop."""
        frame = deepcopy(self.frame)
        at = SimpleNamespace(sec=self.now // 10**9, nanosec=self.now % 10**9)
        frame.header.stamp = at
        for ob in frame.observations:
            ob.last_seen = at
            ob.valid_until = SimpleNamespace(sec=at.sec + 1, nanosec=at.nanosec)
        return frame

    def restart(self):
        self.controller.close()
        self.controller = Controller(self.path, freshness_ns=100_000_000, mock_approval=True)

    @property
    def phase(self):
        return self.controller.state.phase


@pytest.fixture
def run(tmp_path):
    r = Rehearsal(tmp_path / 'mission.db')
    yield r
    r.controller.close()


def test_round_trip_and_duplicates(run):
    for event in ('claim', 'accepted', 'success', 'receive'):
        run.send(event)
        run.send(event)
        assert not run.approve()
        assert not run.approve('other')
    assert run.phase == 'await_stop'
    run.send('stopped', goal='old/handover')
    run.send('stopped', session='a0')
    run.send('stopped', stamp=run.controller.state.result_ns)
    run.now += 200_000_000
    run.send('stopped', stamp=run.now - 110_000_000)
    assert run.phase == 'await_stop'
    run.send('stopped')
    assert run.phase == 'receipt'
    run.send('receive', ready=False)
    assert not run.controller.state.received
    run.send('receive')
    run.send('receive')
    run.send('claim', ready=False)
    assert run.phase == 'pending'
    run.send('claim')
    run.send('claim')
    run.send('success')
    run.send('stopped', goal='m1/handover')
    assert run.phase == 'await_stop'
    run.send('stopped')
    assert run.phase == 'completed'
    run.restart()
    assert not run.approve()
    assert not run.approve('other')
    assert run.commands == [('move', 'm1/handover'), ('move', 'm1/base')]
    assert run.controller.db.execute(
        "SELECT count(*) FROM events WHERE event='receive'").fetchone() == (1,)


@pytest.mark.parametrize('before', [[], ['claim'], ['claim', 'accepted'],
                                    ['claim', 'success'], ['claim', 'success', 'stopped'],
                                    ['claim', 'success', 'stopped', 'receive'],
                                    ['claim', 'success', 'stopped', 'receive', 'claim']])
def test_cancel_race(run, before):
    for event in before:
        run.send(event)
    count, goal = len(run.commands), run.controller.state.goal
    for event in ('cancel', 'cancel', 'accepted', 'success', 'receive', 'claim'):
        run.send(event)
    if run.phase == 'cancelling':
        assert not run.approve('other')
        sent = len(run.commands)
        run.send('cancel')  # The final result is known: nothing left to cancel.
        assert len(run.commands) == sent
    run.send('stopped')
    run.send('receive')
    run.send('claim')
    assert run.phase == 'cancelled'
    live = bool(before) and before[-1] in ('claim', 'accepted')
    assert run.commands[count:] == [('cancel', goal)] * (2 * live)


@pytest.mark.parametrize('before', [[], ['claim'], ['claim', 'accepted'],
                                    ['claim', 'cancel'], ['claim', 'success', 'stopped'],
                                    ['claim', 'success', 'stopped', 'receive']])
def test_restart_requires_reconciliation(run, before):
    for event in before:
        run.send(event)
    count = len(run.commands)
    run.restart()
    for event in ('recover', 'claim', 'receive', 'claim'):
        run.send(event)
    assert run.controller.state.recovering
    assert not run.approve('other')
    run.send('cancel')
    run.send('canceled')
    run.send('stopped')
    assert run.controller.state.recovering
    run.send('recover')
    assert run.phase == 'cancelled'
    assert run.controller.state.received == ('receive' in before)
    assert all(kind == 'cancel' for kind, _ in run.commands[count:])


@pytest.mark.parametrize('event', ['claim', 'receive'])
def test_expiry(run, event):
    if event == 'receive':
        run.now += 890_000_000
        run.send('claim')
        run.send('success')
        run.send('stopped')
    run.now += 900_000_000 if event == 'claim' else 10_000_000
    run.send(event, frame=run.frame)
    run.send('claim')
    assert not run.controller.state.received
    assert len(run.commands) == int(event == 'receive')


def test_invalid_helmet_and_session(run):
    ob = run.frame.observations[0]
    ob.helmet.state, ob.helmet.confidence = 0, 0.0
    run.send('claim')
    ob.helmet.state, ob.helmet.confidence = 2, 0.9
    run.frame.session_id = 'new'
    run.send('claim')
    assert not run.commands


def test_storage_failure_no_command(run):
    run.controller.db.execute('PRAGMA query_only=ON')
    with pytest.raises(sqlite3.OperationalError):
        run.send('claim')
    assert run.phase == 'pending'
    assert not run.commands


def test_result_generated_before_cancel_arrives_late(run):
    run.send('claim')
    run.send('accepted')
    stamp = run.now
    run.send('cancel')
    run.send('success', stamp=stamp)
    assert run.phase == 'cancelling'
    run.send('stopped')
    assert run.phase == 'cancelled'
    assert run.commands == [('move', 'm1/handover'), ('cancel', 'm1/handover')]


def test_new_observation_while_busy_and_old_approval_after_close(run):
    run.frame.observations[0].observation_id = 'new'
    run.frame.header.stamp.nanosec += 1
    assert not run.approve('m2')
    run.send('cancel')
    assert not run.approve('m1')
    assert run.approve('m2')
    run.send('claim', goal='m1/handover')
    assert not run.commands


@pytest.mark.parametrize('result', ['canceled', 'aborted', 'success'])
def test_p2_base_return_deadline_reconciles_late_result_only_after_stop(run, result):
    from robot_mission.dispatch import Inputs
    c = run.controller
    c.return_timeout_ns = 45_000_000_000
    for event in ('claim', 'accepted', 'success', 'stopped', 'receive', 'claim', 'accepted'):
        run.send(event)
    deadline = c.state.claim_ns + c.return_timeout_ns
    inputs = Inputs(robot_session='a1', robot_stamp_ns=deadline - 1)
    assert c.watch(inputs, now=deadline - 1) is None
    assert run.phase == 'moving'
    cancel = c.watch(inputs, now=deadline)
    assert (cancel.kind, cancel.goal) == ('cancel', 'm1/base')
    assert c.state.live and c.state.cancel_sent and c.state.recovering
    assert (run.phase, c.state.reason) == ('failed', 'return_timeout')
    assert c.watch(inputs, now=deadline + 1) is None
    run.now = deadline + 1
    run.send('recover')
    run.send(result)
    run.send('recover')
    assert run.phase == 'failed' and c.state.recovering and not c.state.live
    run.send('stopped')
    assert run.phase == 'failed' and c.state.recovering
    assert not run.approve('other')
    run.send('recover')
    assert run.phase == 'cancelled' and not c.state.recovering


def test_base_return_has_no_deadline_by_default(run):
    from robot_mission.dispatch import Inputs
    for event in ('claim', 'accepted', 'success', 'stopped', 'receive', 'claim', 'accepted'):
        run.send(event)
    now = run.now + 50_000_000_000
    assert run.controller.watch(Inputs(robot_session='a1', robot_stamp_ns=now), now=now) is None
    assert run.phase == 'moving' and not run.controller.state.cancel_sent


def test_p2_deadline_requires_isolated_gazebo():
    from robot_mission.p0_runtime import p2_return_timeout_ns
    env = dict(P2_GAZEBO='1', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', GZ_IP='127.0.0.1',
               GZ_PARTITION='p2_trial', ROS_DOMAIN_ID='206')
    assert p2_return_timeout_ns(env) == 45_000_000_000
    for key in env:
        assert p2_return_timeout_ns({k: v for k, v in env.items() if k != key}) is None
    assert p2_return_timeout_ns(dict(env, ROS_STATIC_PEERS='x')) is None


@pytest.mark.parametrize('delta,expected', [(-1, 'completed'), (0, 'failed'), (1, 'failed')])
def test_p2_return_success_arrives_before_watchdog(run, delta, expected):
    c = run.controller
    c.return_timeout_ns = 45_000_000_000
    for event in ('claim', 'accepted', 'success', 'stopped', 'receive', 'claim', 'accepted'):
        run.send(event)
    run.now = c.state.claim_ns + c.return_timeout_ns + delta - 1_000_000
    run.send('success')
    run.send('stopped')
    assert run.phase == expected
    assert c.state.recovering == (expected == 'failed')
    assert not c.state.cancel_sent and not c.state.live


def test_p2_no_cancel_result_retries_once_without_unlocking(run):
    from dataclasses import replace
    from robot_mission.dispatch import Inputs
    c = run.controller
    c.return_timeout_ns = 45_000_000_000
    c.settings = replace(c.settings, response_timeout_ns=4_000_000_000)
    for event in ('claim', 'accepted', 'success', 'stopped', 'receive', 'claim', 'accepted'):
        run.send(event)
    deadline = c.state.claim_ns + c.return_timeout_ns
    for seconds, expected in [(0, True), (3, False), (4, True), (9, False)]:
        now = deadline + seconds * 1_000_000_000
        cmd = c.watch(Inputs(robot_session='a1', robot_stamp_ns=now), now=now)
        assert bool(cmd) == expected
        if cmd:
            assert (cmd.kind, cmd.goal) == ('cancel', 'm1/base')
        assert c.state.recovering and c.state.live and run.phase == 'failed'


def test_p2_storage_lock_does_not_disable_live_deadline(run):
    from robot_mission.dispatch import Inputs
    c = run.controller
    c.return_timeout_ns = 45_000_000_000
    for event in ('claim', 'accepted', 'success', 'stopped', 'receive', 'claim', 'accepted'):
        run.send(event)
    deadline = c.state.claim_ns + c.return_timeout_ns
    c.db.execute('PRAGMA query_only=ON')
    with pytest.raises(sqlite3.OperationalError):
        run.send('accepted')
    c.db.execute('PRAGMA query_only=OFF')
    inputs = Inputs(robot_session='a1', robot_stamp_ns=deadline - 1)
    assert c.watch(inputs, now=deadline - 1) is None
    assert c.state.recovering and c.state.reason == 'storage_failure'
    cancel = c.watch(inputs, now=deadline)
    assert (cancel.kind, cancel.goal) == ('cancel', 'm1/base')
    assert c.state.reason == 'storage_failure'
    assert c.watch(inputs, now=deadline + 1) is None


@pytest.mark.parametrize('tick_first', [True, False])
def test_p2_missing_pre_return_stop_cannot_dispatch_late(run, tick_first):
    from dataclasses import replace
    from robot_mission.dispatch import Inputs
    c = run.controller
    c.return_timeout_ns = 45_000_000_000
    c.settings = replace(c.settings, stop_timeout_ns=4_000_000_000)
    for event in ('claim', 'accepted', 'success', 'stopped', 'receive'):
        run.send(event)
    run.now += c.settings.stop_timeout_ns
    inputs = Inputs(robot_session='a1', robot_stamp_ns=run.now)
    if tick_first:
        assert c.watch(inputs, now=run.now) is None
    run.send('stopped', goal='m1/handover')
    assert c.state.recovering and c.state.reason == 'stop_timeout'
    run.send('claim')
    assert run.commands == [('move', 'm1/handover')]
