"""T-C-18, T-C-19 and the B-loss part of T-C-10 through the Controller, on a virtual clock."""

import json
import math
from types import SimpleNamespace as NS

import pytest

from robot_mission import observation_intake as intake
from robot_mission.dispatch import FIXED, FOLLOW, Inputs, Settings
from robot_mission.fixed_mission import Controller
from robot_mission.follow import FollowConfig

MS = 1_000_000
SEC = 1000 * MS
TARGET = ('cam', 's1', 7)
# Test values only; the team has not decided any of these.
CONFIG = FollowConfig(standoff_m=1.0, update_threshold_m=0.5, min_interval_ns=200 * MS)
SETTINGS = {'min_battery': 30.0, 'redispatch_ns': 50 * MS, 'cooldown_ns': 0, 'follow': CONFIG,
            'hazard_zones': [], 'response_timeout_ns': 2 * SEC, 'stop_timeout_ns': SEC,
            'frame_timeout_ns': 500 * MS}


def stamp(ns):
    return NS(sec=ns // SEC, nanosec=ns % SEC)


class Run:
    def __init__(self, path, delivery=FOLLOW, auto=False, **settings):
        self.path, self.settings = path, Settings(**(SETTINGS | settings))
        self.now, self.count, self.robot = 100 * SEC, 0, (0.0, 0.0)
        self.commands = []
        self.controller = Controller(path, freshness_ns=100 * MS, settings=self.settings)
        if auto:
            assert self.controller.enable_auto('on', 'op', self.inputs(), now=self.now) == []
            assert self.controller.auto_dispatch(
                'm1', TARGET, self.frame(), self.inputs(), now=self.now, delivery=delivery) == []
        else:
            assert self.controller.approve(
                'm1', TARGET, self.frame(), session='a1', now=self.now, inputs=self.inputs(),
                delivery=delivery)

    def inputs(self, **changes):
        values = {
            'confirmed': TARGET, 'source': TARGET[:2], 'source_ok': True, 'handover_point': 'h1',
            'map_version': 'map1', 'config_version': 'cfg1', 'loaded': True, 'sensors_ok': True,
            'battery': 80.0, 'robot_ready': True, 'robot_session': 'a1',
            'robot_stamp_ns': self.now, 'robot_xy': self.robot}
        return Inputs(**(values | changes))

    def frame(self, x=4.0, y=0.0, *, at=None, ob=None, **changes):
        at = self.now if at is None else at
        self.count += 1
        ppe = NS(state=intake.PPE_NOT_WORN, confidence=0.9, reason='',
                 confirmed_state=intake.PPE_NOT_WORN)
        seen = {
            'observation_id': f'o{self.count}', 'track_id': 7,
            'track_state': intake.TRACK_TRACKED, 'last_seen': stamp(at),
            'valid_until': stamp(at + 400 * MS), 'position_valid': True,
            'position': NS(x=x, y=y, z=0.0), 'helmet': ppe, 'vest': ppe, 'gloves': ppe}
        values = {
            'camera_id': 'cam', 'session_id': 's1',
            'header': NS(stamp=stamp(at), frame_id='map'),
            'source_status': intake.SOURCE_CAMERA_OK, 'observations': [NS(**(seen | (ob or {})))]}
        return NS(**(values | changes))

    def sent(self, cmd):
        if cmd:
            self.commands.append(cmd)
            live = self.live()
            assert len(live) <= 1, live

    def live(self):
        """Moves without a final result, judged from the recorded history."""
        done = {s['goal'] for s in self.history() if s['result']}
        return {c.goal for c in self.commands if c.kind == 'move'} - done

    def history(self):
        out = []
        for text, in self.controller.db.execute('SELECT snapshot FROM events ORDER BY seq'):
            data = json.loads(text)
            seq = f"/{data['goal_seq']}" if data['goal_seq'] and data['point'] != 'base' else ''
            out.append(data | {'goal': f"{data['mid']}/{data['point']}{seq}"})
        return out

    def see(self, x=4.0, y=0.0, *, after=10 * MS, inputs=None, **changes):
        self.now += after
        self.watch(self.frame(x, y, **changes), **(inputs or {}))

    def watch(self, frame=None, **inputs):
        self.sent(self.controller.watch(self.inputs(**inputs), now=self.now, frame=frame))

    def send(self, event, goal=None, **updates):
        self.now += MS
        args = {'stamp': self.now, 'now': self.now}
        if event == 'stopped' and not self.state.claim_ns:
            goal = goal or self.state.last_goal  # A only knows the goal that ended.
        self.sent(self.controller.handle(
            event, goal or self.state.goal, 'a1', **(args | updates)))

    def receive(self, *args, **changes):
        """Receipt on an observation captured after the stop was confirmed."""
        self.now += MS
        self.send('receive', frame=self.frame(*args, **changes), ready=True)

    def claim(self, frame=None, **inputs):
        self.send('claim', frame=frame, inputs=self.inputs(**inputs))

    def resume(self, request='r1', frame=None, delivery=None, **inputs):
        self.now += MS
        return self.controller.resume(request, 'op', frame or self.frame(),
                                      self.inputs(**inputs), now=self.now, delivery=delivery)

    def moving(self):
        self.claim()
        self.send('accepted')
        assert self.phase == 'moving'
        return self

    def replacing(self):
        self.moving()
        self.see(5.0, after=200 * MS)
        assert self.phase == 'replacing'
        return self

    def waiting(self):
        """Operator wait after a loss with a confirmed stop."""
        self.moving()
        self.see(ob={'track_state': intake.TRACK_TEMPORARILY_LOST})
        self.send('canceled')
        self.send('stopped')
        assert self.phase == 'operator_wait'
        return self

    def restart(self):
        self.controller.close()
        self.controller = Controller(self.path, freshness_ns=100 * MS, settings=self.settings)

    @property
    def state(self):
        return self.controller.state

    @property
    def phase(self):
        return self.state.phase

    @property
    def sentlist(self):
        return [(c.kind, c.goal) for c in self.commands]

    def log(self, kind):
        return [json.loads(d) for d, in self.controller.db.execute(
            'SELECT data FROM dispatch_log WHERE kind=? ORDER BY seq', (kind,))]


MOVE1, MOVE2 = ('move', 'm1/handover/1'), ('move', 'm1/handover/2')
CANCEL1, CANCEL2 = ('cancel', 'm1/handover/1'), ('cancel', 'm1/handover/2')


@pytest.fixture
def make(tmp_path):
    runs = []

    def build(**kw):
        runs.append(Run(tmp_path / f'{len(runs)}.db', **kw))
        return runs[-1]
    yield build
    for r in runs:
        r.controller.close()


# Opening and goal format ----------------------------------------------------

def test_first_goal_carries_pose_and_sequence(make):
    r = make().moving()
    cmd, = r.commands
    assert (cmd.kind, cmd.goal, cmd.goal_seq) == ('move', 'm1/handover/1', 1)
    assert (cmd.pose.x, cmd.pose.y, cmd.pose.yaw) == (3.0, 0.0, 0.0)
    assert r.state.delivery == FOLLOW
    assert tuple(r.state.reference) == (0.0, 0.0)


def test_fixed_mode_keeps_goal_id_and_never_replaces(make):
    r = make(delivery=FIXED).moving()
    r.see(9.0, after=300 * MS)
    assert r.sentlist == [('move', 'm1/handover')]
    assert r.commands[0].pose is None
    assert r.phase == 'moving'


@pytest.mark.parametrize('settings,inputs,reason', [
    ({'follow': None}, {}, 'follow_unset'), ({}, {'robot_xy': None}, 'robot_position'),
    ({}, {'robot_xy': (4.0, 0.0)}, 'no_direction'), ({'hazard_zones': None}, {}, 'invalid_area'),
    ({'drivable_areas': []}, {}, 'outside_drivable'),
    ({'hazard_zones': [{'zone_id': 'z', 'points': [[2, -1], [4, -1], [4, 1], [2, 1]]}]}, {},
     'in_hazard_zone')])
def test_follow_needs_a_safe_first_goal(make, settings, inputs, reason):
    r = make(delivery=FIXED, **settings)
    r.send('cancel')
    r.now += 60 * MS
    assert not r.controller.approve('m2', TARGET, r.frame(), session='a1', now=r.now,
                                    inputs=r.inputs(**inputs), delivery=FOLLOW)
    assert r.log('hold')[-1]['reasons'] == [reason]
    assert not r.controller.approve('m3', TARGET, r.frame(), session='a1', now=r.now,
                                    ready=True, delivery=FOLLOW)
    assert r.commands == []


def test_follow_does_not_need_fixed_point(make):
    r = make()
    r.claim(handover_point=None)
    assert r.sentlist == [MOVE1]


def test_round_trip_with_one_replacement(make):
    r = make().replacing()
    r.send('canceled')
    r.send('stopped')
    r.claim(r.frame(5.0))
    r.send('accepted')
    r.send('success')
    r.send('stopped')
    assert r.phase == 'receipt'
    r.receive(5.0)
    r.send('claim', ready=True, inputs=r.inputs())
    for event in ('accepted', 'success', 'stopped'):
        r.send(event)
    assert r.phase == 'completed'
    assert r.sentlist == [MOVE1, CANCEL1, MOVE2, ('move', 'm1/base')]
    assert r.commands[-1].pose is None


# Replacement (T-C-18) -------------------------------------------------------

@pytest.mark.parametrize('x,after,replaced', [
    (4.4, 300 * MS, False), (4.6, 300 * MS, True),
    (5.0, 100 * MS, False), (5.0, 200 * MS, True)])
def test_threshold_and_interval_from_first_issue(make, x, after, replaced):
    r = make().moving()
    r.see(x, after=after - MS)
    assert r.phase == ('replacing' if replaced else 'moving')
    assert r.sentlist == [MOVE1] + [CANCEL1] * replaced


def test_robot_motion_alone_is_no_update(make):
    r = make().moving()
    r.robot = (3.0, 3.0)
    for _ in range(5):
        r.see(4.0, after=100 * MS)
    assert r.sentlist == [MOVE1]


def test_no_replacement_before_acceptance(make):
    r = make()
    r.claim()
    r.see(6.0, after=250 * MS)
    assert r.phase == 'sent'
    r.send('accepted')
    r.see(6.0)
    assert r.sentlist == [MOVE1, CANCEL1]


def test_replacement_uses_only_latest_candidate(make):
    r = make().replacing()
    for x in (6.0, 7.0, 8.0):
        r.see(x)
    r.claim()
    assert r.sentlist == [MOVE1, CANCEL1]
    r.send('canceled')
    r.see(9.0)
    r.claim()
    assert r.sentlist == [MOVE1, CANCEL1]
    r.send('stopped')
    assert r.phase == 'pending'
    r.claim()
    assert r.sentlist == [MOVE1, CANCEL1, MOVE2]
    assert r.commands[-1].pose.x == 8.0
    r.claim()
    assert len(r.commands) == 3


def test_stop_before_result_is_not_evidence(make):
    r = make().replacing()
    early = r.now
    r.send('stopped')
    r.send('canceled')
    r.send('stopped', stamp=early)
    assert r.phase == 'replacing'
    r.send('stopped')
    assert r.phase == 'pending'


@pytest.mark.parametrize('result', ['success', 'aborted', 'canceled'])
def test_replaced_goal_result_never_opens_receipt(make, result):
    r = make().replacing()
    r.send(result)
    r.send('success')
    r.send('stopped')
    assert r.phase == 'pending'
    r.claim(r.frame(5.0))
    before = r.state
    for event in ('success', 'canceled', 'stopped', 'accepted'):
        r.send(event, goal='m1/handover/1')
    assert r.state == before
    assert [e['event'] for e in r.log('late_result')][-3:] == ['success', 'canceled', 'accepted']
    assert r.sentlist == [MOVE1, CANCEL1, MOVE2]


def test_success_first_prevents_replacement(make):
    r = make().moving()
    r.send('success')
    r.see(9.0, after=250 * MS)
    assert r.phase == 'await_stop'
    r.send('stopped')
    assert r.phase == 'receipt'
    r.see(9.0, after=250 * MS)
    assert r.phase == 'receipt'
    assert r.sentlist == [MOVE1]


RECHECK = [
    ({'loaded': False}, 'load'), ({'battery': 10.0}, 'battery_low'),
    ({'robot_ready': None}, 'robot_ready'), ({'map_version': 'map2'}, 'map_version_changed'),
    ({'robot_session': 'a2'}, 'robot_session'), ({'robot_xy': None}, 'robot_position')]


@pytest.mark.parametrize('change,reason', RECHECK)
def test_failed_recheck_waits_for_operator(make, change, reason):
    r = make().replacing()
    r.send('canceled')
    r.send('stopped')
    r.claim(r.frame(5.0), **change)
    assert (r.phase, r.state.reason) == ('operator_wait', reason)
    r.claim(r.frame(5.0))
    assert r.sentlist == [MOVE1, CANCEL1]


def test_rejected_candidate_while_replacing_waits(make):
    zone = {'zone_id': 'z', 'points': [[6, -1], [9, -1], [9, 1], [6, 1]]}
    r = make(hazard_zones=[zone]).replacing()
    r.see(8.0)
    r.send('canceled')
    r.send('stopped')
    r.claim()
    assert (r.phase, r.state.reason) == ('operator_wait', 'in_hazard_zone')
    assert r.sentlist == [MOVE1, CANCEL1]


def test_auto_mode_off_blocks_replacement(make):
    r = make(auto=True).replacing()
    r.controller.disable_auto('op', now=r.now)
    r.send('canceled')
    r.send('stopped')
    r.claim(r.frame(5.0))
    assert (r.phase, r.state.reason) == ('operator_wait', 'auto_off')
    r.send('stopped')
    assert r.resume() == []
    r.claim()
    assert r.sentlist == [MOVE1, CANCEL1, ('move', 'm1/handover/3')]


# Loss, target change and B silence (T-C-19, T-C-10) ---------------------------

LOSS = {
    'lost': {'ob': {'track_state': intake.TRACK_TEMPORARILY_LOST}},
    'expired': {'ob': {'track_state': intake.TRACK_EXPIRED}},
    'track': {'ob': {'track_id': 8}},
    'session': {'session_id': 's2'},
    'empty': {'observations': []},
    'position': {'ob': {'position_valid': False}},
    'frame_id': {'header': NS(stamp=stamp(100 * SEC + 50 * MS), frame_id='odom')},
    'disconnected': {'source_status': intake.SOURCE_DISCONNECTED, 'observations': []},
    'stale': {'source_status': intake.SOURCE_STALE, 'observations': []},
    'source_ok': {'inputs': {'source_ok': False}},
    'source': {'inputs': {'source': ('cam2', 's9')}},
}


@pytest.mark.parametrize('delivery', [FIXED, FOLLOW])
@pytest.mark.parametrize('loss', LOSS)
def test_loss_cancels_once_then_operator_wait(make, loss, delivery):
    r = make(delivery=delivery).moving()
    goal = r.state.goal
    r.see(9.0, **LOSS[loss])
    assert r.phase == 'halting'
    r.see(9.0, after=250 * MS)
    r.see(9.0, **LOSS[loss])
    r.send('canceled')
    assert r.phase == 'halting'
    r.send('stopped')
    assert r.phase == 'operator_wait'
    for _ in range(3):
        r.see(9.0)
        r.claim()
    assert r.phase == 'operator_wait'
    assert r.sentlist == [('move', goal), ('cancel', goal)]


def test_loss_before_acceptance_also_cancels(make):
    r = make()
    r.claim()
    r.see(**LOSS['lost'])
    r.send('accepted')
    r.send('success')
    r.send('stopped')
    assert r.phase == 'operator_wait'
    assert r.sentlist == [MOVE1, CANCEL1]


@pytest.mark.parametrize('delivery', [FIXED, FOLLOW])
def test_expiry_without_any_frame(make, delivery):
    r = make(delivery=delivery, frame_timeout_ns=3600 * SEC).moving()
    r.now = 100 * SEC + 400 * MS - 1
    r.watch()
    assert r.phase == 'moving'
    r.now += 1
    r.watch()
    assert (r.phase, r.state.reason) == ('halting', 'target_expired')


def test_silence_is_not_hidden_by_other_camera_old_or_repeated_frames(make):
    r = make(frame_timeout_ns=100 * MS).moving()
    r.see()
    last = r.now
    while r.now < last + 90 * MS:
        r.now += 10 * MS
        r.watch(r.frame(camera_id='cam2'))
        r.watch(r.frame(9.0, at=last - MS))
        r.watch(r.frame(9.0, at=last))
    assert r.phase == 'moving'
    r.now = last + 100 * MS
    r.watch(r.frame(camera_id='cam2'))
    assert (r.phase, r.state.reason) == ('halting', 'input_lost')


def test_other_camera_fault_and_reordered_loss_are_ignored(make):
    r = make().moving()
    r.see()
    r.watch(r.frame(camera_id='cam2', source_status=3, observations=[]))
    r.watch(r.frame(at=r.now - MS, ob={'track_state': intake.TRACK_TEMPORARILY_LOST}))
    assert r.phase == 'moving'
    r.watch(r.frame(at=r.now, source_status=3, observations=[]))
    assert r.phase == 'halting'


def test_future_frame_stops_but_does_not_block_later_frames(make):
    r = make().moving()
    r.see(at=r.now + 10 * SEC)
    assert (r.phase, r.state.reason) == ('halting', 'input_invalid')
    r.send('canceled')
    r.send('stopped')
    assert r.resume() == []


def test_loss_while_replacing_sends_no_second_cancel(make):
    r = make().replacing()
    r.see(**LOSS['lost'])
    assert r.phase == 'halting'
    r.see(5.0)
    r.send('canceled')
    r.send('stopped')
    assert r.phase == 'operator_wait'
    assert r.sentlist == [MOVE1, CANCEL1]


def test_loss_after_stop_before_next_goal(make):
    r = make().replacing()
    r.send('canceled')
    r.send('stopped')
    r.see(**LOSS['lost'])
    assert r.phase == 'operator_wait'
    assert r.sentlist == [MOVE1, CANCEL1]


@pytest.mark.parametrize('stopped_first', [False, True])
def test_loss_after_arrival_closes_receipt_without_cancel(make, stopped_first):
    r = make().moving()
    r.send('success')
    if stopped_first:
        r.send('stopped')
    r.see(**LOSS['lost'])
    if not stopped_first:
        r.send('stopped')
    assert r.phase == 'operator_wait'
    r.receive()
    assert not r.state.received
    assert r.sentlist == [MOVE1]


def test_loss_on_return_trip_does_not_cancel(make):
    r = make().moving()
    r.send('success')
    r.send('stopped')
    r.receive()
    for loss in LOSS.values():
        r.see(**loss)
    r.send('stopped')  # The earlier stop evidence has expired by now.
    r.send('claim', ready=True, inputs=r.inputs())
    r.send('accepted')
    for loss in LOSS.values():
        r.see(after=300 * MS, **loss)
    assert r.phase == 'moving'
    assert r.sentlist == [MOVE1, ('move', 'm1/base')]


# Refusal, failure and timeouts ------------------------------------------------

@pytest.mark.parametrize('delivery', [FIXED, FOLLOW])
def test_first_goal_rejection_ends_the_mission(make, delivery):
    r = make(delivery=delivery)
    r.claim()
    r.send('rejected')
    assert r.phase == 'rejected'
    assert len(r.commands) == 1


@pytest.mark.parametrize('events', [['rejected'], ['accepted', 'aborted']])
@pytest.mark.parametrize('stop', [True, False])
def test_replacement_refused_or_failed(make, events, stop):
    r = make().replacing()
    r.send('canceled')
    r.send('stopped')
    r.claim(r.frame(5.0))
    for event in events:
        r.send(event)
    assert r.phase != 'operator_wait'
    if stop:
        r.send('stopped')
        assert r.phase == 'operator_wait'
        assert not r.state.recovering
    else:
        r.see(5.0, after=SEC)
        assert r.state.recovering
        assert r.state.reason == 'stop_timeout'
    r.see(9.0, after=300 * MS)
    r.claim()
    assert r.sentlist == [MOVE1, CANCEL1, MOVE2]


@pytest.mark.parametrize('delivery', [FIXED, FOLLOW])
def test_accepted_goal_failure_waits_for_operator(make, delivery):
    r = make(delivery=delivery).moving()
    r.send('aborted')
    r.send('stopped')
    assert (r.phase, r.state.reason) == ('operator_wait', 'goal_aborted')
    r.see(9.0, after=300 * MS)
    assert len(r.commands) == 1


@pytest.mark.parametrize('before', ['sent', 'replacing', 'halting', 'cancelling'])
def test_unknown_result_locks_and_needs_recovery(make, before):
    r = make()
    if before == 'sent':
        r.claim()
    elif before == 'replacing':
        r.replacing()
    else:
        r.moving()
        r.send('cancel') if before == 'cancelling' else r.see(**LOSS['lost'])
    count = len(r.commands)
    since = r.state.since_ns
    r.now = since + 2 * SEC - 10 * MS
    r.watch(r.frame())
    assert (r.phase, r.state.recovering) == (before, False)
    r.see()
    assert r.state.recovering
    assert r.state.reason == 'response_timeout'
    assert r.resume() == ['not_waiting']
    r.send('recover', ready=True)
    assert r.state.recovering
    r.send('rejected' if before == 'sent' else 'canceled')
    r.send('stopped')
    r.claim()
    assert len(r.commands) == count + (before == 'sent')
    assert r.sentlist[-1] == CANCEL1
    r.send('recover', ready=True)
    assert r.phase == 'cancelled'


def test_late_rejection_after_lock_allows_recovery(make):
    r = make()
    r.claim()
    r.see(after=2 * SEC)
    assert r.state.recovering
    for event in ('rejected', 'stopped'):
        r.send(event)
    r.send('recover', ready=True)
    assert r.phase == 'cancelled'
    assert r.sentlist == [MOVE1, CANCEL1]


# Operator cancel against replacement ------------------------------------------

@pytest.mark.parametrize('order', [
    ['cancel', 'canceled', 'stopped'], ['canceled', 'cancel', 'stopped'],
    ['success', 'cancel', 'stopped'], ['cancel', 'success', 'stopped'],
    ['canceled', 'stopped', 'cancel']])
def test_operator_cancel_during_replacement(make, order):
    r = make().replacing()
    for event in order:
        r.send(event)
        r.send('cancel') if event == 'cancel' else None
    assert r.phase == 'cancelled'
    r.claim(r.frame(9.0))
    r.see(9.0)
    # Two operator cancels before the result follow the automatic one.
    assert r.sentlist == [MOVE1] + [CANCEL1] * (3 if order[0] == 'cancel' else 1)


def test_rejection_crossing_a_cancel_can_close(make):
    r = make()
    r.claim()
    r.send('cancel')
    r.send('rejected')
    r.send('stopped')
    assert r.phase == 'cancelled'
    assert r.sentlist == [MOVE1, CANCEL1]


# Operator wait ----------------------------------------------------------------

def test_operator_ends_waiting_mission(make):
    r = make().waiting()
    r.send('cancel')
    assert r.phase == 'cancelled'
    assert r.sentlist == [MOVE1, CANCEL1]


def test_resume_issues_one_new_goal(make):
    r = make().waiting()
    assert r.resume() == []
    assert r.resume('r2') == ['not_waiting']
    r.claim(r.frame(6.0))
    r.claim(r.frame(6.0))
    assert r.sentlist == [MOVE1, CANCEL1, MOVE2]
    assert r.commands[-1].pose.x == 5.0
    assert r.state.basis['resumed_by'] == 'op'


def test_resent_resume_request_does_nothing_later(make):
    r = make().waiting()
    assert r.resume('same') == []
    r.claim(r.frame(5.0), battery=5.0)
    assert r.phase == 'operator_wait'
    r.send('stopped')
    assert r.resume('same') == ['duplicate_request']
    assert r.sentlist == [MOVE1, CANCEL1]


@pytest.mark.parametrize('delivery', [FOLLOW, FIXED])
def test_switch_to_fixed_or_resume(make, delivery):
    r = make().waiting()
    assert r.resume(delivery=delivery) == []
    assert r.state.delivery == delivery
    r.now += MS
    r.claim(r.frame(6.0))
    assert r.sentlist[-1] == MOVE2
    assert (r.commands[-1].pose is None) == (delivery == FIXED)
    r.send('accepted')
    r.see(9.0, after=300 * MS)
    assert r.phase == ('moving' if delivery == FIXED else 'replacing')


def test_switch_to_fixed_needs_the_point(make):
    r = make().waiting()
    assert r.resume(delivery=FIXED, handover_point=None) == ['handover_point']
    assert r.phase == 'operator_wait'
    assert r.log('refused')[-1]['delivery'] == FIXED


def test_fixed_mission_resumes_with_new_goal_but_cannot_follow(make):
    r = make(delivery=FIXED).waiting()
    assert r.resume(delivery=FOLLOW) == ['delivery_mode']
    assert r.resume('r2') == []
    r.now += MS
    r.claim(r.frame())
    assert r.sentlist[-1] == ('move', 'm1/handover/1')


@pytest.mark.parametrize('change,reason', [
    c for c in RECHECK if c[1] != 'map_version_changed'] + [
    ({'source_ok': False}, 'source'), ({'robot_stamp_ns': None}, 'robot_state_stale')])
def test_resume_rechecks_conditions(make, change, reason):
    r = make().waiting()
    assert r.resume(**change) == [reason]
    r.claim(r.frame())
    assert r.phase == 'operator_wait'
    assert r.sentlist == [MOVE1, CANCEL1]


def test_resume_needs_new_observation_and_fresh_stop(make):
    r = make().waiting()
    old = r.frame(at=r.now - MS // 2)
    assert r.resume('r1', old) == ['old_observation']
    assert r.resume('r2', r.frame(ob={'track_id': 8})) == ['target']
    r.now += 150 * MS
    assert r.resume('r3') == ['stop_evidence']
    r.send('stopped')
    assert r.resume('r4') == []


def test_resume_not_allowed_before_stop(make):
    r = make().moving()
    r.see(**LOSS['lost'])
    assert r.resume('r1') == ['not_waiting']
    r.send('canceled')
    assert r.resume('r2') == ['not_waiting']
    assert r.controller.resume('r3', '', r.frame(), r.inputs(), now=r.now) == [
        'operator_required']


# Restart at every step of a replacement ---------------------------------------

STEPS = ['claim', 'accepted', 'update', 'canceled', 'stopped', 'claim2', 'accepted']


@pytest.mark.parametrize('steps', range(len(STEPS) + 1))
def test_restart_during_replacement_never_moves(make, steps):
    r = make()
    for step in STEPS[:steps]:
        if step == 'update':
            r.see(5.0, after=200 * MS)
        elif step.startswith('claim'):
            r.claim(r.frame(5.0 if step == 'claim2' else 4.0))
        else:
            r.send(step)
    moves = [c for c in r.commands if c.kind == 'move']
    r.restart()
    for _ in range(3):
        r.see(9.0, after=250 * MS)
        r.claim(r.frame(9.0))
        r.send('accepted')
    assert r.state.recovering
    assert r.resume() == ['not_waiting']
    cancels = [c.goal for c in r.commands if c.kind == 'cancel']
    assert len(cancels) == len(set(cancels))
    goal = r.state.goal
    r.send('cancel')
    r.send('canceled')
    r.send('stopped')
    assert r.state.recovering
    r.claim(r.frame(9.0))
    r.send('recover', ready=True)
    assert r.phase == 'cancelled'
    assert [c for c in r.commands if c.kind == 'move'] == moves
    # Only the operator's cancel may repeat one that was recorded before the restart.
    assert [c.goal for c in r.commands if c.kind == 'cancel'] in (cancels, cancels + [goal])


@pytest.mark.parametrize('waiting', [False, True])
def test_restart_while_halting_or_waiting(make, waiting):
    r = make()
    if waiting:
        r.waiting()
    else:
        r.moving()
        r.see(**LOSS['lost'])
    r.restart()
    r.see(9.0)
    assert r.resume() == ['not_waiting']
    r.send('canceled')
    r.send('stopped')
    assert r.state.recovering
    r.send('recover', ready=True)
    assert r.phase == 'cancelled'
    assert r.sentlist == [MOVE1, CANCEL1]


def test_pose_is_finite_and_at_standoff(make):
    r = make().replacing()
    r.robot = (1.0, 2.0)
    r.send('canceled')
    r.send('stopped')
    r.claim(r.frame(5.0, 1.0))
    pose = r.commands[-1].pose
    assert math.dist((pose.x, pose.y), (5.0, 1.0)) == pytest.approx(1.0)
    assert tuple(r.state.reference) == (1.0, 2.0)


# B confirmation gate on resume and outbound claims; active goals and return are unaffected.

def helmet(confirmed):
    values = {'state': intake.PPE_NOT_WORN, 'confidence': 0.9, 'reason': ''}
    if confirmed != 'absent':
        values['confirmed_state'] = confirmed
    return {'helmet': NS(**values)}


UNCONFIRMED = ['absent', None, intake.PPE_UNKNOWN, intake.PPE_WORN, 3]


@pytest.mark.parametrize('confirmed', UNCONFIRMED)
@pytest.mark.parametrize('delivery', [FIXED, FOLLOW])
def test_resume_needs_confirmed_helmet(make, delivery, confirmed):
    r = make(delivery=delivery).waiting()
    sent = list(r.sentlist)
    r.now += MS  # Captured after the stop, so only the confirmation is missing.
    assert r.resume(frame=r.frame(ob=helmet(confirmed))) == ['confirmed_state']
    assert (r.phase, r.sentlist) == ('operator_wait', sent)
    r.send('stopped')
    assert r.resume('r2') == []


@pytest.mark.parametrize('confirmed', UNCONFIRMED)
def test_replacement_claim_needs_confirmed_helmet(make, confirmed):
    r = make().replacing()
    r.send('canceled')
    r.send('stopped')
    r.claim(r.frame(5.0, ob=helmet(confirmed)))
    assert (r.phase, r.state.reason) == ('operator_wait', 'confirmed_state')
    assert r.sentlist == [MOVE1, CANCEL1]


@pytest.mark.parametrize('confirmed', UNCONFIRMED)
def test_claim_after_resume_needs_confirmed_helmet(make, confirmed):
    r = make(auto=True).waiting()
    assert r.resume() == []
    sent = list(r.sentlist)
    r.now += MS  # A new capture time, so this is not a conflicting copy of the resume frame.
    r.claim(r.frame(6.0, ob=helmet(confirmed)))
    assert (r.phase, r.state.reason) == ('operator_wait', 'confirmed_state')
    assert r.sentlist == sent


@pytest.mark.parametrize('confirmed', UNCONFIRMED)
def test_active_follow_is_not_stopped_by_lost_confirmation(make, confirmed):
    r = make().moving()
    r.see(4.1, ob=helmet(confirmed))
    assert (r.phase, r.sentlist) == ('moving', [MOVE1])
    r.see(5.0, after=200 * MS, ob=helmet(confirmed))
    assert (r.phase, r.sentlist) == ('replacing', [MOVE1, CANCEL1])


@pytest.mark.parametrize('confirmed', UNCONFIRMED)
def test_return_does_not_need_confirmed_helmet(make, confirmed):
    r = make().moving()
    r.send('success')
    r.send('stopped')
    r.receive(ob=helmet(confirmed))
    assert r.state.received
    r.send('claim', ready=True, frame=r.frame(ob=helmet(confirmed)), inputs=r.inputs())
    assert r.sentlist == [MOVE1, ('move', 'm1/base')]
