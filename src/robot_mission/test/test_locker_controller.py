"""
Locker visit before the handover, Controller only, on a virtual clock.

The visit, its names and limits are C provisional (C 임의, 다른 파트 미합의), simulation only.
"""

from copy import deepcopy
from dataclasses import fields, replace
import json
import sqlite3
from types import SimpleNamespace

import pytest

from robot_mission.dispatch import FOLLOW, Inputs, Settings
from robot_mission.fixed_mission import Controller, LOCKER_FIELDS, Mission
from robot_mission.observation_intake import time_to_ns
from test_auto_dispatch import Auto

MS, SEC = 1_000_000, 1_000_000_000
LIMIT = 120 * SEC
SETTINGS = Settings(min_battery=30.0, redispatch_ns=0, cooldown_ns=0,
                    response_timeout_ns=5 * SEC, stop_timeout_ns=5 * SEC,
                    frame_timeout_ns=SEC)


class Trip:
    """Controller with a moving clock; every step brings a new B frame."""

    def __init__(self, path, **kw):
        a = Auto(':memory:', enable=False)
        a.controller.close()
        self.path = str(path)
        self.kw = {'freshness_ns': SEC, 'settings': SETTINGS, 'locker_enabled': True} | kw
        self.template, self.now, self.target = a.frame, a.now, a.target
        self.base = replace(a.base, loaded=None)   # unknown: must not matter
        self.view, self.edit, self.n = True, None, 0
        self.commands = []
        self.c = Controller(self.path, **self.kw)

    @property
    def m(self):
        return self.c.state

    def inputs(self, **changes):
        return replace(self.base, **({'robot_stamp_ns': self.now} | changes))

    def frame(self):
        self.n += 1
        f, t = deepcopy(self.template), SimpleNamespace(**self.stamp(self.now))
        ob = f.observations[0]
        f.header.stamp = ob.last_seen = t
        ob.valid_until = SimpleNamespace(**self.stamp(self.now + 900 * MS))
        ob.observation_id = f'o{self.n}'
        if not self.view:
            f.observations = []
        if self.edit:
            self.edit(f)
        return f

    @staticmethod
    def stamp(ns):
        return {'sec': ns // SEC, 'nanosec': ns % SEC}

    def send(self, command):
        if command:
            self.commands.append((command.kind, command.goal.split('/', 1)[1]))

    def watch(self, dt=100 * MS, frame=True, **changes):
        self.now += dt
        self.send(self.c.watch(self.inputs(**changes), now=self.now,
                               frame=self.frame() if frame else None))

    def claim(self, **changes):
        self.now += MS
        m = self.m
        self.send(self.c.handle('claim', m.goal, m.session, now=self.now, frame=self.frame(),
                                inputs=self.inputs(**changes), ready=m.point == 'base'))

    def reply(self, event, goal=None):
        self.now += MS
        m = self.m
        self.send(self.c.handle(event, goal or m.goal, m.session, now=self.now,
                                stamp=self.now, inputs=self.inputs()))

    def stopped(self):
        """C's odometry stop, reported under the goal that ended last."""
        m = self.m
        self.reply('stopped', m.goal if m.claim_ns else m.last_goal)

    def approve(self, mid='m1', **kw):
        self.now += MS
        return self.c.approve(mid, self.target, self.frame(), session='a1', now=self.now,
                              inputs=self.inputs(), **kw)

    def arrive(self):
        self.reply('accepted')
        self.reply('success')
        self.stopped()

    def to_loading(self):
        assert self.approve()
        self.claim()
        self.view = False   # the robot turns away from the worker
        self.arrive()
        assert (self.m.phase, self.m.point) == ('loading', 'locker')
        return self

    def confirm(self, request='load1', mission='m1', **changes):
        self.now += MS
        return self.c.confirm_load(request, 'op1', mission, self.inputs(**changes),
                                   now=self.now)

    def wait(self, until):
        """Watch and refresh the stop evidence as the bridge does, up to ROS time until."""
        while self.now + 500 * MS < until:
            self.watch(498 * MS)
            self.stopped()

    def resume(self, request='r1', **changes):
        self.now += MS
        return self.c.resume(request, 'op1', self.frame(), self.inputs(**changes),
                             now=self.now)

    def moves(self):
        return [goal for kind, goal in self.commands if kind == 'move']

    def events(self):
        return [e for e, in self.c.db.execute('SELECT event FROM events ORDER BY seq')]

    def restart(self, **kw):
        self.c.close()
        self.c = Controller(self.path, **(self.kw | kw))


@pytest.fixture
def make(tmp_path):
    trips = []

    def build(**kw):
        trips.append(Trip(tmp_path / f'{len(trips)}.db', **kw))
        return trips[-1]
    yield build
    for t in trips:
        t.c.close()


@pytest.fixture
def loading(make):
    return make().to_loading()


# ---------------------------------------------------------------- the whole trip
def test_whole_trip_with_the_target_out_of_view_on_both_legs(loading):
    t = loading
    assert t.m.load_started_ns == t.now and not t.m.loaded
    t.watch()
    t.claim()                                            # nothing to claim in loading
    assert t.moves() == ['locker']
    t.stopped()
    assert t.confirm() == (True, '')
    assert (t.m.phase, t.m.point, t.m.loaded) == ('pending', 'handover', True)
    assert t.m.basis['load']['operator'] == 'op1'
    assert t.m.basis['load']['stop_goal'] == 'm1/locker'
    t.claim()
    t.watch()
    t.view = True                                        # back in view before the arrival
    t.arrive()
    assert t.m.phase == 'receipt'
    t.watch()
    t.stopped()
    t.now += MS
    m = t.m
    t.c.handle('receive', m.goal, 'a1', now=t.now, ready=True, frame=t.frame(),
               inputs=t.inputs())
    assert t.m.received
    t.claim()
    t.arrive()
    assert (t.m.phase, t.m.received, t.m.loaded) == ('completed', True, True)
    assert t.commands == [('move', 'locker'), ('move', 'handover'), ('move', 'base')]


@pytest.mark.parametrize('loaded', [None, False, True])
def test_assumed_load_is_ignored_and_never_replaces_the_confirmation(make, loaded):
    t = make()
    t.base = replace(t.base, loaded=loaded)
    t.to_loading()
    for _ in range(5):
        t.watch()
        t.stopped()
        t.claim()
    assert t.m.phase == 'loading' and t.moves() == ['locker']


def test_first_goal_still_needs_the_target_in_view(make):
    t = make()
    t.view = False
    assert not t.approve()
    t.view = True
    assert t.approve()
    t.view = False
    t.claim()
    assert t.moves() == [] and t.m.phase == 'pending'


def test_receipt_needs_the_target_and_takes_no_other_track(loading):
    t = loading
    assert t.confirm()[0]
    t.claim()
    t.view, t.edit = True, lambda f: setattr(f.observations[0], 'track_id', 2)
    t.watch()
    assert t.m.phase == 'sent'                           # on the way: only out of view
    t.arrive()
    t.now += MS
    m = t.m
    t.c.handle('receive', m.goal, 'a1', now=t.now, ready=True, frame=t.frame(),
               inputs=t.inputs())
    assert not t.m.received
    t.watch()
    assert (t.m.phase, t.m.reason) == ('operator_wait', 'target_changed')
    assert t.m.target == t.target


# ---------------------------------------------------------------- losses on the way
def _duplicate(f):
    f.observations = f.observations + deepcopy(f.observations)


@pytest.mark.parametrize('leg', ['locker', 'handover'])
@pytest.mark.parametrize('edit, view, changes, reason', [
    (None, False, {'source_ok': False}, 'input_lost'),
    (lambda f: setattr(f, 'source_status', 2), False, {}, 'input_lost'),
    (lambda f: setattr(f, 'session_id', 's9'), False,
     {'source': ('fake_cctv_0', 's9')}, 'target_changed'),
    (_duplicate, True, {}, 'target_changed'),
    (lambda f: setattr(f.header, 'frame_id', 'odom'), True, {}, 'position_invalid')])
def test_input_faults_still_stop_both_legs(make, leg, edit, view, changes, reason):
    t = make()
    if leg == 'locker':
        assert t.approve()
    else:
        assert t.to_loading().confirm()[0]
    t.claim()
    t.reply('accepted')
    t.view, t.edit = view, edit
    t.watch(**changes)
    assert t.commands[-1] == ('cancel', leg)
    assert (t.m.phase, t.m.reason) == ('halting', reason)


def test_silent_b_stops_the_trip(make):
    t = make()
    assert t.approve()
    t.claim()
    t.reply('accepted')
    t.watch(SEC, frame=False)
    assert t.m.reason == 'input_lost' and t.commands[-1][0] == 'cancel'


@pytest.mark.parametrize('edit', [
    lambda f: setattr(f.observations[0], 'position_valid', False),     # feet cut off
    lambda f: setattr(f.observations[0], 'track_state', 2),
    lambda f: setattr(f.observations[0], 'track_id', 7)])
def test_ways_to_be_out_of_view_do_not_stop(make, edit):
    t = make()
    assert t.approve()
    t.claim()
    t.reply('accepted')
    t.edit = edit
    t.watch()
    assert t.m.phase == 'moving' and t.commands == [('move', 'locker')]


def test_a_visible_worker_with_a_helmet_gets_no_handover_goal(loading):
    t = loading
    assert t.confirm()[0]

    def worn(f):
        f.observations[0].helmet.state = f.observations[0].helmet.confirmed_state = 1
    t.view, t.edit = True, worn
    t.claim()
    assert (t.m.phase, t.m.reason) == ('operator_wait', 'target')
    assert t.moves() == ['locker']


@pytest.mark.parametrize('changes, reason', [
    ({'robot_session': 'a2'}, 'robot_session_changed'), ({'robot_stamp_ns': 1},
                                                         'robot_state_lost')])
def test_a_faults_lock_the_locker_leg(make, changes, reason):
    t = make()
    assert t.approve()
    t.claim()
    t.reply('accepted')
    t.watch(**changes)
    assert t.m.recovering and t.m.reason == reason and t.commands[-1] == ('cancel', 'locker')


# ---------------------------------------------------------------- confirm_load
def test_confirm_load_refusals(make):
    t = make()
    assert t.c.confirm_load('', 'op1', 'm1', t.inputs(), now=t.now) == (
        False, 'operator_required')
    assert t.confirm('x0') == (False, 'no_open_mission')
    assert t.approve()
    t.claim()
    t.reply('accepted')
    assert t.confirm('x1') == (False, 'not_loading')     # before the stop at the locker
    t.reply('success')
    assert t.confirm('x2') == (False, 'not_loading')
    t.stopped()
    assert t.confirm('x3', mission='m1/locker') == (False, 'other_mission')
    assert t.confirm('x4', robot_ready=False) == (False, 'robot_ready')
    assert t.confirm('x5', robot_session='a2') == (False, 'robot_session')
    assert t.confirm('x6', source_ok=False) == (False, 'input_lost')
    assert t.m.phase == 'loading'
    assert t.confirm('x6') == (False, 'duplicate_request')
    assert t.confirm('x7') == (True, '')
    assert t.confirm('x7') == (False, 'duplicate_request')
    assert t.confirm('x8') == (False, 'not_loading')
    t.claim()
    assert t.moves() == ['locker', 'handover']


def test_confirm_load_needs_a_fresh_stop(loading):
    t = loading
    t.watch(600 * MS)
    t.watch(600 * MS)
    assert t.confirm('a') == (False, 'stop_evidence')
    t.stopped()
    assert t.confirm('b') == (True, '')


def test_reversed_clock_refuses_the_confirmation_and_locks(loading):
    t = loading
    t.now -= SEC
    assert t.confirm() == (False, 'clock_reversed')
    t.watch(0)
    assert t.m.recovering and t.m.reason == 'clock_reversed'


# ---------------------------------------------------------------- load timeout
def test_timeout_begins_exactly_at_the_limit(loading):
    t = loading
    t.wait(t.m.load_started_ns + LIMIT)
    t.watch(t.m.load_started_ns + LIMIT - 1 - t.now)
    assert t.m.phase == 'loading'
    t.watch(1)
    assert (t.m.phase, t.m.point, t.m.unreceived, t.m.reason) == (
        'pending', 'base', True, 'load_timeout')
    assert t.events()[-1] == 'load_timeout'
    t.stopped()
    t.claim()
    assert t.moves() == ['locker', 'base']               # never to the handover point
    t.arrive()
    assert (t.m.phase, t.m.received, t.m.loaded) == ('unreceived', False, False)


@pytest.mark.parametrize('early, answer', [(1, (True, '')), (0, (False, 'load_timeout'))])
def test_confirmation_at_the_limit_without_a_tick(loading, early, answer):
    t = loading
    end = t.m.load_started_ns + LIMIT
    t.wait(end)
    t.now = end - early - MS
    assert t.confirm() == answer


def test_timeout_keeps_auto_mode_from_dispatching_again(make):
    t = make()
    t.now += MS
    t.watch()
    assert t.c.enable_auto('on', 'op1', t.inputs(), now=t.now) == []
    t.now += MS
    assert t.c.auto_dispatch('m1', t.target, t.frame(), t.inputs(), now=t.now) == []
    t.claim()
    t.view = False
    t.arrive()
    t.wait(t.m.load_started_ns + LIMIT)
    t.watch(SEC)
    assert t.c.auto['reasons'] == ['load_timeout']
    t.stopped()
    t.claim()
    t.arrive()
    assert t.m.phase == 'unreceived'
    t.view = True
    t.watch(10 * SEC)
    assert 'auto_off' in t.c.auto_dispatch('m2', t.target, t.frame(), t.inputs(), now=t.now)
    assert t.m.mid == 'm1'


def test_auto_mission_goes_on_after_auto_mode_went_off(make):
    t = make()
    t.watch()
    assert t.c.enable_auto('on', 'op1', t.inputs(), now=t.now) == []
    t.now += MS
    assert t.c.auto_dispatch('m1', t.target, t.frame(), t.inputs(), now=t.now) == []
    t.claim()
    t.view = False
    t.arrive()
    t.c.d_disconnected(now=t.now)
    assert t.confirm() == (True, '')
    t.claim(confirmed=None)
    assert t.moves() == ['locker', 'handover']


# ---------------------------------------------------------------- estop, cancel, resume
def test_estop_while_loading_waits_and_nothing_starts_by_itself(loading):
    t = loading
    assert t.c.estop(True, now=t.now) is None
    assert (t.m.phase, t.m.point, t.m.reason) == ('operator_wait', 'locker', 'estop')
    assert t.confirm() == (False, 'not_loading')
    t.wait(t.now + LIMIT + SEC)
    t.claim()
    assert t.moves() == ['locker'] and t.m.phase == 'operator_wait'
    t.stopped()
    assert t.resume() == []                              # the target is still out of view
    t.claim()
    assert t.moves() == ['locker', 'locker/1']
    assert t.m.owns('m1/locker/1')
    t.arrive()
    assert t.m.phase == 'loading' and t.m.load_started_ns == t.now   # a new limit
    assert t.confirm('again') == (True, '')
    t.claim()
    assert t.moves()[-1] == 'handover'


@pytest.mark.parametrize('leg', ['locker', 'handover'])
def test_estop_on_the_way_cancels_and_resumes_to_the_same_point(make, leg):
    t = make()
    if leg == 'locker':
        assert t.approve()
    else:
        assert t.to_loading().confirm()[0]
    t.claim()
    t.reply('accepted')
    t.send(t.c.estop(True, now=t.now))
    assert t.commands[-1] == ('cancel', leg)
    t.reply('canceled')
    t.stopped()
    assert (t.m.phase, t.m.point, t.m.reason) == ('operator_wait', leg, 'estop')
    assert t.resume() == []
    t.claim()
    assert t.moves()[-1] == leg + '/1'


def test_estop_before_a_goal_is_sent(make):
    t = make()
    assert t.approve()
    t.c.estop(True, now=t.now)
    assert (t.m.phase, t.m.reason) == ('cancelled', 'estop')
    assert t.approve('m2')
    t.claim()
    t.view = False
    t.arrive()
    assert t.confirm(mission='m2')[0]
    t.c.estop(True, now=t.now)                           # loaded, handover not sent yet
    assert (t.m.phase, t.m.point, t.m.loaded) == ('operator_wait', 'handover', True)


def test_cancel_while_loading_asks_then_ends(loading):
    t = loading
    assert t.c.cancel('m1', now=t.now).status == 'recorded'
    assert (t.m.phase, t.m.reason) == ('operator_wait', 'operator_cancel')
    t.c.cancel('m1/locker', now=t.now)
    assert t.m.phase == 'cancelled' and t.moves() == ['locker']


def test_cancel_on_the_way_to_the_locker(make):
    t = make()
    assert t.approve()
    t.claim()
    t.send(t.c.cancel('m1', now=t.now).command)
    t.reply('canceled')
    t.stopped()
    assert t.m.phase == 'cancelled' and t.commands == [('move', 'locker'),
                                                       ('cancel', 'locker')]


def test_return_unreceived_from_the_locker(loading):
    t = loading
    t.c.cancel('m1', now=t.now)
    t.stopped()
    t.now += MS
    assert t.c.return_unreceived('u1', 'op1', t.inputs(), now=t.now) == []
    t.claim()
    t.arrive()
    assert t.m.phase == 'unreceived' and t.moves() == ['locker', 'base']


@pytest.mark.parametrize('changes, reason', [
    ({'source_ok': False}, 'input_lost'),
    ({'source': ('fake_cctv_0', 's9')}, 'target_changed'),
    ({'robot_session': 'a2'}, 'robot_session_changed')])
def test_losses_while_loading_ask_the_operator(loading, changes, reason):
    loading.watch(**changes)
    assert (loading.m.phase, loading.m.point, loading.m.reason) == (
        'operator_wait', 'locker', reason)
    assert loading.moves() == ['locker']


def test_failed_locker_goals(make):
    t = make(limit_abort_retry=True)
    assert t.approve('m0')
    t.claim()
    t.reply('rejected')
    assert t.m.phase == 'rejected'
    assert t.approve('m1')
    t.claim()
    for n in range(2):
        t.reply('accepted')
        t.reply('aborted')
        t.stopped()
        assert (t.m.phase, t.m.point, t.m.reason, t.m.recovering) == (
            'operator_wait', 'locker', 'goal_aborted', False)
        if n == 0:
            assert t.resume() == []
            t.claim()
    assert t.resume('r2') == ['abort_retry_used']


def test_rejected_handover_goal_after_the_load_keeps_the_mission(loading):
    t = loading
    assert t.confirm()[0]
    t.claim()
    t.reply('rejected')
    t.stopped()
    assert (t.m.phase, t.m.reason) == ('operator_wait', 'goal_rejected')
    assert t.resume() == []
    t.claim()
    assert t.moves() == ['locker', 'handover', 'handover/1']


# ---------------------------------------------------------------- reconfirm_target
def _person(f, track, state=2):
    ob = deepcopy(f.observations[0])
    ob.track_id, ob.observation_id = track, f'{ob.observation_id}-t{track}'
    ob.helmet.state = ob.helmet.confirmed_state = state
    return ob


def people(*who):
    """Frame edit: exactly these (track, helmet state) persons, 0 unknown 1 worn 2 not worn."""
    def edit(f):
        f.observations = [_person(f, *w) for w in who]
    return edit


@pytest.fixture
def arrived(loading):
    """Standing at the handover point; B gave the worker the new track ID 5."""
    t = loading
    assert t.confirm()[0]
    t.claim()
    t.arrive()
    t.view, t.edit = True, people((5, 2))
    t.watch()
    assert (t.m.phase, t.m.reason) == ('operator_wait', 'target_changed')
    t.stopped()
    return t


def reconfirm(t, track=5, request='t1', mission='m1', **changes):
    t.now += 10 * MS
    return t.c.reconfirm_target(request, 'op1', mission, track, t.frame(),
                                t.inputs(**changes), now=t.now)


def receive(t, frame=None):
    t.now += MS
    m = t.m
    t.c.handle('receive', m.goal, 'a1', now=t.now, ready=True, frame=frame or t.frame(),
               inputs=t.inputs())
    return t.m.received


def test_reconfirmed_worker_can_receive_afterwards(arrived):
    t, old = arrived, arrived.target
    assert not receive(t)                                # not before the check
    assert reconfirm(t) == (True, '')
    new = (*old[:2], 5)
    assert (t.m.phase, t.m.target, t.m.received) == ('receipt', new, False)
    assert t.moves() == ['locker', 'handover']           # nothing moves by it
    (check,), (row,) = t.m.basis['target_checks'], t.c.db.execute(
        "SELECT data FROM dispatch_log WHERE kind='reconfirm_target'").fetchall()
    for data in (check, json.loads(row[0])):
        assert (data['operator'], data['previous'], data['target']) == (
            'op1', list(old), list(new))
    assert not receive(t, t.c._frames[old[0]])           # the frame of the check is no receipt
    t.watch()
    assert t.m.phase == 'receipt'
    assert receive(t)
    t.claim()
    t.arrive()
    assert t.m.phase == 'completed'


@pytest.mark.parametrize('who, reason', [
    ([(5, 2), (6, 2)], 'ambiguous_target'), ([(5, 2), (6, 0)], 'ambiguous_target'),
    ([(5, 2), (5, 2)], 'ambiguous_target'), ([(5, 0)], 'ambiguous_target'),
    ([(5, 1)], 'confirmed_state'), ([], 'confirmed_state'), ([(6, 2)], 'track_mismatch'),
    ([(5, 2), (1, 1)], 'previous_target_visible')])
def test_reconfirm_needs_exactly_the_one_unworn_person(arrived, who, reason):
    arrived.edit = people(*who)
    assert reconfirm(arrived) == (False, reason)
    assert arrived.m.target == arrived.target and arrived.m.phase == 'operator_wait'


def test_reconfirm_waits_for_someone_b_lost_a_moment_ago(arrived):
    from robot_mission.observation_intake import classify_frame, EXPIRED, TEMPORARILY_LOST

    def other(track_state):
        def edit(f):
            people((5, 2), (6, 2))(f)
            f.observations[1].track_state = track_state
        return edit
    for n, (track_state, code, answer) in enumerate((
            (2, TEMPORARILY_LOST, (False, 'ambiguous_target')), (3, EXPIRED, (True, '')))):
        arrived.edit = other(track_state)
        assert classify_frame(arrived.frame(), now_ns=arrived.now)[1] == code
        assert reconfirm(arrived, request=f'n{n}') == answer


def test_reconfirm_from_receipt_and_again_after_another_id_change(loading):
    t = loading
    assert t.confirm()[0]
    t.claim()
    t.arrive()
    t.view, t.edit = True, people((5, 2))
    assert t.m.phase == 'receipt'
    assert reconfirm(t) == (True, '')
    t.edit = people((6, 2))
    t.watch()
    assert t.m.reason == 'target_changed'
    t.stopped()
    assert reconfirm(t, track=6, request='t2') == (True, '')
    assert [c['target'][2] for c in t.m.basis['target_checks']] == [5, 6]
    t.watch()
    assert receive(t)


def test_reconfirm_allows_others_with_a_helmet(arrived):
    arrived.edit = people((6, 1), (5, 2))
    assert reconfirm(arrived) == (True, '')


def test_reconfirm_refusals(arrived):
    t = arrived
    assert reconfirm(t, track='5') == (False, 'track_id')
    assert reconfirm(t, track=True) == (False, 'track_id')
    assert reconfirm(t, request='') == (False, 'operator_required')
    assert reconfirm(t, request='a', mission='m2') == (False, 'other_mission')
    assert reconfirm(t, request='b', source_ok=False) == (False, 'source')
    assert reconfirm(t, request='c', robot_ready=False) == (False, 'robot_ready')
    assert reconfirm(t, request='c') == (False, 'duplicate_request')
    since = t.m.since_ns

    def old(f):
        people((5, 2))(f)
        f.observations[0].last_seen = SimpleNamespace(**t.stamp(since))
    t.edit = old
    assert reconfirm(t, request='d') == (False, 'old_observation')

    def session(f):
        people((5, 2))(f)
        f.session_id = 's9'
    t.edit = session
    ok, why = reconfirm(t, request='e', source=(t.target[0], 's9'))
    assert not ok and 'source' in why
    assert t.m.target == t.target


def test_reconfirm_needs_a_fresh_stop(arrived):
    for _ in range(3):
        arrived.watch(400 * MS)
    assert reconfirm(arrived) == (False, 'stop_evidence')


@pytest.mark.parametrize('stage', ['loading', 'moving', 'estop', 'cancel', 'restart'])
def test_reconfirm_only_after_the_arrival(make, stage):
    t = make().to_loading()
    if stage != 'loading':
        t.view = False
        assert t.confirm()[0]
        t.claim()
        t.reply('accepted')
    if stage == 'estop':
        t.c.estop(True, now=t.now)
        t.reply('canceled')
        t.stopped()
    elif stage in ('cancel', 'restart'):
        t.reply('success')
        t.stopped()
        if stage == 'cancel':
            t.c.cancel('m1', now=t.now)
        else:
            t.restart()
    t.view, t.edit = True, people((5, 2))
    assert reconfirm(t) == (False, 'not_at_handover')
    assert t.m.target == t.target


def test_reconfirm_is_not_for_missions_without_the_locker(make):
    t = make(locker_enabled=False)
    t.base = replace(t.base, loaded=True)
    assert t.approve()
    t.claim()
    t.arrive()
    t.edit = people((5, 2))
    assert reconfirm(t) == (False, 'not_at_handover')


# ---------------------------------------------------------------- restart, storage
@pytest.mark.parametrize('stage', ['pending', 'moving', 'loading', 'confirmed'])
def test_restart_locks_every_stage(make, stage):
    t = make()
    assert t.approve()
    if stage != 'pending':
        t.claim()
        t.reply('accepted')
    if stage in ('loading', 'confirmed'):
        t.reply('success')
        t.stopped()
    if stage == 'confirmed':
        assert t.confirm('before')[0]
    before = t.moves()
    t.restart()
    assert t.m.recovering and t.m.reason == 'restart'
    assert t.confirm() == (False, 'not_loading')
    t.watch(LIMIT)
    t.claim()
    assert t.moves() == before and t.m.recovering
    if stage in ('loading', 'confirmed'):
        t.stopped()
        t.now += MS
        t.c.handle('recover', t.m.goal, 'a1', now=t.now, ready=True, inputs=t.inputs())
        assert t.m.phase == 'cancelled'


def test_confirmation_that_is_not_saved_moves_nothing(loading, monkeypatch):
    t, real = loading, loading.c._record
    monkeypatch.setattr(t.c, '_record', lambda *a: (_ for _ in ()).throw(
        sqlite3.OperationalError('disk')))
    with pytest.raises(sqlite3.Error):
        t.confirm()
    monkeypatch.setattr(t.c, '_record', real)
    t.watch()
    assert t.m.recovering and not t.m.loaded and t.moves() == ['locker']


def test_repeated_stops_while_loading_keep_two_rows(loading):
    for _ in range(20):
        loading.watch()
        loading.stopped()
    assert loading.events().count('stopped') <= 3        # the arrival and the two refreshed


# ---------------------------------------------------------------- off by default
def test_off_keeps_the_trip_and_the_recorded_fields(make):
    t = make(locker_enabled=False)
    assert not t.approve()                               # inputs.loaded counts again
    t.base = replace(t.base, loaded=True)
    assert t.approve()
    t.claim()
    assert t.moves() == ['handover']
    (text,), = t.c.db.execute('SELECT snapshot FROM events ORDER BY seq DESC LIMIT 1')
    assert set(json.loads(text)) == {f.name for f in fields(Mission)} - set(LOCKER_FIELDS)
    t.reply('accepted')
    t.view = False
    t.watch()
    assert (t.m.phase, t.m.reason) == ('halting', 'target_lost')


def test_only_simulation_and_the_fixed_point(make, tmp_path):
    for env in ('real', 'other'):
        with pytest.raises(ValueError, match='locker_enabled'):
            Controller(tmp_path / 'r.db', freshness_ns=SEC, env=env, locker_enabled=True)
        Controller(':memory:', freshness_ns=SEC, env=env).close()
    for limit in (0, -1, 1.5, True, None):
        with pytest.raises(ValueError, match='load_timeout_ns'):
            Controller(tmp_path / 'r.db', freshness_ns=SEC, load_timeout_ns=limit)
    assert not (tmp_path / 'r.db').exists()
    t = make(env='gazebo', mock_approval=True)
    assert not t.approve(delivery=FOLLOW)
    assert not t.c.approve('m9', t.target, t.frame(), session='a1', now=t.now, ready=True)
    assert t.m is None
    assert time_to_ns(t.frame().header.stamp) == t.now and Inputs().loaded is None


def test_p2_load_timeout_starts_its_own_stop_window(loading):
    t = loading
    t.c.return_timeout_ns = 45 * SEC
    t.c.settings = replace(t.c.settings, stop_timeout_ns=4 * SEC)
    t.wait(t.m.load_started_ns + LIMIT)
    t.watch(t.m.load_started_ns + LIMIT - t.now)
    assert t.m.unreceived and t.m.phase == 'pending'
    t.watch(4 * SEC - 1)
    assert not t.m.recovering
    t.watch(1)
    assert t.m.recovering and t.m.reason == 'stop_timeout'
    assert t.moves() == ['locker']
