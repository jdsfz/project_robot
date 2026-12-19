"""T-C-16, T-C-17 and the auto-mode part of T-C-22, on a virtual clock."""

from copy import deepcopy
from dataclasses import replace
import json
from pathlib import Path
import sqlite3
from types import SimpleNamespace

import pytest

from robot_mission.dispatch import Inputs, Settings
from robot_mission.fixed_mission import Controller
from robot_mission.observation_intake import time_to_ns

MS = 1_000_000
LIMIT = 50 * MS
# Required for any dispatch with inputs. Long enough not to interfere here.
TIMEOUTS = {name: 3600 * 1000 * MS for name in (
    'response_timeout_ns', 'stop_timeout_ns', 'frame_timeout_ns')} | {'cooldown_ns': 0}
FULL = Settings(min_battery=30.0, redispatch_ns=LIMIT, **TIMEOUTS)


class Auto:
    def __init__(self, path, settings=FULL, enable=True):
        self.path, self.settings = path, settings
        replay = Path(__file__).parent / 'fixtures/day2_observation_replay.json'
        cases = json.loads(replay.read_text(), object_hook=lambda d: SimpleNamespace(**d)).cases
        case = next(c for c in cases if c.name == 'normal')
        self.frame, self.now = case.frame, time_to_ns(case.now)
        self.source = (case.frame.camera_id, case.frame.session_id)
        self.target = (*self.source, 1)
        self.moves, self.cancels, self.count = [], [], 0
        self.base = Inputs(
            confirmed=self.target, source=self.source, source_ok=True, handover_point='h1',
            map_version='map1', config_version='cfg1', loaded=True, sensors_ok=True,
            battery=80.0, robot_ready=True, robot_session='a1')
        self.controller = Controller(path, freshness_ns=100 * MS, settings=settings,
                                     mock_approval=True)
        if enable:
            assert self.enable() == []

    def inputs(self, **changes):
        return replace(self.base, **({'robot_stamp_ns': self.now} | changes))

    def enable(self, request=None, **changes):
        self.now += MS
        self.count += 1
        return self.controller.enable_auto(request or f'on{self.count}', 'op1',
                                           self.inputs(**changes), now=self.now)

    def dispatch(self, mid='m1', target=None, frame=None, **changes):
        self.now += MS
        reasons = self.controller.auto_dispatch(
            mid, target or self.target, frame or self.frame, self.inputs(**changes),
            now=self.now)
        self.claim(**changes)
        return reasons

    def claim(self, frame=None, **changes):
        if self.controller.state:
            self.send('claim', frame=frame or self.frame, inputs=self.inputs(**changes))

    def send(self, event, **updates):
        self.now += MS
        m = self.controller.state
        args = dict(goal=m.goal, session=m.session, stamp=self.now, now=self.now)
        cmd = self.controller.handle(event, **(args | updates))
        if cmd:
            (self.moves if cmd.kind == 'move' else self.cancels).append(cmd.goal)

    def approve(self, mid='op-m', **kw):
        self.now += MS
        return self.controller.approve(mid, self.target, self.frame, session='a1',
                                       now=self.now, **({'ready': True} | kw))

    def reobserve(self, oid):
        """A new frame for the same target, captured now."""
        self.now += MS
        t = SimpleNamespace(sec=self.now // 10**9, nanosec=self.now % 10**9)
        later = self.now + 900 * MS
        ob = self.frame.observations[0]
        self.frame.header.stamp = ob.last_seen = t
        ob.valid_until = SimpleNamespace(sec=later // 10**9, nanosec=later % 10**9)
        ob.observation_id = oid

    def finish(self):
        self.send('cancel')
        self.send('canceled')
        self.send('stopped')
        assert self.controller.state.phase == 'cancelled'

    def restart(self):
        self.controller.close()
        self.controller = Controller(self.path, freshness_ns=100 * MS, settings=self.settings,
                                     mock_approval=True)

    def log(self, kind):
        return [json.loads(d) for d, in self.controller.db.execute(
            'SELECT data FROM dispatch_log WHERE kind=? ORDER BY seq', (kind,))]


@pytest.fixture
def make(tmp_path):
    runs = []

    def build(**kw):
        runs.append(Auto(tmp_path / f'{len(runs)}.db', **kw))
        return runs[-1]
    yield build
    for r in runs:
        r.controller.close()


MISSING = [
    ({'confirmed': None}, 'confirmation'),
    ({'confirmed': ('fake_cctv_0', 'fake_cctv_0-s0', 2)}, 'confirmation'),
    ({'source': None}, 'source'),
    ({'handover_point': None}, 'handover_point'),
    ({'map_version': None}, 'map_version'),
    ({'config_version': None}, 'config_version'),
    ({'loaded': None}, 'load'),
    ({'loaded': False}, 'load'),
    ({'sensors_ok': None}, 'sensors'),
    ({'sensors_ok': False}, 'sensors'),
    ({'battery': None}, 'battery_unknown'),
    ({'battery': float('nan')}, 'battery_unknown'),
    ({'battery': 29.9}, 'battery_low'),
    ({'robot_ready': None}, 'robot_ready'),
    ({'robot_ready': False}, 'robot_ready'),
    ({'robot_session': None}, 'robot_ready'),
]


@pytest.mark.parametrize('change,reason', MISSING)
def test_each_missing_condition_holds_then_all_met_moves_once(make, change, reason):
    r = make()
    assert r.dispatch(**change) == [reason]
    assert r.controller.state is None and r.moves == []
    assert r.log('hold')[-1]['reasons'] == [reason]
    assert r.controller.auto['on']
    assert r.dispatch() == []
    assert r.moves == ['m1/handover']


def edit(**fields):
    def apply(ob):
        for name, value in fields.items():
            setattr(ob, name, value)
    return apply


@pytest.mark.parametrize('apply', [
    edit(position_valid=False), edit(track_state=2), edit(track_state=3), edit(track_id=2),
    lambda ob: edit(state=1)(ob.helmet), lambda ob: edit(state=0, confidence=0.0)(ob.helmet)])
def test_unusable_target_holds(make, apply):
    r = make()
    frame = deepcopy(r.frame)
    apply(frame.observations[0])
    assert r.dispatch(frame=frame) == ['target']
    assert r.moves == []


def test_expired_observation_holds(make):
    r = make()
    r.now += 1000 * MS
    assert r.dispatch() == ['target']
    assert r.moves == []


def test_no_battery_floor_means_no_auto_dispatch(make):
    r = make(settings=Settings(**TIMEOUTS))
    assert r.dispatch() == ['battery_floor_unset']
    assert r.moves == []
    assert r.approve(inputs=r.inputs(confirmed=None))
    r.claim(confirmed=None)
    assert r.moves == ['op-m/handover']


def test_default_off_never_dispatches(make):
    r = make(enable=False)
    assert r.controller.auto['reasons'] == ['default_off']
    assert r.dispatch() == ['auto_off']
    assert r.controller.state is None and r.moves == []


def test_mode_and_basis_are_recorded(make):
    r = make()
    r.dispatch()
    m = r.controller.state
    assert (m.mode, m.phase) == ('auto', 'sent')
    assert m.basis['inputs']['map_version'] == 'map1'
    assert m.basis['inputs']['handover_point'] == 'h1'
    assert m.basis['settings']['min_battery'] == 30.0
    assert m.basis['observation_id'] == 'fake_cctv_0-s0-t1-1'
    r.finish()
    r.reobserve('o2')
    assert r.approve()
    assert r.controller.state.mode == 'operator'


def test_duplicates_approval_overlap_and_second_target(make):
    r = make()
    second = deepcopy(r.frame.observations[0])
    second.track_id, second.observation_id = 2, 't2-1'
    r.frame.observations.append(second)
    other = (*r.source, 2)
    assert r.dispatch() == []
    assert r.dispatch() == ['active_mission']
    assert r.dispatch('m2') == ['active_mission']
    assert not r.approve()
    assert not r.approve('op-2', inputs=r.inputs())
    assert r.dispatch('m3', other, confirmed=other) == ['active_mission']
    r.reobserve('o2')
    assert r.dispatch('m4') == ['active_mission']
    assert r.moves == ['m1/handover']
    assert r.controller.db.execute('SELECT count(*) FROM approvals').fetchone() == (1,)


def test_operator_approval_first_blocks_auto(make):
    r = make()
    assert r.approve()
    assert r.dispatch() == ['active_mission']
    assert r.controller.state.mode == 'operator'


def test_redispatch_waits_for_limit_and_new_observation(make):
    r = make()
    r.dispatch()
    r.finish()
    closed = r.controller.state.last_ns
    r.reobserve('o2')
    assert r.dispatch('m2') == ['redispatch_wait']
    r.now = closed + LIMIT
    assert r.dispatch('m2') == []
    assert r.moves == ['m1/handover', 'm2/handover']


def test_redispatch_rejects_observation_from_before_the_close(make):
    r = make()
    r.dispatch()
    r.frame.observations[0].observation_id = 'late'
    r.frame.header.stamp.nanosec += 1
    r.finish()
    r.now += LIMIT
    assert r.dispatch('m2') == ['redispatch_old_observation']


def test_redispatch_unset_blocks_auto_but_not_operator(make):
    r = make(settings=Settings(min_battery=30.0, **TIMEOUTS))
    r.dispatch()
    r.finish()
    r.now += 10_000 * MS
    r.reobserve('o2')
    assert r.dispatch('m2') == ['redispatch_limit_unset']
    assert r.moves == ['m1/handover']
    assert r.approve()


def test_redispatch_limit_remembers_earlier_targets(make):
    r = make(settings=Settings(min_battery=30.0, **TIMEOUTS))
    r.dispatch()
    r.finish()
    first, second = r.target, (*r.source, 2)
    r.reobserve('t2-1')
    r.frame.observations[0].track_id = 2
    assert r.dispatch('m2', second, confirmed=second) == []
    r.finish()
    r.reobserve('o3')
    r.frame.observations[0].track_id = 1
    assert r.dispatch('m3', first) == ['redispatch_limit_unset']


def test_operator_off_and_cancel_of_auto_mission(make):
    r = make()
    r.dispatch()
    r.controller.disable_auto('op1', now=r.now)
    assert r.controller.auto['reasons'] == ['operator_off']
    assert r.controller.auto['operator'] == 'op1'
    assert r.controller.state.phase == 'sent'
    r.finish()
    assert r.cancels == ['m1/handover']
    r.now += LIMIT
    r.reobserve('o2')
    assert r.dispatch('m2') == ['auto_off']
    assert r.moves == ['m1/handover']


def open_unclaimed(r):
    r.now += MS
    assert r.controller.auto_dispatch('m1', r.target, r.frame, r.inputs(), now=r.now) == []


@pytest.mark.parametrize('change,reason', MISSING + [
    ({'handover_point': 'h2'}, 'handover_point_changed')])
def test_claim_rechecks_conditions(make, change, reason):
    r = make()
    open_unclaimed(r)
    r.claim(**change)
    assert r.moves == []
    assert reason in r.log('hold')[-1]['reasons']
    r.claim()
    assert r.moves == ['m1/handover']


def test_claim_without_inputs_or_after_off_sends_nothing(make):
    r = make()
    open_unclaimed(r)
    r.send('claim', frame=r.frame, ready=True)
    assert r.log('hold')[-1]['reasons'] == ['inputs']
    r.controller.disable_auto('op1', now=r.now)
    r.claim()
    assert r.enable() == []
    r.claim()
    assert r.log('hold')[-1]['reasons'] == ['auto_off']
    assert r.moves == []
    r.send('cancel')
    assert r.controller.state.phase == 'cancelled'


def disconnected(r):
    frame = deepcopy(r.frame)
    frame.source_status, frame.observations = 3, []
    return frame


def new_session(r):
    frame = deepcopy(r.frame)
    frame.session_id = 'new'
    return frame


OFF = [
    (lambda r: dict(inputs=r.inputs(source_ok=False)), 'source_lost'),
    (lambda r: dict(inputs=r.inputs(source_ok=None)), 'source_lost'),
    (lambda r: dict(inputs=r.inputs(), frame=disconnected(r)), 'source_lost'),
    (lambda r: dict(inputs=r.inputs(robot_stamp_ns=None)), 'robot_state_lost'),
    (lambda r: dict(inputs=r.inputs(robot_stamp_ns=r.now - 101 * MS)), 'robot_state_lost'),
    (lambda r: dict(inputs=r.inputs(robot_stamp_ns=r.now + 201 * MS)), 'robot_state_lost'),
    (lambda r: dict(inputs=r.inputs(map_version='map2')), 'map_changed'),
    (lambda r: dict(inputs=r.inputs(config_version='cfg2')), 'config_changed'),
    (lambda r: dict(inputs=r.inputs(source=('fake_cctv_0', 'new'))), 'source_changed'),
    (lambda r: dict(inputs=r.inputs(), frame=new_session(r)), 'source_changed'),
    (lambda r: dict(inputs=r.inputs(robot_session='a2')), 'robot_session_changed'),
    (lambda r: dict(inputs=r.inputs(robot_stamp_ns=r.now - 2 * MS), now=r.now - 2 * MS),
     'clock_reversed'),
]


@pytest.mark.parametrize('pending', [False, True])
@pytest.mark.parametrize('cause,reason', OFF)
def test_off_causes_stay_off_after_recovery(make, cause, reason, pending):
    r = make()
    if pending:
        open_unclaimed(r)
    else:
        r.now += 5 * MS
        r.controller.watch(r.inputs(), now=r.now)
    r.controller.watch(**({'now': r.now} | cause(r)))
    assert not r.controller.auto['on']
    assert r.controller.auto['reasons'] == [reason]
    r.now += 10 * MS
    for _ in range(3):
        r.controller.watch(r.inputs(), now=r.now, frame=r.frame)
        assert r.dispatch('m2')[0] == 'auto_off'
    assert r.moves == []
    assert r.controller.auto['reasons'] == [reason]
    assert len(r.log('off')) == 1
    assert r.enable() == []


@pytest.mark.parametrize('change,reason', [
    ({'source_ok': False}, 'source_lost'), ({'robot_stamp_ns': None}, 'robot_state_lost'),
    ({'map_version': 'map2'}, 'map_changed')])
def test_dispatch_itself_detects_off_cause(make, change, reason):
    r = make()
    assert r.dispatch(**change) == ['auto_off', reason]
    assert r.dispatch() == ['auto_off']
    assert r.moves == []


def test_clock_reversal_seen_by_handle(make):
    r = make()
    r.dispatch()
    m = r.controller.state
    r.controller.handle('accepted', m.goal, m.session, now=r.now - 5 * MS)
    assert r.controller.auto['reasons'] == ['clock_reversed']
    assert r.controller.state.phase == 'sent'


def test_restart_turns_off_and_lock_blocks_enable(make):
    r = make()
    r.dispatch()
    r.restart()
    assert r.controller.auto['reasons'] == ['restart']
    assert 'recovery_lock' in r.enable()
    assert r.dispatch('m2')[0] == 'auto_off'
    r.send('cancel')
    r.send('canceled')
    r.send('stopped')
    r.send('recover', ready=True)
    assert r.controller.state.phase == 'cancelled'
    r.now += LIMIT
    r.reobserve('o2')
    assert r.dispatch('m2') == ['auto_off']
    assert r.enable() == []
    assert r.dispatch('m2') == []
    assert r.moves == ['m1/handover', 'm2/handover']


def test_restart_while_idle_turns_off(make):
    r = make()
    r.restart()
    assert r.controller.auto['reasons'] == ['restart']
    assert r.dispatch() == ['auto_off']


def test_failed_delivery_waits_for_operator_without_lock(make):
    """Design 5.2 and T-C-07: a confirmed stop after a failed delivery is no lock."""
    r = make()
    r.dispatch()
    for event in ('accepted', 'aborted', 'stopped'):
        r.send(event)
    assert r.controller.state.phase == 'operator_wait'
    assert r.controller.auto['on']
    r.reobserve('o2')
    assert r.dispatch('m2') == ['active_mission']
    assert r.moves == ['m1/handover']


def test_failed_return_locks(make):
    r = make()
    r.dispatch()
    for event in ('accepted', 'success', 'stopped'):
        r.send(event)
    r.reobserve('o2')
    r.send('receive', frame=r.frame, ready=True)
    r.send('claim', ready=True, inputs=r.inputs())
    for event in ('accepted', 'aborted', 'stopped'):
        r.send(event)
    assert r.controller.state.phase == 'failed'
    assert r.controller.state.received
    assert r.controller.auto['reasons'] == ['recovery_lock']
    assert 'recovery_lock' in r.enable()
    r.controller.disable_auto('op1', now=r.now)


@pytest.mark.parametrize('change,reason', [
    ({'source_ok': False}, 'source_lost'), ({'robot_stamp_ns': None}, 'robot_state_lost'),
    ({'map_version': None}, 'map_version'), ({'config_version': None}, 'config_version'),
    ({'source': None}, 'source')])
def test_enable_refused_and_recorded(make, change, reason):
    r = make(enable=False)
    assert r.enable(**change) == [reason]
    assert r.log('refused') == [{'reasons': [reason], 'operator': 'op1'}]
    assert not r.controller.auto['on']


def test_enable_needs_operator_and_a_fresh_request(make):
    r = make(enable=False)
    assert r.controller.enable_auto('x', '', r.inputs(), now=r.now) == ['operator_required']
    assert r.enable('same') == []
    assert r.enable('next') == ['already_on']
    r.controller.disable_auto('op1', now=r.now)
    assert r.enable('same') == ['duplicate_request']
    assert not r.controller.auto['on']


def test_storage_failure_dispatches_nothing(make):
    r = make()
    r.controller.db.execute('PRAGMA query_only=ON')
    with pytest.raises(sqlite3.OperationalError):
        r.dispatch()
    assert r.controller.state is None and r.moves == []


def test_database_from_before_auto_dispatch_still_opens(make, tmp_path):
    path = tmp_path / 'old.db'
    db = sqlite3.connect(path)
    db.executescript("""
        CREATE TABLE approvals(mid TEXT PRIMARY KEY, obs TEXT UNIQUE);
        CREATE TABLE events(seq INTEGER PRIMARY KEY, event TEXT, snapshot TEXT);
    """)
    db.execute('INSERT INTO events(event,snapshot) VALUES (?,?)', ('stopped', json.dumps(dict(
        mid='m0', target=['fake_cctv_0', 'fake_cctv_0-s0', 1], session='a1',
        phase='completed', point='base', claim_ns=1, cancel_sent=False, result='success',
        result_ns=2, stop_ns=3, received=True, recovering=False, last_ns=3))))
    db.commit()
    db.close()
    r = Auto(path, settings=Settings(min_battery=30.0, **TIMEOUTS))
    assert r.controller.state.mode == 'operator'
    assert r.dispatch() == ['redispatch_limit_unset']
    r.controller.close()


# B confirmation gate: helmet.state and helmet.confirmed_state must both be NOT_WORN.

ABSENT = object()
UNCONFIRMED = [ABSENT, None, 0, 1, 3, -1, '2']


def with_confirmed(frame, value):
    frame = deepcopy(frame)
    helmet = frame.observations[0].helmet
    if value is ABSENT:
        del helmet.confirmed_state
    else:
        helmet.confirmed_state = value
    return frame


@pytest.mark.parametrize('value', UNCONFIRMED)
def test_unconfirmed_helmet_holds_auto_then_confirmed_moves_once(make, value):
    r = make()
    assert r.dispatch(frame=with_confirmed(r.frame, value)) == ['confirmed_state']
    assert r.controller.state is None and r.moves == []
    r.reobserve('o2')
    assert r.dispatch() == []
    assert r.moves == ['m1/handover']


@pytest.mark.parametrize('state,confidence', [(0, 0.0), (1, 0.9)])
def test_confirmed_alone_is_not_enough(make, state, confidence):
    r = make()
    helmet = r.frame.observations[0].helmet
    assert helmet.confirmed_state == 2
    helmet.state, helmet.confidence = state, confidence
    assert r.dispatch() == ['target']
    assert r.moves == []


def test_confirmed_helmet_does_not_replace_target_key_check(make):
    r = make()
    assert r.frame.observations[0].helmet.confirmed_state == 2
    assert r.dispatch(confirmed=(*r.source, 2)) == ['confirmation']
    assert r.moves == []


@pytest.mark.parametrize('value', UNCONFIRMED)
def test_unconfirmed_helmet_holds_operator_approval(make, value):
    r = make()
    r.now += MS
    assert not r.controller.approve('op-m', r.target, with_confirmed(r.frame, value),
                                    session='a1', now=r.now, inputs=r.inputs())
    assert r.controller.state is None
    assert r.log('hold')[-1]['reasons'] == ['confirmed_state']
    r.reobserve('o2')
    assert r.approve('op-2', inputs=r.inputs())


@pytest.mark.parametrize('value', UNCONFIRMED)
def test_unconfirmed_helmet_holds_first_claim(make, value):
    r = make()
    open_unclaimed(r)
    r.reobserve('o2')
    r.claim(frame=with_confirmed(r.frame, value))
    assert r.moves == []
    assert r.log('hold')[-1]['reasons'] == ['confirmed_state']
    r.reobserve('o3')
    r.claim()
    assert r.moves == ['m1/handover']


@pytest.mark.parametrize('value', [ABSENT, 0])
def test_manual_legacy_simulation_needs_no_confirmation(make, value):
    r = make(enable=False)
    r.frame = with_confirmed(r.frame, value)
    assert r.approve()
    r.send('claim', frame=r.frame, ready=True)
    assert r.moves == ['op-m/handover']


@pytest.mark.parametrize('value', UNCONFIRMED)
def test_unconfirmed_helmet_holds_first_claim_of_operator_mission(make, value):
    r = make(enable=False)
    assert r.approve(inputs=r.inputs())
    r.reobserve('o2')
    r.claim(frame=with_confirmed(r.frame, value))
    assert r.moves == []
    assert r.log('hold')[-1]['reasons'] == ['confirmed_state']
    r.reobserve('o3')
    r.claim()
    assert r.moves == ['op-m/handover']


def test_cooldown_holds_every_target_after_any_mission(make):
    r = make(settings=replace(FULL, redispatch_ns=0, cooldown_ns=LIMIT))
    assert r.approve('op-m')                    # an approved mission counts too
    r.finish()
    closed = r.controller.state.last_ns
    other = (*r.source, 2)
    r.reobserve('t2')
    r.frame.observations[0].track_id = 2
    assert r.dispatch('m2', other, confirmed=other) == ['cooldown_wait']
    r.now = closed + LIMIT - 2 * MS
    assert r.dispatch('m2', other, confirmed=other) == ['cooldown_wait']
    assert r.dispatch('m2', other, confirmed=other) == []
    assert r.moves == ['m2/handover']


def test_cooldown_unset_holds_only_after_a_mission(make):
    r = make(settings=replace(FULL, redispatch_ns=0, cooldown_ns=None))
    assert r.dispatch() == []
    r.finish()
    r.now += 10 * LIMIT
    r.reobserve('o2')
    assert r.dispatch('m2') == ['cooldown_unset']
    assert r.approve()


def test_switch_on_records_inputs_and_settings(make):
    r = make()
    on = r.controller.auto
    assert on['inputs']['confirmed'] == list(r.target) and on['inputs']['battery'] == 80.0
    assert on['settings']['min_battery'] == 30.0 and on['settings']['redispatch_ns'] == LIMIT
    assert on['config_version'] == 'cfg1' and on['robot_session'] == 'a1'
    assert on['source'] == r.source


def test_hold_rows_stay_few_while_the_track_id_changes_every_frame(make):
    r = make()
    start = r.now
    for n in range(200):                       # 20 s at 10 Hz
        r.now = start + (n + 1) * 100 * MS
        target = (*r.source, n + 10)
        r.reobserve(f'n{n}')
        r.frame.observations[0].track_id = target[2]
        r.dispatch(target=target, confirmed=target,
                   **({'loaded': False} if n % 2 else {'sensors_ok': False}))
    rows = r.log('hold')
    assert [h['reasons'] for h in rows[:2]] == [['sensors'], ['load']]
    assert len(rows) == 4 and r.moves == []    # each reason at once, again after 10 s
    r.dispatch(target=target, confirmed=target, battery=1.0)
    assert r.log('hold')[-1]['reasons'] == ['battery_low'] and len(r.log('hold')) == 5
