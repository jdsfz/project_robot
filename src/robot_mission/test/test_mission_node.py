"""Guards of the mission node glue, without ROS: fake frames, fake clocks."""

import json
from types import SimpleNamespace as NS

import pytest

from robot_mission.mission_bridge import MissionBridge, parse_status

MS = 1_000_000


def stamp(ns):
    return NS(sec=ns // 10**9, nanosec=ns % 10**9)


class Run:
    def __init__(self, path=':memory:', once=False):
        self.path = path
        self.now = 10 * 10**9
        self.sent, self.logs = [], []
        self.seq = 0
        self.ready = True
        self.offset = 0  # monotonic minus ROS clock
        self.bridge = self.make(once)

    def make(self, once):
        return MissionBridge(self.path, publish=self.sent.append,
                             log=lambda level, text: self.logs.append(text),
                             command_ready=lambda: self.ready, demo_approve_once=once)

    def restart(self, once=False):
        self.bridge.close()
        self.bridge = self.make(once)

    def frame(self, *, confirmed=2, state=2, position_valid=True, tracks=(1,),
              camera='fake_cctv_0'):
        self.seq += 1

        def ppe(value, confirmed_state):
            return NS(state=value, confirmed_state=confirmed_state,
                      confidence=0.9 if value else 0.0, reason='')

        obs = [NS(observation_id=f'ob-{t}-{self.seq}', track_id=t, track_state=1,
                  last_seen=stamp(self.now), valid_until=stamp(self.now + 10**9),
                  position_valid=position_valid, position=NS(x=2.5, y=-2.5, z=0.0),
                  helmet=ppe(state, confirmed), vest=ppe(0, 0), gloves=ppe(0, 0))
               for t in tracks]
        self.bridge.on_frame(
            NS(header=NS(stamp=stamp(self.now), frame_id='map'), camera_id=camera,
               session_id='s0', source_status=1, observations=obs),
            self.now, self.mono)

    def status(self, event, goal='', session='a1', **override):
        data = {'event': event, 'session': session, 'goal': goal, 'stamp_ns': self.now}
        self.bridge.on_status(json.dumps(data | override), self.now, self.mono)

    def step(self, **frame):
        self.now += 100 * MS
        self.status('heartbeat')
        self.frame(**frame)

    def reply(self, event, **kwargs):
        self.now += 20 * MS
        self.status(event, kwargs.pop('goal', self.state.goal), **kwargs)

    def approve(self):
        return self.bridge.approve(self.now, self.mono)

    def cancel(self):
        return self.bridge.cancel(self.now, self.mono)

    @property
    def mono(self):
        return self.now + self.offset

    def jump(self, ros_ns):
        """Leap the ROS clock ahead while the monotonic clock stands still."""
        self.now += ros_ns
        self.offset -= ros_ns

    def freeze(self, mono_ns):
        """Pass time on the monotonic clock only."""
        self.offset += mono_ns

    @property
    def state(self):
        return self.bridge.controller.state

    def kinds(self):
        return [c['kind'] for c in self.sent]


@pytest.fixture
def make(tmp_path):
    runs = []

    def factory(*, file=False, once=False):
        runs.append(Run(str(tmp_path / 'm.db') if file else ':memory:', once))
        return runs[-1]

    yield factory
    for run in runs:
        run.bridge.close()


@pytest.fixture
def moving(make):
    r = make()
    r.step()
    assert r.approve()[0]
    r.reply('accepted')
    assert r.state.phase == 'moving'
    return r


def test_default_never_self_approves(make):
    r = make()
    for _ in range(50):
        r.step()
    assert r.sent == [] and r.state is None


def test_demo_approves_once_and_sends_one_move(make):
    r = make(once=True)
    for _ in range(50):
        r.step()
        if r.state and r.state.phase == 'sent':
            r.reply('accepted')
    assert r.kinds() == ['move']


def test_demo_does_not_approve_another_camera(make):
    r = make(once=True)
    for _ in range(10):
        r.step(camera='raspbot_cam')
    assert r.sent == [] and r.state is None


def test_demo_does_not_approve_again_after_mission_closed(make):
    r = make(once=True)
    r.step()
    r.step()
    assert r.kinds() == ['move']
    r.reply('accepted')
    assert r.cancel()[0]
    r.reply('canceled')
    r.reply('stopped')
    assert r.state.phase == 'cancelled'
    for _ in range(20):
        r.step()
    assert r.kinds() == ['move', 'cancel']


def test_no_heartbeat(make):
    r = make()
    r.frame()
    assert r.approve() == (False, 'no_heartbeat')
    assert r.sent == []


def test_stale_heartbeat_message_is_not_adopted(make):
    r = make()
    r.status('heartbeat', stamp_ns=r.now - 10**9)
    r.frame()
    assert r.approve() == (False, 'no_heartbeat')


def test_heartbeat_that_went_stale_holds_approval(make):
    r = make()
    r.step()
    r.now += 700 * MS
    r.frame()
    ok, reason = r.approve()
    assert not ok and 'robot_state_stale' in reason
    assert r.sent == []


def test_no_command_subscriber(make):
    r = make()
    r.ready = False
    r.step()
    ok, reason = r.approve()
    assert not ok and 'robot_ready' in reason
    assert r.sent == []


@pytest.mark.parametrize('confirmed', [0, 1])
def test_unconfirmed_helmet(make, confirmed):
    r = make()
    r.step(confirmed=confirmed)
    assert r.approve() == (False, 'confirmed_state')
    assert r.sent == []


@pytest.mark.parametrize('frame', [{'position_valid': False}, {'state': 1}, {'tracks': ()}])
def test_no_valid_candidate(make, frame):
    r = make()
    r.step(**frame)
    assert r.approve() == (False, 'no_valid_candidate')
    assert r.sent == []


def test_ambiguous_targets(make):
    r = make()
    r.step(tracks=(1, 2))
    assert r.approve() == (False, 'ambiguous_target')


def test_silent_b_holds_approval(make):
    r = make()
    r.step()
    r.now += 2 * 10**9
    r.status('heartbeat')
    ok, _ = r.approve()
    assert not ok and r.sent == []


def test_claim_rechecks_confirmation(make):
    r = make()
    r.ready = True
    r.step()
    r.bridge._claim = lambda now, mono: None
    assert r.approve()[0]
    del r.bridge._claim
    r.now += 100 * MS
    r.frame(confirmed=0)  # the newest frame is judged before any further claim
    assert r.sent == [] and r.state.phase == 'pending'
    assert any('held reasons=confirmed_state' in line for line in r.logs)


def test_move_payload_and_trace(make):
    r = make()
    r.step()
    ok, mid = r.approve()
    assert ok
    assert r.sent == [{'kind': 'move', 'goal': f'{mid}/handover', 'session': 'a1',
                       'point': 'handover', 'mission_id': mid,
                       'observation_id': 'ob-1-1'}]
    assert (f'trace observation_id=ob-1-1 mission_id={mid} goal={mid}/handover phase=sent '
            'recovering=false reason=') in r.logs


def test_duplicate_approval(moving):
    assert moving.approve() == (False, 'active_mission')
    assert moving.kinds() == ['move']


def test_success_then_stopped_reaches_receipt(moving):
    moving.reply('success')
    assert moving.state.phase == 'await_stop'
    moving.reply('stopped')
    assert moving.state.phase == 'receipt'
    assert moving.kinds() == ['move']


def test_success_alone_is_not_delivery(moving):
    moving.reply('success')
    moving.step()
    assert moving.state.phase == 'await_stop'


@pytest.mark.parametrize('change', [
    {'session': 'other'}, {'goal': 'other/handover'}, {'stamp_ns': 1},
])
def test_wrong_or_stale_status_is_ignored(moving, change):
    moving.now += 20 * MS
    data = {'event': 'success', 'session': 'a1', 'goal': moving.state.goal,
            'stamp_ns': moving.now} | change
    moving.bridge.on_status(json.dumps(data), moving.now, moving.mono)
    assert moving.state.phase == 'moving' and not moving.state.result


@pytest.mark.parametrize('text', [
    'x', '[]', '{}',
    '{"event":"success","session":"a1","goal":"g","stamp_ns":1.5}',
    '{"event":"success","session":"a1","goal":"g","stamp_ns":true}',
    '{"event":"teleport","session":"a1","goal":"g","stamp_ns":1}',
    '{"event":[],"session":"a1","goal":"g","stamp_ns":1}',
    '{"event":"heartbeat","session":"a1","goal":"g","stamp_ns":1}',
    '{"event":"success","session":"","goal":"g","stamp_ns":1}',
    '{"event":"success","session":"a1","goal":"g\\ud800","stamp_ns":1}',
    '{"event":"success","session":"a1","goal":"g\\ntrace","stamp_ns":1}',
    '{"event":"heartbeat","session":"a\\ud800","goal":"","stamp_ns":1}',
    '{"event":"success","session":"a1","goal":"' + 'g' * 257 + '","stamp_ns":1}',
])
def test_malformed_status(text):
    assert parse_status(text) is None


def test_cancel_service_forwards_one_cancel(moving):
    assert moving.cancel() == (True, 'requested')
    assert moving.kinds() == ['move', 'cancel']
    moving.step()
    assert moving.kinds() == ['move', 'cancel']


def test_cancel_without_mission(make):
    assert make().cancel() == (False, 'no_open_mission')


def test_lost_heartbeat_returns_cancel_through_watch(moving):
    moving.now += 700 * MS
    moving.bridge.tick(moving.now, moving.mono)
    assert moving.kinds() == ['move', 'cancel']
    assert moving.state.recovering


def test_new_mock_session_locks_and_cancels(moving):
    moving.now += 100 * MS
    moving.status('heartbeat', session='a2')
    assert moving.kinds() == ['move', 'cancel']
    assert moving.state.recovering


@pytest.mark.parametrize('once', [False, True])
def test_restart_cancels_live_goal_and_never_moves_again(make, once):
    r = make(file=True)
    r.step()
    assert r.approve()[0]
    r.reply('accepted')
    goal = r.state.goal
    r.ready = False
    r.restart(once)
    r.bridge.tick(r.now, r.mono)  # a cancel from here may be lost: nobody listens yet
    before = len(r.sent)
    r.ready = True
    r.step()
    assert r.sent[before:] and r.kinds()[before:] == ['cancel']  # resent once reachable
    for _ in range(20):
        r.step()
    assert r.kinds().count('move') == 1 and len(r.sent) == before + 1
    assert {c['goal'] for c in r.sent} == {goal}
    assert r.state.recovering


def test_clock_not_started(make):
    r = make(once=True)
    r.bridge.tick(0, 0)
    assert r.bridge.approve(0, 0) == (False, 'clock_unset')
    assert r.sent == []


def test_ros_clock_jump_cancels_stale_goal(moving):
    moving.jump(1_630 * MS)  # the wall clock leap seen in WSL, with no new heartbeat
    moving.bridge.tick(moving.now, moving.mono)
    assert moving.kinds() == ['move', 'cancel']
    assert moving.state.recovering


def test_ros_clock_jump_blocks_approval(make):
    r = make()
    r.step()
    r.jump(1_630 * MS)
    r.frame()
    ok, reason = r.approve()
    assert not ok and 'robot_state_stale' in reason
    assert r.sent == []


def test_frozen_ros_clock_with_frozen_heartbeat_fails_closed(make):
    r = make()
    r.step()
    for _ in range(10):
        r.freeze(100 * MS)  # frames keep arriving, the ROS clock and heartbeat stand still
        r.status('heartbeat', stamp_ns=r.now)
        r.frame()
    ok, reason = r.approve()
    assert not ok and 'robot_ready' in reason
    assert r.sent == []


def test_frozen_ros_clock_cancels_live_goal(moving):
    for _ in range(10):
        moving.freeze(100 * MS)
        moving.status('heartbeat', stamp_ns=moving.now)
        moving.frame()
    assert moving.kinds() == ['move', 'cancel']
    assert moving.state.recovering


def test_fresh_heartbeat_in_both_clocks_keeps_the_goal(moving):
    for _ in range(20):
        moving.step()
    assert moving.kinds() == ['move'] and moving.state.phase == 'moving'


def test_clock_not_started_ignores_everything(make):
    r = make(once=True)
    r.bridge.on_status(json.dumps({'event': 'heartbeat', 'session': 'a1', 'goal': '',
                                   'stamp_ns': 1}), 0, 0)
    r.bridge.on_frame(NS(), 0, 0)
    r.bridge.tick(0, 0)
    assert r.bridge.session is None and r.bridge.frame is None
    assert r.bridge.cancel(0, 0) == (False, 'clock_unset')
    assert r.sent == [] and r.state is None


def _claimed(make):
    r = make()
    r.step()
    assert r.approve()[0]
    return r


@pytest.mark.parametrize('skew', [-10 * MS, 0, 10 * MS])
def test_accepted_tolerates_clock_skew(make, skew):
    r = _claimed(make)
    r.now += 20 * MS
    r.status('accepted', r.state.goal, stamp_ns=r.state.claim_ns + skew)
    assert r.state.phase == 'moving'


@pytest.mark.parametrize('skew', [-10 * MS, 10 * MS])
def test_result_and_stop_tolerate_skew_after_four_seconds_of_movement(make, skew):
    r = _claimed(make)
    r.reply('accepted')
    for _ in range(40):
        r.step()
    assert r.state.phase == 'moving'
    r.now += 20 * MS
    r.status('success', r.state.goal, stamp_ns=r.now + skew)
    assert r.state.phase == 'await_stop' and r.state.result == 'success'
    r.now += 20 * MS
    r.status('stopped', r.state.goal, stamp_ns=r.now + skew)
    assert r.state.phase == 'receipt'
    assert r.kinds() == ['move']


def test_canceled_tolerates_skew(make):
    r = _claimed(make)
    r.reply('accepted')
    assert r.cancel()[0]
    r.now += 20 * MS
    r.status('canceled', r.state.goal, stamp_ns=r.now + 10 * MS)
    r.now += 20 * MS
    r.status('stopped', r.state.goal, stamp_ns=r.now + 10 * MS)
    assert r.state.phase == 'cancelled'


@pytest.mark.parametrize('event', ['accepted', 'success', 'rejected'])
def test_stamp_beyond_tolerance_is_still_ignored(make, event):
    r = _claimed(make)
    r.reply('accepted')
    before = r.state.phase
    r.now += 20 * MS
    for stamp in (r.state.claim_ns - 300 * MS, r.now + 300 * MS):
        r.status(event, r.state.goal, stamp_ns=stamp)
    assert r.state.phase == before and not r.state.result


def test_stop_evidence_from_before_the_result_is_not_upgraded(make):
    r = _claimed(make)
    r.reply('accepted')
    r.reply('success')
    result = r.state.result_ns
    r.now += 20 * MS
    for stamp in (result - 10 * MS, result):
        r.status('stopped', r.state.goal, stamp_ns=stamp)
        assert r.state.phase == 'await_stop'
    r.status('stopped', r.state.goal, stamp_ns=r.now + 10 * MS)
    assert r.state.phase == 'receipt'


def test_skewed_status_of_another_goal_is_still_ignored(make):
    r = _claimed(make)
    r.now += 20 * MS
    r.status('accepted', 'other/handover', stamp_ns=r.state.claim_ns)
    assert r.state.phase == 'sent'


@pytest.mark.parametrize('lead', [10 * MS, 150 * MS])
def test_stop_older_than_raw_result_is_rejected_after_clamping(make, lead):
    r = _claimed(make)
    r.reply('accepted')
    r.now += 20 * MS
    raw = r.now + lead
    r.status('success', r.state.goal, stamp_ns=raw)
    assert r.state.phase == 'await_stop'
    r.now += 6 * MS
    r.status('stopped', r.state.goal, stamp_ns=raw - MS)  # before the result in A's clock
    r.status('stopped', r.state.goal, stamp_ns=raw)
    assert r.state.phase == 'await_stop'
    r.now += 6 * MS
    r.status('stopped', r.state.goal, stamp_ns=raw + MS)
    assert r.state.phase == 'receipt'
    assert r.kinds() == ['move']


def test_unknown_raw_result_fails_closed_after_restart(make):
    r = make(file=True)
    r.step()
    assert r.approve()[0]
    r.reply('accepted')
    r.reply('success')
    r.restart()
    for _ in range(5):
        r.step()
        r.reply('stopped', goal=r.state.goal)
    assert r.state.phase != 'receipt'


def _outage(r):
    """Lose A's heartbeat for longer than its freshness limit, ticking meanwhile."""
    for _ in range(8):
        r.now += 100 * MS
        r.bridge.tick(r.now, r.mono)
        r.frame()


def test_cancel_lost_in_an_outage_is_resent_once_on_reconnection(moving):
    goal = moving.state.goal
    _outage(moving)
    assert moving.kinds() == ['move', 'cancel'] and moving.state.live
    for _ in range(20):
        moving.step()
    assert moving.kinds() == ['move', 'cancel', 'cancel']
    assert {c['goal'] for c in moving.sent} == {goal}
    assert moving.state.recovering and moving.state.live  # no stop is assumed


def test_operator_cancel_during_an_outage_is_resent_once(moving):
    moving.ready = False
    assert moving.cancel() == (True, 'requested')
    moving.ready = True
    for _ in range(10):
        moving.step()
    assert moving.kinds() == ['move', 'cancel', 'cancel']
    assert moving.state.phase == 'cancelling'  # requested is not cancelled
    moving.reply('canceled')
    assert moving.state.phase == 'cancelling'
    moving.reply('stopped')
    assert moving.state.phase == 'cancelled'


def test_outage_right_after_the_cancel_also_resends(moving):
    assert moving.cancel()[0]
    _outage(moving)
    before = moving.kinds().count('cancel')
    for _ in range(10):
        moving.step()
    assert moving.kinds().count('cancel') == before + 1
    assert moving.kinds().count('move') == 1


def test_cancel_is_not_resent_after_a_result(moving):
    assert moving.cancel()[0]
    moving.ready = False
    moving.step()
    moving.reply('canceled')
    moving.ready = True
    for _ in range(5):
        moving.step()
    assert moving.kinds() == ['move', 'cancel']


def test_cancel_is_not_resent_to_a_new_session(moving):
    _outage(moving)
    for _ in range(5):
        moving.now += 100 * MS
        moving.status('heartbeat', session='a2')
        moving.frame()
    assert moving.kinds() == ['move', 'cancel']
    assert moving.state.recovering
