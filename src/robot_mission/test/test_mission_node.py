"""Guards of the mission node glue, without ROS: fake frames, fake clocks."""

import json
import time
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


# ---------------------------------------------------------------- env switch
def test_mock_recover_after_an_outage(moving):
    _outage(moving)
    for _ in range(5):
        moving.step()
    assert moving.bridge.recover(moving.now, moving.mono)[0] is False   # result pending
    moving.reply('canceled')
    moving.reply('stopped')
    ok, message = moving.bridge.recover(moving.now, moving.mono)
    assert ok and 'cancelled' in message
    assert moving.state.phase == 'cancelled'
    assert moving.kinds() == ['move', 'cancel', 'cancel']


def test_mock_a_restart_then_recover(moving):
    """F3: the restarted mock A never had the goal, so its result cannot arrive."""
    goal = moving.state.goal
    for _ in range(5):
        moving.step()                          # heartbeats from a1
    moving.now += 100 * MS
    moving.status('heartbeat', session='a2')   # mock A restarted
    for _ in range(10):
        moving.now += 100 * MS
        moving.status('heartbeat', session='a2')
        moving.frame()
    assert moving.state.recovering and moving.state.reason == 'robot_session_changed'
    assert moving.kinds() == ['move', 'cancel']
    ok, message = moving.bridge.recover(moving.now, moving.mono)
    assert not ok and 'result_pending' in message      # limit: only close_on_site
    # If the old mock A still reports the goal (it was alive after all), recover works.
    moving.reply('canceled', goal=goal, session='a1')
    moving.reply('stopped', goal=goal, session='a1')
    ok, message = moving.bridge.recover(moving.now, moving.mono)
    assert ok and moving.state.phase == 'cancelled'


def test_result_before_the_first_heartbeat_after_a_c_restart(make):
    """F4: a result of the mission's own session is recorded, then the lock holds."""
    r = make(file=True)
    r.step()
    assert r.approve()[0]
    r.reply('accepted')
    goal = r.state.goal
    r.restart()
    r.reply('success', goal=goal)              # no heartbeat yet
    assert r.state.result == 'success'
    for _ in range(20):
        r.step()
        r.reply('stopped', goal=goal)
    assert r.state.phase not in ('receipt', 'completed')
    assert r.kinds().count('move') == 1


GAZEBO = [('env', 'gazebo'), ('sim_handover_point', 'bay_1'),
          ('sim_map_version', 'classroom_v1'), ('sim_config_version', 'c1'),
          ('point_handover', [1.225, 0.9, 1.5708]), ('point_base', [-2.0, -3.455, -1.5708]),
          ('sim_loaded', True), ('sim_min_battery', 0.2), ('sim_frame_timeout_ns', 1000000000),
          ('sim_response_timeout_ns', 2000000000), ('sim_stop_timeout_ns', 4000000000)]


@pytest.fixture
def ros():
    rclpy = pytest.importorskip('rclpy')
    pytest.importorskip('project_robot_interfaces.msg')
    from robot_mission import mission_node
    nodes = []

    def make(params):
        args = ['--ros-args']
        for name, value in params:
            text = json.dumps(value) if isinstance(value, list) else str(value).lower() \
                if isinstance(value, bool) else str(value)
            args += ['-p', f'{name}:={text}']
        rclpy.try_shutdown()
        rclpy.init(args=args)
        nodes.append(mission_node.MissionNode())
        return nodes[-1]

    yield make, mission_node
    for node in nodes:
        node.bridge.close()
        node.destroy_node()
    rclpy.try_shutdown()


def _type_name(cls):
    """ROS type name of a generated message or service class, e.g. std_srvs/srv/Trigger."""
    package, kind = cls.__module__.split('.')[:2]
    return f'{package}/{kind}/{cls.__name__}'


def own(node):
    """
    Return the node's own endpoints as {name: type}, read from its objects.

    No graph query: right after a node is created, discovery may not have listed its
    endpoints yet, which made graph-based checks flaky.
    """
    return {'pub': {p.topic_name: _type_name(p.msg_type) for p in node.publishers},
            'sub': {s.topic_name: _type_name(s.msg_type) for s in node.subscriptions},
            'srv': {v.srv_name: _type_name(v.srv_type) for v in node.services}}


def test_mock_env_keeps_the_mock_command_topic(ros):
    make, _ = ros
    node = make([])
    assert node.env == 'mock' and node.link is None
    assert own(node)['pub'].get('/mission_demo/command') == 'std_msgs/msg/String'


@pytest.mark.parametrize('drop', ['sim_handover_point', 'sim_map_version',
                                  'sim_config_version', 'point_handover', 'point_base',
                                  'sim_loaded', 'sim_min_battery', 'sim_frame_timeout_ns',
                                  'sim_response_timeout_ns', 'sim_stop_timeout_ns'])
def test_gazebo_refuses_mock_values_or_missing_points(ros, drop):
    make, mission_node = ros
    with pytest.raises(mission_node.StartRefused) as error:
        make([p for p in GAZEBO if p[0] != drop])
    assert drop in str(error.value)


@pytest.mark.parametrize('extra,word', [
    ([('demo_approve_once', True)], 'demo_approve_once'),
    ([('env', 'real'), ('use_sim_time', True)], 'use_sim_time'),
])
def test_launch_rules_refuse_start(ros, extra, word):
    make, mission_node = ros
    with pytest.raises(mission_node.StartRefused) as error:
        make(GAZEBO + extra)
    assert word in str(error.value)


def test_integer_where_a_float_is_expected_is_accepted(ros):
    make, _ = ros
    node = make([('status_timeout_sec', 2), ('sim_battery', 1)])
    assert node.get_parameter('status_timeout_sec').value == 2
    assert node.bridge.config.battery == 1.0 and type(node.bridge.config.battery) is float


def test_unknown_env_refuses(ros):
    make, mission_node = ros
    with pytest.raises(mission_node.StartRefused):
        make([('env', 'simulation')])


def test_gazebo_uses_nav2_and_robot_status_only(ros):
    pytest.importorskip('nav2_msgs.action')
    msgs = pytest.importorskip('project_robot_interfaces.msg')
    if not hasattr(msgs, 'RobotStatus'):
        pytest.skip('RobotStatus not built')
    make, _ = ros
    node = make(GAZEBO + [('stop_turn_radps', 0.1)])
    assert node.link is not None and not hasattr(node, 'pub')
    assert node.link.stop_turn == 0.1 and node.link.cancel_all is False
    assert node.link.send_timeout_ns == 2000000000
    mine = own(node)
    assert '/mission_demo/command' not in mine['pub']
    assert node.bridge.demo_pending is False
    assert mine['sub'].get('/robot/status') == 'project_robot_interfaces/msg/RobotStatus'
    assert mine['sub'].get('/odom') == 'nav_msgs/msg/Odometry'
    # Only ROS's own /rosout and /parameter_events: no velocity or e-stop output.
    assert set(mine['pub']) <= {'/rosout', '/parameter_events', '/mission_demo/mission_state'}
    assert not set(mine['pub']) & {'/cmd_vel', '/cmd_vel_safe', '/cmd_vel_teleop',
                                   '/safety/estop'}
    battery = node.bridge.inputs(0).battery
    assert battery is None  # no RobotStatus yet: unknown, not SIM_ONLY_BATTERY


@pytest.mark.parametrize('name', ['demo_approve_once', 'cancel_all_on_unknown_goal',
                                  'sim_loaded'])
def test_bool_given_as_a_string_refuses_start(ros, name):
    make, mission_node = ros
    with pytest.raises(mission_node.StartRefused) as error:
        make([(name, "'false'")])
    assert name in str(error.value)


def test_missing_override_table_starts_mock_and_refuses_the_others(ros, monkeypatch):
    make, mission_node = ros
    assert mission_node.given_parameters(object()) == set()
    real = mission_node.given_parameters
    monkeypatch.setattr(mission_node, 'given_parameters',
                        lambda node: real(NS()))   # as if rclpy had no such table
    assert make([]).link is None
    with pytest.raises(mission_node.StartRefused) as error:
        make(GAZEBO)
    assert 'sim_loaded must be set explicitly' in str(error.value)


def test_no_move_goes_out_while_shutting_down(ros):
    make, _ = ros
    node = make(GAZEBO)
    node.cancel_own_goals(wait_sec=0.0)
    assert node.closing is True
    node.publish_command({'kind': 'move', 'goal': 'm9/handover', 'session': 's1',
                          'point': 'handover'})
    assert 'm9/handover' not in node.link.goals


def test_cancel_all_requests_expire(ros):
    make, mission_node = ros
    node = make(GAZEBO + [('cancel_all_on_unknown_goal', True)])
    logs = []
    node.log = lambda level, text: logs.append((level, text))
    old = time.monotonic_ns() - mission_node.CANCEL_ALL_EXPIRY_NS - 1
    node.cancel_all_pending = [('old', old), ('new', time.monotonic_ns())]
    node._send_cancel_all()   # no Nav2 here: the service is never ready
    assert [r for r, _ in node.cancel_all_pending] == ['new']
    assert any(level == 'error' and 'dropped' in text and 'old' in text
               for level, text in logs)


def test_sigterm_takes_the_clean_shutdown_path(tmp_path):
    pytest.importorskip('rclpy')
    pytest.importorskip('project_robot_interfaces.msg')
    import os
    import signal
    import subprocess
    import sys
    db = tmp_path / 'mission.db'
    env = dict(os.environ, ROS_DOMAIN_ID='83', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    proc = subprocess.Popen(
        [sys.executable, '-c', 'from robot_mission.mission_node import main; main()',
         '--ros-args', '-p', f'db_path:={db}'],
        env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline and not db.exists():
            time.sleep(0.1)
        time.sleep(1.0)
        proc.send_signal(signal.SIGTERM)
        out, _ = proc.communicate(timeout=20)
    finally:
        if proc.poll() is None:
            proc.kill()
    assert proc.returncode == 0, out


@pytest.mark.parametrize('params', [[], GAZEBO])
def test_recover_service_exists(ros, params):
    make, _ = ros
    node = make(params)
    services = own(node)['srv']
    for name in ('approve', 'cancel', 'recover', 'receive', 'return_unreceived', 'resume'):
        assert services.get(f'/mission_demo/{name}') == 'std_srvs/srv/Trigger'
    assert services.get('/mission_demo/close_on_site') == 'std_srvs/srv/SetBool'
    assert own(node)['pub'].get('/mission_demo/mission_state') == 'std_msgs/msg/String'
    assert not set(services) & {'/mission_demo/auto_on', '/mission_demo/auto_off',
                                '/mission_demo/manual_handover'}
    response = node.on_recover(None, NS(success=None, message=''))
    assert response.success is False and response.message.startswith('refused: ')


def test_second_sigint_does_not_cut_the_shutdown_cleanup(tmp_path):
    pytest.importorskip('rclpy')
    pytest.importorskip('project_robot_interfaces.msg')
    import os
    import signal
    import subprocess
    import sys
    db = tmp_path / 'mission.db'
    args = ['--ros-args', '-p', f'db_path:={db}']
    for name, value in GAZEBO:
        text = json.dumps(value) if isinstance(value, list) else str(value).lower() \
            if isinstance(value, bool) else str(value)
        args += ['-p', f'{name}:={text}']
    env = dict(os.environ, ROS_DOMAIN_ID='84', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    proc = subprocess.Popen(
        [sys.executable, '-c', 'from robot_mission.mission_node import main; main()', *args],
        env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline and not db.exists():
            time.sleep(0.1)
        time.sleep(1.0)
        proc.send_signal(signal.SIGINT)
        time.sleep(0.2)                        # inside the 0.5 s cleanup wait
        proc.send_signal(signal.SIGINT)
        out, _ = proc.communicate(timeout=20)
    finally:
        if proc.poll() is None:
            proc.kill()
    assert proc.returncode == 0, out
    assert 'shutdown cancel failed' not in out
    assert 'more stop signal(s) during the shutdown cleanup' in out


class _Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def _stopper():
    pytest.importorskip('rclpy')
    from robot_mission.mission_node import Stopper
    clock, killed = _Clock(), []
    return Stopper(clock=clock, kill=killed.append), clock, killed


def test_first_signal_starts_the_shutdown_and_later_ones_are_counted():
    stopper, _, killed = _stopper()
    assert stopper(2, None) is None   # never raises: only asks for the shutdown
    assert stopper.requested
    stopper(2, None)                  # before the cleanup began: counted
    stopper.cleanup()
    stopper(15, None)
    assert stopper.extra == 2 and killed == []


def test_a_signal_during_a_cleanup_without_a_signal_is_counted():
    stopper, _, killed = _stopper()
    stopper.cleanup()                 # e.g. the node refused to start
    stopper(2, None)
    assert stopper.extra == 1 and killed == [] and not stopper.requested


def test_third_extra_signal_ends_a_hung_cleanup():
    stopper, _, killed = _stopper()
    stopper(2, None)
    assert stopper.requested
    stopper.cleanup()
    stopper(2, None)
    stopper(2, None)
    assert killed == []
    stopper(15, None)
    assert killed == [15]


def test_a_signal_after_the_cleanup_deadline_ends_it():
    stopper, clock, killed = _stopper()
    stopper(2, None)
    assert stopper.requested
    stopper.cleanup()
    clock.t += 2.9
    stopper(2, None)
    assert killed == []
    clock.t += 0.1
    stopper(2, None)
    assert killed == [2]


_FLOOD = """
import sys, time
import rclpy
from nav_msgs.msg import Odometry
from project_robot_interfaces.msg import TargetObservation, TargetObservationArray
rclpy.init()
node = rclpy.create_node('flood')
obs = node.create_publisher(TargetObservationArray, '/perception/observations', 10)
odom = node.create_publisher(Odometry, '/odom', 10)
period = 1.0 / float(sys.argv[1])
while rclpy.ok():
    msg = TargetObservationArray()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.header.frame_id = 'map'
    msg.camera_id, msg.session_id = 'fake_cctv_0', 's0'
    # Big messages keep rclpy converting most of the time, where a raised signal broke.
    msg.observations = [TargetObservation() for _ in range(50)]
    obs.publish(msg)
    odom.publish(Odometry())
    time.sleep(period)
"""


def _sigint_under_load(tmp_path, params, domain, runs, rate_hz=1000):
    """Start the node while messages flood in, SIGINT it, and return each outcome."""
    import os
    import signal
    import subprocess
    import sys
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain),
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    flood = subprocess.Popen([sys.executable, '-c', _FLOOD, str(rate_hz)], env=env,
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    outcomes = []
    try:
        for n in range(runs):
            db = tmp_path / f'mission{n}.db'
            args = ['--ros-args', '-p', f'db_path:={db}']
            for name, value in params:
                text = json.dumps(value) if isinstance(value, list) else \
                    str(value).lower() if isinstance(value, bool) else str(value)
                args += ['-p', f'{name}:={text}']
            proc = subprocess.Popen(
                [sys.executable, '-c', 'from robot_mission.mission_node import main; main()',
                 *args], env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True)
            try:
                deadline = time.monotonic() + 20
                while time.monotonic() < deadline and not db.exists():
                    time.sleep(0.05)
                time.sleep(0.5 + 0.037 * n)   # vary the moment within the message flow
                start = time.monotonic()
                proc.send_signal(signal.SIGINT)
                out, _ = proc.communicate(timeout=20)
                outcomes.append((proc.returncode, time.monotonic() - start, out))
            finally:
                if proc.poll() is None:
                    proc.kill()
    finally:
        flood.terminate()
        flood.wait(timeout=10)
    return outcomes


@pytest.mark.parametrize('params,domain,runs', [([], 85, 6), (GAZEBO, 86, 3)])
def test_sigint_while_messages_flood_in_exits_cleanly(tmp_path, params, domain, runs):
    """The raising handler failed 3 of 25 such runs with a pybind RuntimeError."""
    pytest.importorskip('rclpy')
    pytest.importorskip('project_robot_interfaces.msg')
    pytest.importorskip('nav_msgs.msg')
    for code, seconds, out in _sigint_under_load(tmp_path, params, domain, runs=runs):
        assert code == 0, out
        assert 'Traceback' not in out, out
        assert seconds < 3.0, out


class _Logger:
    def __init__(self):
        self.lines = []

    def info(self, text):
        self.lines.append(('info', text))

    def warning(self, text):
        self.lines.append(('warn', text))

    def error(self, text):
        self.lines.append(('error', text))

    def get_child(self, name):
        import rclpy.logging
        return rclpy.logging.get_logger('test').get_child(name)


@pytest.mark.parametrize('params,expected', [([], 0), (GAZEBO, 1)])
def test_provisional_items_are_logged_once_outside_mock(ros, monkeypatch, params, expected):
    make, mission_node = ros
    logger = _Logger()
    monkeypatch.setattr(mission_node.MissionNode, 'get_logger', lambda self: logger)
    node = make(params)
    node.on_timer()
    node.on_timer()
    notes = [t for level, t in logger.lines if 'not agreed with A' in t]
    assert len(notes) == expected
    if expected:
        assert all(level == 'warn' for level, t in logger.lines if t in notes)
        for word in ('C judgement', 'C-A1 #4', 'C-A2', 'C-A6', 'C-A1 #6', 'C-A1 #9',
                     'B, D and team items'):
            assert word in notes[0]


# ------------------------------------------------- operator console requests (C-D1)
def _receipt(r):
    r.reply('success')
    r.reply('stopped')
    assert r.state.phase == 'receipt'
    r.step()


def test_receive_is_refused_outside_receipt(make, moving):
    r = make()
    r.step()
    assert r.bridge.receive(r.now, r.mono) == (False, 'refused: no_open_mission')
    ok, message = moving.bridge.receive(moving.now, moving.mono)
    assert not ok and 'not_receipt phase=moving' in message
    assert moving.kinds() == ['move'] and not moving.state.received


def test_receive_records_the_receipt_and_sends_one_return_goal(moving):
    _receipt(moving)
    ok, message = moving.bridge.receive(moving.now, moving.mono)
    assert ok and message.startswith('received: mission demo-')
    assert moving.state.received and moving.state.point == 'base'
    assert moving.kinds() == ['move', 'move'] and moving.sent[-1]['point'] == 'base'
    for _ in range(5):
        moving.step()
    assert moving.kinds() == ['move', 'move']
    ok, message = moving.bridge.receive(moving.now, moving.mono)
    assert not ok and 'not_receipt' in message


def test_receive_needs_fresh_stop_evidence(moving):
    moving.reply('success')
    moving.reply('stopped')
    moving.freeze(0)
    moving.now += 600 * MS                     # older than the 0.5 s freshness
    moving.status('heartbeat')
    moving.frame()
    ok, message = moving.bridge.receive(moving.now, moving.mono)
    assert not ok and 'stop_evidence' in message
    assert moving.kinds() == ['move']


def test_return_unreceived_from_operator_wait(moving):
    ok, message = moving.bridge.return_unreceived(moving.now, moving.mono)
    assert not ok and 'not_waiting' in message
    _receipt(moving)
    assert moving.cancel() == (True, 'recorded')
    assert moving.state.phase == 'operator_wait'
    ok, message = moving.bridge.return_unreceived(moving.now, moving.mono)
    assert ok and message.startswith('returning: mission ')
    assert moving.state.unreceived and moving.sent[-1]['point'] == 'base'
    assert moving.kinds() == ['move', 'move']
    rows = moving.bridge.controller.db.execute(
        "SELECT data FROM dispatch_log WHERE kind='return_unreceived'").fetchall()
    assert [json.loads(d)['operator'] for d, in rows] == ['console_no_identity']


def test_resume_is_refused_outside_operator_wait(moving):
    ok, message = moving.bridge.resume(moving.now, moving.mono)
    assert not ok and 'not_waiting' in message
    assert moving.kinds() == ['move']


def _a_restarted(moving):
    for _ in range(3):
        moving.step()
    for _ in range(10):
        moving.now += 100 * MS
        moving.status('heartbeat', session='a2')
        moving.frame()
    assert moving.state.recovering and moving.kinds() == ['move', 'cancel']


def test_close_on_site_is_refused_without_a_lock_or_a_confirmation(moving):
    ok, message = moving.bridge.close_on_site(True, moving.now, moving.mono)
    assert not ok and 'not_locked' in message
    _a_restarted(moving)
    ok, message = moving.bridge.close_on_site(False, moving.now, moving.mono)
    assert not ok and 'stop_evidence' in message
    assert moving.state.recovering and moving.state.phase != 'cancelled'


def test_close_on_site_records_the_operator_and_never_moves_again(moving):
    _a_restarted(moving)
    ok, message = moving.bridge.close_on_site(True, moving.now, moving.mono)
    assert ok and "operator's stop confirmation" in message
    assert message.endswith('cancel sent again, no move sent')
    m = moving.state
    assert m.phase == 'cancelled' and not m.recovering
    record = m.basis['closed_on_site']
    assert record['operator'] == 'console_no_identity' and record['stop_confirmed'] is True
    assert 'close_on_site' in record['evidence'] and record['result_lost']
    rows = moving.bridge.controller.db.execute(
        "SELECT data FROM dispatch_log WHERE kind='close_on_site'").fetchall()
    assert len(rows) == 1
    for _ in range(30):
        moving.now += 100 * MS
        moving.status('heartbeat', session='a2')
        moving.frame()
    assert moving.kinds() == ['move', 'cancel', 'cancel']  # one cancel at the close only
    ok, message = moving.bridge.close_on_site(True, moving.now, moving.mono)
    assert not ok and 'not_locked' in message
    state = moving.bridge.mission_state(moving.now, moving.mono)
    assert state['phase'] == 'cancelled' and state['closed_on_site'] is True


def test_operator_requests_wait_for_the_clock(make):
    r = make()
    for call in (r.bridge.receive, r.bridge.return_unreceived, r.bridge.resume):
        assert call(0, 0) == (False, 'refused: clock_unset')
    assert r.bridge.close_on_site(True, 0, 0) == (False, 'refused: clock_unset')


def test_mission_state_snapshot(make):
    r = make()
    state = r.bridge.mission_state(r.now, r.mono)
    assert state['phase'] == 'idle' and state['mission_id'] == ''
    assert state['auto_on'] is False and state['a_ready'] is False
    r.step()
    assert r.approve()[0]
    state = r.bridge.mission_state(r.now, r.mono)
    assert state['mission_id'] == r.state.mid and state['phase'] == 'sent'
    assert state['open'] is True and state['goal'] == r.state.goal
    assert state['a_ready'] is True and state['a_session'] == 'a1'
    json.dumps(state)


@pytest.mark.parametrize('params,env', [([], 'mock'), (GAZEBO, 'gazebo')])
def test_mission_state_is_published_on_change_and_each_second(ros, params, env):
    make, mission_node = ros
    node = make(params)
    sent = []
    node.state_pub = NS(publish=lambda msg: sent.append(json.loads(msg.data)))
    node.publish_state()
    node.publish_state()
    assert len(sent) == 1 and sent[0]['env'] == env and sent[0]['phase'] == 'idle'
    assert sent[0]['stop_source'] == ('mock_a' if env == 'mock' else 'c_odom_judgement')
    node._state_mono -= mission_node.STATE_PERIOD_NS
    node.publish_state()
    assert len(sent) == 2


@pytest.mark.parametrize('params', [[], GAZEBO])
def test_close_on_site_service_passes_the_confirmation(ros, params):
    make, _ = ros
    node = make(params)
    seen = []
    node.bridge.close_on_site = lambda confirmed, now, mono: seen.append(confirmed) or (
        False, 'refused: x')
    for data in (True, False):
        response = node.on_close_on_site(NS(data=data), NS(success=None, message=''))
        assert response.success is False and response.message == 'refused: x'
    assert seen == [True, False]


def test_receipt_then_return_completes_the_mission(moving):
    _receipt(moving)
    assert moving.bridge.receive(moving.now, moving.mono)[0]
    moving.reply('accepted')
    moving.reply('success')
    moving.reply('stopped')
    assert moving.state.phase == 'completed' and moving.state.received
    for _ in range(5):
        moving.step()
    assert moving.kinds() == ['move', 'move']


def test_old_mission_without_inputs_never_starts_on_readiness(make):
    """P2: a handover claim takes no readiness from the bridge."""
    r = make()
    r.step()
    target = ('fake_cctv_0', 's0', 1)
    r.bridge.controller.mock_approval = True   # how an old DB got such a mission
    assert r.bridge.controller.approve('old-1', target, r.bridge.frame, session='a1',
                                       now=r.now, ready=True)
    r.bridge.controller.mock_approval = False
    assert 'inputs' not in r.state.basis and r.state.phase == 'pending'
    for _ in range(20):
        r.step()
    assert r.kinds() == [] and r.state.phase == 'pending'


def test_receipt_recorded_before_a_c_crash_does_not_return_on_its_own(make):
    """P4: the restart lock keeps the return goal until an operator acts."""
    r = make(file=True)
    r.step()
    assert r.approve()[0]
    r.reply('accepted')
    _receipt(r)
    m = r.state
    r.bridge.controller.handle('receive', m.goal, m.session, now=r.now, ready=True,
                               frame=r.bridge.frame, inputs=r.bridge.inputs(r.mono))
    assert r.state.received and r.state.point == 'base' and r.state.phase == 'pending'
    r.restart()                                # C died before claiming the return goal
    for _ in range(20):
        r.step()
    assert r.kinds() == ['move'] and r.state.recovering
    for call in (r.bridge.return_unreceived, r.bridge.receive, r.bridge.resume):
        assert call(r.now, r.mono)[0] is False
    assert r.kinds() == ['move']


def test_resume_success_sends_a_new_handover_goal(moving):
    _receipt(moving)
    assert moving.cancel() == (True, 'recorded')
    assert moving.state.phase == 'operator_wait'
    moving.step()
    moving.reply('stopped')
    ok, message = moving.bridge.resume(moving.now, moving.mono)
    assert ok and message.startswith('resumed: mission ')
    assert moving.kinds() == ['move', 'move'] and moving.sent[-1]['point'] == 'handover'
    rows = moving.bridge.controller.db.execute(
        "SELECT data FROM dispatch_log WHERE kind='resume'").fetchall()
    assert [json.loads(d)['operator'] for d, in rows] == ['console_no_identity']


def test_close_on_site_of_a_live_goal_after_the_response_timeout(moving):
    _outage(moving)
    for _ in range(5):
        moving.step()                          # same A session again, still no result
    assert moving.state.recovering and moving.state.live
    ok, message = moving.bridge.close_on_site(True, moving.now, moving.mono)
    assert not ok and 'result_pending' in message
    for _ in range(25):
        moving.step()                          # past the 2 s response timeout
    ok, message = moving.bridge.close_on_site(True, moving.now, moving.mono)
    assert ok, message
    assert moving.state.basis['closed_on_site']['result_lost'] == 'response_timeout'
    assert moving.kinds().count('move') == 1 and moving.kinds()[-1] == 'cancel'
    for _ in range(10):
        moving.step()
    assert moving.kinds().count('move') == 1


def test_close_on_site_refusal_records_that_the_stop_was_not_confirmed(moving):
    _a_restarted(moving)
    assert not moving.bridge.close_on_site(False, moving.now, moving.mono)[0]
    (data,), = moving.bridge.controller.db.execute(
        'SELECT data FROM dispatch_log WHERE kind=? ORDER BY seq DESC LIMIT 1',
        ('refused',)).fetchall()
    record = json.loads(data)
    assert record['stop_confirmed'] is False and 'stop_evidence' in record['reasons']
    assert 'data=false' in record['evidence'] and 'did not confirm' in record['evidence']
    assert 'data=true' not in record['evidence']
