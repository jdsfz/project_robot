"""
Locker stop in the bridge and the node: load, operator confirmation, then the handover.

The stop itself is a user decision (12-21, asked by A). Names, the 120 s limit and the
confirm_load request are C provisional, not agreed with A or D.
"""

from dataclasses import replace
import json
from types import SimpleNamespace as NS

import pytest
from robot_mission.a_link import ALink, Send
from robot_mission.mission_bridge import locker_problem, MissionBridge, SimConfig
from test_a_link import Loop, POINTS, UUID
from test_mission_node import GAZEBO, MS, own, ros, Run  # noqa: F401 - ros is a fixture

SEC = 10**9
LIMIT = 120 * SEC
LOCKER = [1.80, -3.25, -1.5708]


class LockerRun(Run):
    config = SimConfig(locker_enabled=True, loaded=False)

    def make(self, once):
        return MissionBridge(
            self.path, publish=self.sent.append,
            log=lambda level, text: self.logs.append(text),
            command_ready=lambda: self.ready, demo_approve_once=once, config=self.config)

    def confirm(self, mission_id=None, request_id='load-1', operator='op'):
        return self.bridge.confirm_load(
            request_id, operator, self.state.mid if mission_id is None else mission_id,
            self.now, self.mono)

    def points(self):
        return [c['point'] for c in self.sent if c['kind'] == 'move']

    def shown(self):
        return self.bridge.mission_state(self.now, self.mono)

    def idle(self, **frame):
        """One 0.1 s step at rest: heartbeat, frame, repeated stop evidence, tick."""
        self.step(**frame)
        if self.state.last_goal or self.state.result:
            goal = self.state.goal if self.state.result else self.state.last_goal
            self.status('stopped', goal)
        self.bridge.tick(self.now, self.mono)


@pytest.fixture
def make(tmp_path):
    runs = []

    def factory(*, file=False, once=False, cls=LockerRun):
        runs.append(cls(str(tmp_path / 'm.db') if file else ':memory:', once))
        return runs[-1]

    yield factory
    for run in runs:
        run.bridge.close()


def to_locker(r):
    r.step()
    assert r.approve()[0]
    assert r.points() == ['locker']
    r.reply('accepted')
    return r


def loading(r):
    to_locker(r)
    r.reply('success')
    r.reply('stopped')
    assert r.state.phase == 'loading'
    return r


def test_whole_trip_waits_for_the_confirmation(make):
    r = loading(make())
    for _ in range(20):
        r.idle()
    assert r.points() == ['locker'] and r.state.phase == 'loading'
    ok, message = r.confirm()
    assert ok, message
    assert r.points() == ['locker', 'handover'] and r.state.loaded   # claimed in the call
    r.reply('accepted')
    r.reply('success')
    r.reply('stopped')
    r.step()
    assert r.bridge.receive(r.now, r.mono)[0]
    assert r.points() == ['locker', 'handover', 'base']
    for event in ('accepted', 'success', 'stopped'):
        r.reply(event)
    assert r.state.phase == 'completed'


def test_off_is_the_old_trip_and_the_old_state(make):
    r = make(cls=Run)
    r.step()
    assert r.approve()[0]
    assert r.sent[0]['point'] == 'handover'
    shown = r.bridge.mission_state(r.now, r.mono)
    assert not set(shown) & {'locker_enabled', 'loaded', 'load_started_ns', 'load_timeout_ns'}
    assert r.bridge.confirm_load('x', 'op', r.state.mid, r.now, r.mono) == (
        False, 'refused: locker_disabled')
    assert r.kinds() == ['move']


def test_state_shows_the_wait(make):
    r = make()
    assert r.shown()['locker_enabled'] is True and r.shown()['load_timeout_ns'] == LIMIT
    loading(r)
    shown = r.shown()
    assert (shown['phase'], shown['point'], shown['loaded']) == ('loading', 'locker', False)
    assert 0 < shown['load_started_ns'] <= r.now
    assert r.confirm()[0] and r.shown()['loaded'] is True


@pytest.mark.parametrize('loaded', [True, False])
def test_sim_loaded_never_replaces_the_confirmation(make, loaded):
    class Other(LockerRun):
        config = replace(LockerRun.config, loaded=loaded)
    r = loading(make(cls=Other))
    r.idle()
    assert r.bridge.inputs(r.mono).loaded is None
    assert r.points() == ['locker'] and not r.state.loaded


def test_auto_mode_goes_to_the_locker_too(make):
    r = make()
    r.step()
    assert r.bridge.auto_on(r.now, r.mono)[0]
    r.step()
    assert r.points() == ['locker'] and r.state.mode == 'auto'
    for event in ('accepted', 'success', 'stopped'):
        r.reply(event)
    assert r.state.phase == 'loading' and r.confirm()[0]
    assert r.points() == ['locker', 'handover']


@pytest.mark.parametrize('case,word', [
    ('mission', 'other_mission'), ('operator', 'operator_required'),
    ('request', 'operator_required'), ('moving', 'not_loading'), ('estop', 'estop_active'),
    ('stop', 'stop_evidence'), ('b', 'input_lost'), ('clock', 'clock_unset')])
def test_refused_confirmations_send_nothing(make, case, word):
    r = to_locker(make()) if case == 'moving' else loading(make())
    given = {'mission': {'mission_id': 'demo-other'}, 'operator': {'operator': ''},
             'request': {'request_id': ''}}.get(case, {})
    if case == 'estop':
        r.bridge.on_estop(True, r.now, r.mono)
    elif case == 'stop':
        for _ in range(7):
            r.step()          # heartbeats and frames go on, no stop report
    elif case == 'b':
        for _ in range(12):
            r.now += 100 * MS
            r.status('heartbeat')
            r.status('stopped', r.state.goal)
    if case == 'clock':
        answer = r.bridge.confirm_load('q', 'op', r.state.mid, 0, r.mono)
    else:
        answer = r.confirm(**given)
    assert answer[0] is False and word in answer[1] or (
        case == 'b' and 'not_loading' in answer[1] and r.state.reason == 'input_lost')
    assert r.points() == ['locker'] and not r.state.loaded


def test_the_same_request_never_loads_twice(make):
    r = loading(make())
    assert r.confirm()[0]
    assert not r.confirm()[0] and not r.confirm(request_id='load-2')[0]
    assert r.points() == ['locker', 'handover']


@pytest.mark.parametrize('late,ok', [(-1, True), (0, False), (1, False)])
def test_confirmation_at_the_limit(make, late, ok):
    r = loading(make())
    end = r.state.load_started_ns + LIMIT + late
    while end - r.now > 200 * MS:
        r.idle()
    r.now = end
    for_all = r.confirm()
    assert for_all[0] is ok, for_all
    assert r.points()[-1] == ('handover' if ok else 'base')


def test_timeout_returns_unreceived_and_does_not_start_again(make):
    r = make()
    r.step()
    assert r.bridge.auto_on(r.now, r.mono)[0]
    r.step()
    for event in ('accepted', 'success', 'stopped'):
        r.reply(event)
    start = r.state.load_started_ns
    while r.points() == ['locker']:
        r.idle()
        assert r.now - start <= LIMIT + 200 * MS
    assert r.now - start >= LIMIT
    assert r.points() == ['locker', 'base'] and r.state.unreceived
    for event in ('accepted', 'success', 'stopped'):
        r.reply(event)
    assert r.state.phase == 'unreceived'
    for _ in range(4000):   # 400 s: past the 300 s and 30 s limits of auto mode
        r.step()
    assert r.points() == ['locker', 'base'] and not r.bridge.controller.auto['on']


def test_target_out_of_view_is_fine_on_the_way_but_not_for_the_receipt(make):
    r = to_locker(make())
    for _ in range(30):
        r.step(tracks=())
    assert r.state.phase == 'moving'
    for event in ('success', 'stopped'):
        r.reply(event)
    r.idle(tracks=())
    assert r.confirm()[0]
    r.reply('accepted')
    for _ in range(30):
        r.step(tracks=())
    assert r.state.phase == 'moving' and r.points() == ['locker', 'handover']
    for event in ('success', 'stopped'):
        r.reply(event)
    r.step(tracks=(7,))     # somebody else stands there: never taken for the target
    assert not r.bridge.receive(r.now, r.mono)[0] and not r.state.received


@pytest.mark.parametrize('leg', ['locker', 'handover'])
@pytest.mark.parametrize('fault', ['b_silent', 'b_session', 'a_session', 'a_silent', 'estop'])
def test_faults_still_stop_both_legs(make, leg, fault):
    r = to_locker(make())
    if leg == 'handover':
        r.reply('success')
        r.reply('stopped')
        assert r.confirm()[0]
        r.reply('accepted')
    moves = r.points()
    if fault == 'estop':
        r.bridge.on_estop(True, r.now, r.mono)
    for _ in range(25):
        r.now += 100 * MS
        if fault != 'a_silent':
            r.status('heartbeat', session='a2' if fault == 'a_session' else 'a1')
        if fault != 'b_silent':
            r.frame(session='s1' if fault == 'b_session' else 's0')
        r.bridge.tick(r.now, r.mono)
    assert r.kinds()[-1] == 'cancel' and r.points() == moves
    assert r.state.recovering or r.state.phase == 'halting'


def test_slow_sim_uses_the_ros_clock_for_the_limit(make):
    r = loading(make())
    wall = r.mono
    for _ in range(200):    # simulated time at a tenth of the wall time
        r.idle()
        r.freeze(300 * MS)
        r.status('heartbeat', stamp_ns=r.now)
        r.freeze(600 * MS - 200 * MS)
    assert r.mono - wall > LIMIT
    assert r.state.phase == 'loading'


def test_restart_while_loading_starts_nothing(make):
    r = loading(make(file=True))
    r.restart()
    for _ in range(10):
        r.step()
    assert r.points() == ['locker'] and not r.confirm()[0]


@pytest.mark.parametrize('env,change,ok', [
    ('mock', {}, True), ('gazebo', {}, True), ('real', {}, False),
    ('gazebo', {'load_timeout_ns': 0}, False), ('gazebo', {'load_timeout_ns': True}, False),
    ('gazebo', {'load_timeout_ns': 1.5}, False), ('gazebo', {'locker_enabled': 1}, False),
    ('real', {'locker_enabled': False}, True),
    ('mock', {'locker_enabled': False, 'load_timeout_ns': 0}, False)])
def test_start_rule(env, change, ok):
    config = replace(SimConfig(locker_enabled=True), **change)
    assert (locker_problem(env, config) == '') is ok


def test_defaults_are_off():
    c = SimConfig()
    assert c.locker_enabled is False and c.load_timeout_ns == LIMIT


def test_a_link_sends_the_locker_pose_only_when_it_has_one():
    base = {'handover': [0.2, 2.9, 0.0], 'base': [-1.6, 2.9, 0.0]}
    move = {'kind': 'move', 'goal': 'm/locker', 'session': 's', 'point': 'locker'}
    for points, sent in ((base | {'locker': LOCKER}, True), (base, False)):
        link = ALink(points)
        link.session = 's'
        requests, _ = link.command(move, 10 * SEC, 10 * SEC, server_ready=True)
        assert bool(requests) is sent
        if sent:
            assert isinstance(requests[0], Send)
            assert [requests[0].pose.x, requests[0].pose.y, requests[0].pose.yaw] == LOCKER


ON = [('sim_locker_enabled', True)]


def test_node_hands_the_settings_to_the_bridge_and_a(ros):  # noqa: F811
    make, _ = ros
    node = make(GAZEBO + ON + [('sim_load_timeout_ns', 5 * SEC)])
    assert node.bridge.config.locker_enabled is True
    assert node.bridge.config.load_timeout_ns == 5 * SEC
    pose = node.link.poses['locker']
    assert [pose.x, pose.y, pose.yaw] == LOCKER


def test_node_default_has_no_locker(ros):  # noqa: F811
    make, _ = ros
    node = make(GAZEBO)
    assert node.bridge.config.locker_enabled is False and 'locker' not in node.link.poses


def test_local_topic_exists_only_with_the_locker_and_the_link(ros):  # noqa: F811
    make, _ = ros
    topic = '/mission_demo/confirm_load'
    tcp = [('d_tcp_enable', True), ('d_tcp_port', 0)]
    for params, there in ((ON + tcp, True), (tcp, False), (ON, False)):
        node = make(params)
        names = own(node)
        assert (topic in names['sub'], topic + '_reply' in names['pub']) == (there, there)
        node.close_d_link()


def test_local_request_reaches_the_bridge_and_is_answered(ros):  # noqa: F811
    make, _ = ros
    node = make(ON + [('d_tcp_enable', True), ('d_tcp_port', 0)])
    asked, out = [], []
    node.bridge.confirm_load = lambda *a: asked.append(a) or (False, 'refused: not_loading')
    node.local_pub = NS(publish=lambda m: out.append(json.loads(m.data)))
    line = {'v': 1, 'type': 'request', 'request_id': 'r1', 'kind': 'confirm_load',
            'mission_id': 'demo-1', 'operator': 'op'}
    node.on_local_request(NS(data=json.dumps(line)))
    node.on_local_request(NS(data='not json'))
    node.on_local_request(NS(data=json.dumps(line | {'request_id': 'r2', 'kind': 'cancel'})))
    assert len(out) == 3 and [a['type'] for a in out[1:]] == ['error', 'error']
    assert len(asked) <= 1      # the console may refuse first: no such mission is open
    node.close_d_link()


@pytest.mark.parametrize('extra,word', [
    ([('env', 'real')], 'sim_locker_enabled'), ([('point_locker', [1.0, 2.0])], 'point_locker'),
    ([('sim_load_timeout_ns', 0)], 'sim_load_timeout_ns'),
    ([('sim_locker_enabled', "'false'")], 'sim_locker_enabled')])
def test_node_refuses_bad_settings(ros, extra, word):  # noqa: F811
    make, mission_node = ros
    with pytest.raises(mission_node.StartRefused) as error:
        make(GAZEBO + [p for p in ON if p[0] != extra[0][0]] + extra)
    assert word in str(error.value)


# ------------------------------- with the real A link (Gazebo path), without ROS
class LockerLoop(Loop):
    def __init__(self):
        super().__init__()
        self.bridge.close()
        self.link = ALink(POINTS | {'locker': LOCKER})
        self.bridge = MissionBridge(
            ':memory:', publish=self.publish, log=lambda *a: self.logs.append(a),
            command_ready=lambda: self.ready, robot_inputs=self.link.readiness, env='gazebo',
            config=SimConfig(handover_point='bay_1', map_version='classroom_v1',
                             config_version='c1', heartbeat_freshness_ns=2 * SEC,
                             locker_enabled=True))

    def arrive(self):
        goal = self.requests[-1].goal
        self.feed(self.link.goal_response(goal, True, UUID, self.now, self.now))
        self.step()
        self.feed(self.link.result(goal, 4, self.now, self.now))
        for _ in range(8):
            self.step()
        return goal


@pytest.fixture
def loop():
    lp = LockerLoop()
    lp.step()
    assert lp.bridge.approve(lp.now, lp.now)[0]
    assert lp.arrive().endswith('/locker') and lp.state.phase == 'loading'
    yield lp
    lp.bridge.close()


def test_a_link_keeps_the_stop_evidence_while_loading(loop):
    for _ in range(100):        # 10 s, five times the freshness limit of A
        loop.step()
    ok, message = loop.bridge.confirm_load('q', 'op', loop.state.mid, loop.now, loop.now)
    assert ok, message
    assert loop.requests[-1].goal.endswith('/handover')
    assert loop.arrive() and loop.state.phase == 'receipt'


def test_a_link_timeout_drives_back(loop):
    for _ in range(1210):
        loop.step()
    assert loop.requests[-1].goal.endswith('/base') and loop.state.unreceived


def test_a_link_estop_while_loading_resumes_to_the_locker(loop):
    loop.bridge.on_estop(True, loop.now, loop.now)
    loop.step()
    assert (loop.state.phase, loop.state.reason) == ('operator_wait', 'estop')
    sent = len(loop.requests)
    for _ in range(1300):       # past the load limit as well: nothing moves by itself
        loop.bridge.on_estop(False, loop.now, loop.now)
        loop.step()
    assert len(loop.requests) == sent
    ok, message = loop.bridge.resume(loop.now, loop.now)
    assert ok, message
    assert loop.requests[-1].goal.endswith('/locker/1')
    assert loop.arrive() and loop.state.phase == 'loading'


# ------------------------------- the operator names the worker again (new track ID)
def at_handover(r, **frame):
    """Arrived with the load; the target has another track ID by now."""
    loading(r)
    assert r.confirm()[0]
    for event in ('accepted', 'success', 'stopped'):
        r.reply(event)
    r.idle(**({'tracks': (7,)} | frame))
    return r


def again(r, track=7, request_id='re-1', operator='op', mission_id=None):
    return r.bridge.reconfirm_target(request_id, operator, mission_id or r.state.mid, track,
                                     r.now, r.mono)


def test_new_track_id_needs_the_operator_and_then_a_receipt(make):
    r = at_handover(make())
    for _ in range(20):
        r.idle(tracks=(7,))
    assert r.state.target[2] == 1 and not r.bridge.receive(r.now, r.mono)[0]
    moves = r.points()
    ok, message = again(r)
    assert ok, message
    m = r.state
    assert (m.target, m.phase, m.received) == (('fake_cctv_0', 's0', 7), 'receipt', False)
    assert r.points() == moves                                      # moves nothing
    assert not r.bridge.receive(r.now, r.mono)[0]                   # needs a newer look
    r.idle(tracks=(7,))
    assert r.bridge.receive(r.now, r.mono)[0] and r.points() == moves + ['base']
    record = m.basis['target_checks'][-1]
    assert record['operator'] == 'op' and record['previous'][2] == 1
    assert record['target'][2] == 7


@pytest.mark.parametrize('frame,track,word', [
    ({'tracks': (7, 8)}, 7, 'ambiguous_target'), ({'tracks': (8,)}, 7, 'track_mismatch'),
    ({'confirmed': 0}, 7, 'ambiguous_target'), ({'tracks': ()}, 7, 'confirmed_state')])
def test_reconfirm_needs_exactly_the_named_unworn_person(make, frame, track, word):
    r = at_handover(make(), **frame)
    ok, message = again(r, track)
    assert not ok and word in message
    assert r.state.target[2] == 1 and not r.state.received


@pytest.mark.parametrize('case,word', [
    ('session', 'source'), ('camera', 'source'), ('mission', 'other_mission'),
    ('operator', 'operator_required'), ('estop', 'estop_active'), ('silent', 'source')])
def test_reconfirm_refusals_keep_the_target(make, case, word):
    r = at_handover(make())
    given = {'mission': {'mission_id': 'demo-x'}, 'operator': {'operator': ''}}.get(case, {})
    if case == 'session':
        r.step(tracks=(7,), session='s1')
    elif case == 'camera':
        r.step(tracks=(7,), camera='cam2')
    elif case == 'estop':
        r.bridge.on_estop(True, r.now, r.mono)
    elif case == 'silent':
        r.now += 1100 * MS
        r.status('heartbeat')
    ok, message = again(r, **given)
    assert not ok and word in message and r.state.target[2] == 1


def test_reconfirm_only_at_the_handover_and_only_with_the_locker(make):
    r = loading(make())
    r.idle(tracks=(7,))
    assert again(r) == (False, 'refused: not_at_handover')
    off = make(cls=Run)
    off.step()
    assert off.approve()[0]
    assert again(off) == (False, 'refused: locker_disabled')
