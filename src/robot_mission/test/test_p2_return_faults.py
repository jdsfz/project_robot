"""
P2: A rejects the return goal and the stop evidence stays missing.

Two layers, both on the actual mission code with simulated inputs only:
- MissionBridge + Controller on a virtual clock (mock A JSON events, fake B frames);
- MissionNode env=gazebo on an isolated localhost ROS domain with a fake Nav2 action
  server, a fake RobotStatus / odometry publisher and a fake B. No Gazebo, no hardware.

Expected: the mission enters the recovery lock (failed, recovering, return_failed), no
move is ever sent again by itself (operator approval, auto mode, resume and receive are
all refused), recover is refused as stop_evidence until a stop newer than the rejection
arrives, and releasing the lock only closes the mission.

The fault inputs (which goal is rejected, how the stop goes missing, the speeds and
times below) are test values C chose (C 임의, 다른 파트 미합의); nothing here is an agreed
contract with A, B or D.
"""

import json
import time

import pytest

from test_mission_node import _receipt, GAZEBO, MS, Run

LOCK = ('failed', True, 'return_failed')
S = 1000 * MS


@pytest.fixture
def make(tmp_path):
    runs = []

    def factory(*, file=False):
        runs.append(Run(str(tmp_path / f'm{len(runs)}.db') if file else ':memory:'))
        return runs[-1]

    yield factory
    for run in runs:
        run.bridge.close()


def lock_of(r):
    m = r.state
    return m.phase, m.recovering, m.reason


def to_return(r):
    """Deliver, record the receipt and send the return goal <mid>/base (phase sent)."""
    if r.state is None or r.state.phase != 'sent':
        r.step()
        assert r.approve()[0]
    r.reply('accepted')
    _receipt(r)
    assert r.bridge.receive(r.now, r.mono)[0]
    m = r.state
    assert (m.goal, m.phase, m.point) == (m.mid + '/base', 'sent', 'base')
    assert r.kinds() == ['move', 'move'] and r.sent[-1]['point'] == 'base'
    return m.mid


def reject(r):
    r.reply('rejected')
    m = r.state
    assert lock_of(r) == LOCK
    assert (m.result, m.live, m.cancel_sent) == ('rejected', False, False)


# How the stop evidence of the rejected return goes missing. Each is ignored by C.
def _stale(r):       # older than the 0.5 s freshness
    r.status('stopped', r.state.goal, stamp_ns=r.now - 600 * MS)


def _before(r):      # not newer than the rejection itself
    r.status('stopped', r.state.goal, stamp_ns=r.state.result_ns)


def _old_goal(r):    # a stop of the handover goal that ended before
    r.status('stopped', r.state.mid + '/handover')


def _other_a(r):     # another A session
    r.status('stopped', r.state.goal, session='a2')


MISSING = {'silent': lambda r: None, 'stale': _stale, 'before_result': _before,
           'old_goal': _old_goal, 'other_session': _other_a}


def no_redispatch(r, moves=2):
    """Every way to start a trip is refused and nothing was sent since the return goal."""
    before = r.state
    assert r.approve() == (False, 'active_mission')
    ok, message = r.bridge.auto_on(r.now, r.mono)
    assert not ok and 'recovery_lock' in message, message
    for call in (r.bridge.resume, r.bridge.receive, r.bridge.return_unreceived):
        ok, message = call(r.now, r.mono)
        assert not ok and message.startswith('refused: '), message
    assert r.state == before
    assert r.kinds() == ['move'] * moves, r.sent
    state = r.bridge.mission_state(r.now, r.mono)
    assert (state['phase'], state['recovering'], state['reason'], state['a_result'],
            state['open'], state['auto_on']) == ('failed', True, 'return_failed',
                                                 'rejected', True, False)


def quiet(r, how, steps=15, tracks=(2,)):
    """Let time pass with A alive and B showing another unworn worker."""
    for _ in range(steps):
        r.step(tracks=tracks)
        MISSING[how](r)
        assert lock_of(r) == LOCK


@pytest.mark.parametrize('how', sorted(MISSING))
def test_rejected_return_locks_and_missing_stop_keeps_the_lock(make, how):
    r = make()
    mid = to_return(r)
    stop_before = r.state.stop_ns
    reject(r)
    quiet(r, how)   # 1.5 s: the stop of the handover goal is no evidence any more
    assert r.state.stop_ns == stop_before
    assert r.bridge.recover(r.now, r.mono) == (False, 'refused: stop_evidence')
    no_redispatch(r)
    assert r.state.mid == mid
    # Only its own goals were ever sent, each once.
    assert [c['goal'] for c in r.sent] == [mid + '/handover', mid + '/base']
    missions = {json.loads(s)['mid'] for s, in r.bridge.controller.db.execute(
        'SELECT snapshot FROM events')}
    assert missions == {mid}


def test_lock_ends_only_on_recover_after_a_fresh_stop_and_starts_nothing(make):
    r = make()
    mid = to_return(r)
    reject(r)
    quiet(r, 'silent')
    assert r.bridge.recover(r.now, r.mono) == (False, 'refused: stop_evidence')
    r.reply('stopped')   # a stop of the rejected goal, newer than the rejection
    assert lock_of(r) == LOCK and r.state.stop_ns > r.state.result_ns
    for _ in range(5):   # the evidence alone releases nothing
        r.step(tracks=(2,))
        r.reply('stopped')
    no_redispatch(r)
    ok, message = r.bridge.recover(r.now, r.mono)
    assert ok and message == f'recovered: mission {mid} closed as cancelled'
    assert (r.state.phase, r.state.recovering) == ('cancelled', False)
    for _ in range(20):  # nothing restarts by itself after the release
        r.step(tracks=(2,))
    assert r.kinds() == ['move', 'move']
    assert r.bridge.mission_state(r.now, r.mono)['auto_on'] is False
    # A new trip needs a new approval, and then it is a new mission.
    ok, new = r.approve()
    assert ok and new != mid and r.sent[-1]['goal'] == new + '/handover'


def test_stop_evidence_that_expired_again_refuses_recover(make):
    r = make()
    to_return(r)
    reject(r)
    r.reply('stopped')
    quiet(r, 'silent', steps=7)   # 0.7 s later the stop is too old again
    assert r.bridge.recover(r.now, r.mono) == (False, 'refused: stop_evidence')
    no_redispatch(r)


def test_auto_mode_goes_off_on_the_lock_and_dispatches_nobody(make):
    r = make(file=True)
    r.step(tracks=())
    assert r.bridge.auto_on(r.now, r.mono) == (True, 'auto mode on')
    r.step()
    assert r.kinds() == ['move'] and r.state.mode == 'auto'
    mid = to_return(r)
    assert r.bridge.mission_state(r.now, r.mono)['auto_on'] is True
    reject(r)
    state = r.bridge.mission_state(r.now, r.mono)
    assert (state['auto_on'], state['auto_off_reasons']) == (False, ['recovery_lock'])
    # Past the auto cooldown (30 s) and the redispatch limit (300 s) of the mock config.
    for _ in range(45):
        r.now += 10 * S
        r.step(tracks=(2,))
        r.step(tracks=(1,))
    assert lock_of(r) == LOCK and r.state.mid == mid
    no_redispatch(r)
    off = r.bridge.controller.db.execute(
        "SELECT count(*) FROM dispatch_log WHERE kind='off'").fetchone()
    assert off == (1,)


def test_lock_survives_a_restart_of_c_and_needs_the_operator_on_site(make):
    r = make(file=True)
    mid = to_return(r)
    reject(r)
    quiet(r, 'silent', steps=3)
    r.restart()
    for _ in range(10):
        r.step(tracks=(2,))
        # After a restart C no longer knows A's own stamp of the rejection, so a
        # stop report is not accepted (MissionBridge._skewed fails closed).
        r.reply('stopped')
    assert lock_of(r) == LOCK and r.state.mid == mid
    assert r.kinds() == ['move', 'move']   # the restarted bridge sent nothing, no cancel
    assert r.bridge.recover(r.now, r.mono) == (False, 'refused: stop_evidence')
    ok, message = r.bridge.close_on_site(False, r.now, r.mono)
    assert not ok and 'stop_evidence' in message
    assert lock_of(r) == LOCK
    ok, message = r.bridge.close_on_site(True, r.now, r.mono)
    assert ok, message
    assert (r.state.phase, r.state.recovering) == ('cancelled', False)
    for _ in range(20):
        r.step(tracks=(2,))
    assert r.kinds() == ['move', 'move']


def test_recover_right_after_the_rejection_needs_a_stop_newer_than_it(make):
    """The stop at the handover point is still fresh, but it is older than the rejection."""
    r = make()
    mid = to_return(r)
    reject(r)
    stop = r.state.stop_ns
    assert 0 < stop < r.state.result_ns and r.now - stop < 500 * MS
    assert r.bridge.recover(r.now, r.mono) == (False, 'refused: stop_evidence')
    assert r.state.stop_ns == stop   # the recorded evidence itself is kept as it was
    no_redispatch(r)
    r.reply('stopped')               # the first stop after the rejection is what counts
    ok, message = r.bridge.recover(r.now, r.mono)
    assert ok and message == f'recovered: mission {mid} closed as cancelled'
    assert r.kinds() == ['move', 'move']


# --------------------------------------------------------------------------- ROS
# The actual MissionNode (env=gazebo: Nav2 action client, RobotStatus, /odom stop
# judgement) against fakes in the same process, on a leased localhost-only ROS domain.
# Fake values (poses, speeds, battery, IDs): C 임의, 다른 파트 미합의.
BASE_X = dict(GAZEBO)['point_base'][0]
FRESHNESS_SEC = 2.0   # status_timeout_sec default: how long C keeps a stop as evidence


class FakeRobot:
    """Fake A (Nav2 server, RobotStatus, odometry), fake B and the operator's calls."""

    def __init__(self, rclpy, node):
        from action_msgs.msg import GoalStatus  # noqa: F401 - proves the action stack
        from nav2_msgs.action import NavigateToPose
        from nav_msgs.msg import Odometry
        from project_robot_interfaces.msg import (RobotStatus, TargetObservation,
                                                  TargetObservationArray)
        from rclpy.action import ActionServer, CancelResponse, GoalResponse
        from rclpy.clock import Clock, ClockType
        from rclpy.executors import SingleThreadedExecutor
        from robot_mission.mission_node import STATE_TOPIC
        from robot_mission.observation_reader import OBSERVATION_QOS
        from std_msgs.msg import String
        from std_srvs.srv import SetBool, Trigger
        self.node, self.Trigger, self.SetBool = node, Trigger, SetBool
        self.types = (RobotStatus, Odometry, TargetObservation, TargetObservationArray,
                      NavigateToPose)
        self.probe = rclpy.create_node('p2_fake_a_b')
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(node)
        self.executor.add_node(self.probe)
        self.goals, self.cancels, self.states = [], 0, []
        self.reject_base, self.after_reject = True, None
        self.speed, self.tracks, self.frames = 0.0, [1], 0

        def on_goal(request):
            point = 'base' if abs(request.pose.pose.position.x - BASE_X) < 1e-6 else 'handover'
            if point == 'base' and self.reject_base:
                self.goals.append((point, 'rejected'))
                self.speed = self.after_reject   # before C can see any stop of this goal
                return GoalResponse.REJECT
            self.goals.append((point, 'accepted'))
            return GoalResponse.ACCEPT

        def on_cancel(handle):
            self.cancels += 1
            return CancelResponse.ACCEPT

        def execute(handle):
            handle.succeed()
            return NavigateToPose.Result()

        self.server = ActionServer(self.probe, NavigateToPose, '/navigate_to_pose',
                                   execute_callback=execute, goal_callback=on_goal,
                                   cancel_callback=on_cancel)
        self.status_pub = self.probe.create_publisher(RobotStatus, '/robot/status', 10)
        self.odom_pub = self.probe.create_publisher(Odometry, '/odom', 10)
        self.b_pub = self.probe.create_publisher(
            TargetObservationArray, '/perception/observations', OBSERVATION_QOS)
        self.probe.create_subscription(
            String, STATE_TOPIC, lambda m: self.states.append(json.loads(m.data)), 50)
        self.clients = {
            name: self.probe.create_client(
                SetBool if name == 'close_on_site' else Trigger, '/mission_demo/' + name)
            for name in ('approve', 'recover', 'receive', 'resume', 'return_unreceived',
                         'auto_on', 'close_on_site')}
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.probe.create_timer(0.1, self._status, clock=steady)
        self.probe.create_timer(0.05, self._odom, clock=steady)
        self.probe.create_timer(0.1, self._frame, clock=steady)

    def _stamp(self):
        return self.probe.get_clock().now().to_msg()

    def _status(self):
        msg = self.types[0]()
        msg.header.stamp, msg.header.frame_id = self._stamp(), 'map'
        msg.session, msg.pose_valid, msg.battery_percent = 'a-p2', True, 90.0
        self.status_pub.publish(msg)

    def _odom(self):
        if self.speed is None:
            return   # silent odometry: C cannot judge a stop
        msg = self.types[1]()
        msg.header.stamp = self._stamp()
        msg.twist.twist.linear.x = float(self.speed)
        self.odom_pub.publish(msg)

    def _frame(self):
        now = self.probe.get_clock().now().nanoseconds
        self.frames += 1
        msg = self.types[3]()
        msg.header.frame_id = 'map'
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(now, 10**9)
        msg.camera_id, msg.session_id, msg.source_status = 'cam0', 's1', 1
        for track in self.tracks:
            ob = self.types[2]()
            ob.observation_id, ob.track_id, ob.track_state = f'b-{track}-{self.frames}', track, 1
            ob.helmet.state, ob.helmet.confidence, ob.helmet.confirmed_state = 2, 0.9, 2
            for item in (ob.vest, ob.gloves):
                item.reason = 'not_in_scope'
            ob.last_seen.sec, ob.last_seen.nanosec = divmod(now, 10**9)
            ob.valid_until.sec, ob.valid_until.nanosec = divmod(now + 10**9, 10**9)
            ob.position_valid = True
            ob.position.x, ob.position.y = 2.5, -2.5
            msg.observations.append(ob)
        self.b_pub.publish(msg)

    def spin(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.02)

    def until(self, check, sec=15.0):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            if check():
                return True
            self.executor.spin_once(timeout_sec=0.02)
        return bool(check())

    def call(self, name, data=None):
        """Call an operator service of the node over ROS; return (success, message)."""
        client = self.clients[name]
        assert self.until(client.service_is_ready), name
        request = self.SetBool.Request(data=data) if name == 'close_on_site' \
            else self.Trigger.Request()
        future = client.call_async(request)
        assert self.until(future.done), name
        return future.result().success, future.result().message

    @property
    def m(self):
        return self.node.bridge.controller.state

    def lock(self):
        m = self.m
        return m and (m.phase, m.recovering, m.reason, m.result)

    def seen(self):
        """The newest mission_state the node published, as a console would read it."""
        s = self.states[-1]
        return {k: s.get(k) for k in ('phase', 'recovering', 'reason', 'a_result', 'open',
                                      'auto_on', 'stop_source', 'env')}

    def close(self):
        self.server.destroy()
        self.probe.destroy_node()


@pytest.fixture
def robot(tmp_path, monkeypatch):
    rclpy = pytest.importorskip('rclpy')
    pytest.importorskip('nav2_msgs.action')
    if not hasattr(pytest.importorskip('project_robot_interfaces.msg'), 'RobotStatus'):
        pytest.skip('RobotStatus not built')
    from robot_mission import mission_node
    from test_auto_node import lease_domain
    domain, lease = lease_domain()
    # This machine only: nothing here can reach a robot, Gazebo or another session.
    monkeypatch.setenv('ROS_DOMAIN_ID', str(domain))
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    for name in ('ROS_STATIC_PEERS', 'ROS_LOCALHOST_ONLY', 'P2_GAZEBO'):
        monkeypatch.delenv(name, raising=False)
    args = ['--ros-args']
    for name, value in GAZEBO + [('db_path', str(tmp_path / 'ros.db'))]:
        text = json.dumps(value) if isinstance(value, list) else str(value).lower() \
            if isinstance(value, bool) else str(value)
        args += ['-p', f'{name}:={text}']
    rclpy.try_shutdown()
    rclpy.init(args=args)
    node = fake = None
    try:
        node = mission_node.MissionNode()
        assert node.env == 'gazebo' and node.link is not None
        assert node.bridge.controller.return_timeout_ns is None   # P2 deadline off here
        fake = FakeRobot(rclpy, node)
        yield fake
    finally:
        if fake is not None:
            fake.close()
        if node is not None:
            node.bridge.close()
            node.destroy_node()
        rclpy.try_shutdown()
        lease.close()


def ros_to_rejected_return(robot, after_reject, auto=False):
    """Deliver over ROS, record the receipt, and have fake A reject the return goal."""
    robot.after_reject = after_reject
    if auto:
        robot.tracks = []
        assert robot.until(lambda: robot.states and robot.states[-1].get('a_ready')
                           and robot.node.bridge.frame is not None), robot.states[-1:]
        assert robot.call('auto_on') == (True, 'auto mode on')
        robot.tracks = [1]
    else:
        assert robot.until(lambda: robot.call('approve')[0]), robot.states[-1:]
    assert robot.until(lambda: robot.m is not None and robot.m.phase == 'receipt'), \
        (robot.lock(), robot.goals)
    assert robot.m.mode == ('auto' if auto else 'operator')
    assert robot.goals == [('handover', 'accepted')]
    assert robot.until(lambda: robot.call('receive')[0])
    assert robot.until(lambda: robot.lock() == LOCK + ('rejected',)), \
        (robot.lock(), robot.goals)
    assert robot.goals == [('handover', 'accepted'), ('base', 'rejected')]


def ros_no_redispatch(robot):
    assert robot.call('approve') == (False, 'active_mission')
    ok, message = robot.call('auto_on')
    assert not ok and 'recovery_lock' in message, message
    for name in ('resume', 'receive', 'return_unreceived'):
        ok, message = robot.call(name)
        assert not ok and message.startswith('refused: '), (name, message)
    assert robot.lock() == LOCK + ('rejected',)
    assert robot.goals == [('handover', 'accepted'), ('base', 'rejected')]
    assert robot.cancels == 0 and not robot.node.handles
    assert robot.seen() == {
        'phase': 'failed', 'recovering': True, 'reason': 'return_failed',
        'a_result': 'rejected', 'open': True, 'auto_on': False,
        'stop_source': 'c_odom_judgement', 'env': 'gazebo'}


@pytest.mark.parametrize('odom,auto', [('silent', False), ('moving', False),
                                       ('silent', True)])
def test_ros_rejected_return_without_stop_keeps_the_lock(robot, odom, auto):
    ros_to_rejected_return(robot, None if odom == 'silent' else 0.3, auto)
    mid, rejected_ns = robot.m.mid, robot.m.result_ns
    # At once: the stop at the handover point is younger than status_timeout_sec, but
    # older than the rejection, so it is no evidence for this goal.
    assert 0 < robot.m.stop_ns < rejected_ns
    assert robot.call('recover') == (False, 'refused: stop_evidence')
    assert robot.node.now() - robot.m.stop_ns < FRESHNESS_SEC * 10**9
    robot.tracks = [2]   # another unworn worker is in view from now on
    robot.spin(FRESHNESS_SEC + 0.5)
    assert robot.m.stop_ns < rejected_ns   # only the stop at the handover point
    assert robot.call('recover') == (False, 'refused: stop_evidence')
    ros_no_redispatch(robot)
    if auto:
        assert robot.states[-1]['auto_off_reasons'] == ['recovery_lock']
    if odom == 'moving':
        # The operator's word does not replace C's own fresh odometry.
        ok, message = robot.call('close_on_site', True)
        assert not ok and 'robot_moving' in message, message
        assert robot.lock() == LOCK + ('rejected',)
    # The robot stands still again: C judges the stop from /odom, the lock stays.
    robot.speed = 0.0
    assert robot.until(lambda: robot.m.stop_ns > rejected_ns), robot.lock()
    robot.spin(0.5)
    ros_no_redispatch(robot)
    ok, message = robot.call('recover')
    assert ok and message == f'recovered: mission {mid} closed as cancelled'
    robot.spin(1.5)      # the worker is still there: nothing starts without the operator
    assert (robot.m.mid, robot.m.phase, robot.m.recovering) == (mid, 'cancelled', False)
    assert robot.goals == [('handover', 'accepted'), ('base', 'rejected')]
    assert robot.states[-1]['auto_on'] is False and robot.cancels == 0
