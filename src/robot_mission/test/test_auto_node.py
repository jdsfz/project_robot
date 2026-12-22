"""
Auto mode (T-C-16, T-C-17) with real processes: mission node, mock A and a fake B.

Simulation only. The limits are short test values, not agreed with any part (OPEN-08).
"""

from contextlib import contextmanager
import json
import random
import signal
import socket
import sqlite3
import subprocess
import sys
import time

import pytest
from test_d_link import DClient, DEMO_CLOCK

# Leased by one run at a time. None of these is a fixed domain of another test, tool or
# recorded run here (5 and 12 are); test/C/mission_smoke.py takes its own from 20 to 101.
DOMAINS = tuple(d for d in range(3, 20) if d not in (5, 12))
REDISPATCH_SEC, COOLDOWN_SEC = 600, 2
# The clock comes from fake B, so that A can be killed and started again.
_FAKE_B = """
import json, sys
import rclpy
from project_robot_interfaces.msg import TargetObservation, TargetObservationArray
from rclpy.clock import Clock, ClockType
from robot_mission.mock_a import DemoClock
from rosgraph_msgs.msg import Clock as ClockMsg
from std_msgs.msg import String
rclpy.init(args=sys.argv)
node = rclpy.create_node('fake_b')
clock = DemoClock()
ctl = {'tracks': [], 'confirmed': 2, 'valid': True, 'status': 1, 'n': 0}
clock_pub = node.create_publisher(ClockMsg, '/mission_demo/clock', 10)
pub = node.create_publisher(TargetObservationArray, '/perception/observations', 10)


def on_clock():
    msg = ClockMsg()
    msg.clock.sec, msg.clock.nanosec = divmod(clock.now_ns(), 10**9)
    clock_pub.publish(msg)


def on_frame():
    now = clock.now_ns()
    ctl['n'] += 1
    msg = TargetObservationArray()
    msg.header.frame_id = 'map'
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(now, 10**9)
    msg.camera_id, msg.session_id, msg.source_status = 'cam0', 's1', ctl['status']
    for track in ctl['tracks'] if ctl['status'] == 1 else []:
        ob = TargetObservation()
        ob.observation_id, ob.track_id, ob.track_state = f"b-{track}-{ctl['n']}", track, 1
        ob.helmet.state, ob.helmet.confidence = 2, 0.9
        ob.helmet.confirmed_state = ctl['confirmed']
        for item in (ob.vest, ob.gloves):
            item.reason = 'not_in_scope'
        ob.last_seen.sec, ob.last_seen.nanosec = divmod(now, 10**9)
        ob.valid_until.sec, ob.valid_until.nanosec = divmod(now + 10**9, 10**9)
        ob.position_valid = ctl['valid']
        ob.position.x, ob.position.y = 2.5, -2.5
        msg.observations.append(ob)
    pub.publish(msg)


node.create_subscription(String, '/fake_b/ctl', lambda m: ctl.update(json.loads(m.data)), 10)
steady = Clock(clock_type=ClockType.STEADY_TIME)
node.create_timer(0.01, on_clock, clock=steady)
node.create_timer(0.1, on_frame, clock=steady)
rclpy.spin(node)
"""
NOBODY = {'tracks': [], 'confirmed': 2, 'valid': True, 'status': 1}


def _domain_in_use(domain):
    """Whether some DDS participant of this machine holds the domain's first own port."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        try:
            probe.bind(('', 7400 + 250 * domain + 10))
        except OSError:
            return True
    return False


def lease_domain():
    """
    Return (domain, lease): a ROS domain no other run has until lease is closed.

    The lease is an abstract unix socket: machine-wide like the domain itself, whatever
    TMPDIR a session uses, and released by the kernel even if this process is killed.
    """
    for domain in random.sample(DOMAINS, len(DOMAINS)):
        lease = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        try:
            lease.bind(f'\0project_robot_test_domain_{domain}')
        except OSError:
            lease.close()
            continue
        if not _domain_in_use(domain):
            return domain, lease
        lease.close()
    raise RuntimeError(f'no free ROS domain in {DOMAINS}')


class Stack:
    """Fake B and mock A running; nodes are started one at a time with node()."""

    def __init__(self, tmp_path):
        import os
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import String
        from std_srvs.srv import Trigger
        self.domain, self.lease = lease_domain()
        self.env = dict(os.environ, ROS_DOMAIN_ID=str(self.domain),
                        ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', PYTHONUNBUFFERED='1')
        self.tmp, self.count, self.procs, self.moves = tmp_path, 0, [], []
        self.log = open(tmp_path / 'stack.log', 'w')
        self.String, self.Trigger, self.rclpy = String, Trigger, rclpy
        self.ctx = Context()
        rclpy.init(context=self.ctx, domain_id=self.domain)
        self.probe = rclpy.create_node('auto_probe', context=self.ctx)
        self.executor = SingleThreadedExecutor(context=self.ctx)
        self.executor.add_node(self.probe)
        self.ctl = self.probe.create_publisher(String, '/fake_b/ctl', 10)
        self.probe.create_subscription(String, '/mission_demo/command', self._command, 50)
        self.b = self.run(_FAKE_B)
        self.start_a()
        end = time.monotonic() + 20
        while self.ctl.get_subscription_count() < 1:
            assert time.monotonic() < end
            self.spin(0.1)
        self.spin(0.5)   # fake B's side of the match may come a little later

    def _command(self, msg):
        data = json.loads(msg.data)
        if data['kind'] == 'move':
            self.moves.append(data['goal'])

    def run(self, code, *args):
        proc = subprocess.Popen([sys.executable, '-c', code, '--ros-args', *args,
                                 *DEMO_CLOCK], env=self.env, stdout=self.log,
                                stderr=subprocess.STDOUT)
        self.procs.append(proc)
        return proc

    def start_a(self):
        self.a = self.run('from robot_mission.mock_a import main; main()',
                          '-p', 'travel_sec:=0.5')

    def stop(self, proc):
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
        self.procs.remove(proc)

    def spin(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.02)

    def see(self, **changes):
        """Tell fake B what to report; leave time for a few frames."""
        self.ctl.publish(self.String(data=json.dumps(NOBODY | changes)))
        self.spin(0.4)

    def call(self, name):
        client = self.probe.create_client(self.Trigger, f'/mission_demo/{name}')
        assert client.wait_for_service(timeout_sec=10)
        future = client.call_async(self.Trigger.Request())
        self.executor.spin_until_future_complete(future, timeout_sec=5)
        return future.result()

    @contextmanager
    def node(self, *params, db=None):
        """Run one mission node; yield a D client once the node sees A (B: switch_on)."""
        self.count += 1
        self.db = db or self.tmp / f'm{self.count}.db'
        with socket.socket() as probe:
            probe.bind(('127.0.0.1', 0))
            port = probe.getsockname()[1]
        args = []
        for name, value in (('db_path', self.db), ('d_tcp_enable', 'true'),
                            ('d_tcp_port', port),
                            ('sim_redispatch_ns', REDISPATCH_SEC * 10**9),
                            ('sim_auto_cooldown_ns', COOLDOWN_SEC * 10**9), *params):
            args += ['-p', f'{name}:={value}']
        self.moves.clear()
        proc = self.run('from robot_mission.mission_node import main; main()', *args)
        d = DClient(port)
        try:
            d.wait(lambda m: m['type'] == 'state' and m['a_ready'], 20)
            yield d
        finally:
            d.client.close()
            self.stop(proc)

    def watch(self, d, sec):
        """Let time pass; return the newest state D got."""
        end = time.monotonic() + sec
        while time.monotonic() < end:
            self.spin(0.02)
            try:
                d.wait(lambda m: True, 0.1)
            except AssertionError:
                pass
        return [m for m in d.seen if m['type'] == 'state'][-1]

    def rows(self, kind):
        with sqlite3.connect(self.db) as db:
            return [json.loads(x) for x, in db.execute(
                'SELECT data FROM dispatch_log WHERE kind=? ORDER BY seq', (kind,))]

    def close(self):
        for proc in reversed(list(self.procs)):
            self.stop(proc)
        self.executor.shutdown()
        self.probe.destroy_node()
        self.rclpy.try_shutdown(context=self.ctx)
        self.log.close()
        self.lease.close()


@pytest.fixture(scope='module')
def stack(tmp_path_factory):
    pytest.importorskip('rclpy')
    pytest.importorskip('project_robot_interfaces.msg')
    s = Stack(tmp_path_factory.mktemp('auto'))
    yield s
    s.close()


# Refusals that only mean the node's first B frames or A status have not arrived yet.
STARTUP_REASONS = {'source_lost', 'source', 'robot_state_lost'}


def switch_on(d, expect=()):
    """
    Switch auto mode on, retrying only while B's first frames are on their way.

    expect: refusal reasons the test itself caused (e.g. a missing map version). A reply
    is retried only while its reasons, less these, are startup reasons alone, so a
    node that also has not seen B yet answers ['source_lost', 'source', 'map_version']
    first and ['map_version'] once B is matched. Any other reply, or one after 10 s, is
    returned as it is for the test's strict assertion.
    """
    end = time.monotonic() + 10
    while True:
        reply = d.request('auto_on')
        rest = set(reply['reasons']) - set(expect)
        if reply['accepted'] or time.monotonic() > end or not rest or not (
                rest <= STARTUP_REASONS):
            return reply
        time.sleep(0.2)


def switch_on_ros(stack):
    """
    Switch auto mode on over the ROS test service; retry only startup refusals, 10 s.

    Stack.node waits for A only (D's state shows no B readiness), so with a fast node
    the first call can come before B's frames are matched. Any other refusal, or one
    after the deadline, is returned as it is.
    """
    end = time.monotonic() + 10
    while True:
        answer = stack.call('auto_on')
        reasons = (set(mission_bridge_reasons(answer.message))
                   if answer is not None and not answer.success else set())
        if (answer is None or answer.success or time.monotonic() > end
                or not reasons or not reasons <= STARTUP_REASONS):
            return answer
        stack.spin(0.2)


def mission_bridge_reasons(message):
    """Reason codes of a bridge answer such as 'refused: source_lost,source'."""
    from robot_mission.d_link import reasons_of
    return reasons_of(message)


def test_off_by_default_shows_a_hold_and_moves_nothing(stack):
    stack.see(tracks=[7])
    with stack.node() as d:
        state = stack.watch(d, 1.5)
        assert state['auto_mode'] is False and state['auto_off_reasons'] == ['default_off']
        hold, = [m for m in d.seen if m['type'] == 'holds'][-1]['items']
        assert hold['target_key'] == 'cam0/s1/7' and hold['reason'] == 'auto_off'
        assert stack.moves == [] and stack.rows('hold') == []


@pytest.mark.parametrize('param,reason', [
    (('sim_loaded', 'false'), 'load'), (('sim_sensors_ok', 'false'), 'sensors'),
    (('sim_battery', 0.1), 'battery_low'), (('sim_handover_point', "''"), 'handover_point')])
def test_missing_node_condition_moves_nothing(stack, param, reason):
    stack.see()
    with stack.node(param) as d:
        assert switch_on(d)['accepted']
        stack.see(tracks=[7])
        state = stack.watch(d, 1.5)
        assert state['auto_mode'] and state['auto_hold_reasons'] == [reason]
        assert stack.moves == [] and [h['reasons'] for h in stack.rows('hold')] == [[reason]]


@pytest.mark.parametrize('param', ['sim_map_version', 'sim_config_version'])
def test_missing_version_refuses_to_switch_on(stack, param):
    stack.see(tracks=[7])
    with stack.node((param, "''")) as d:
        assert switch_on(d, expect=[param[4:]])['reasons'] == [param[4:]]
        assert stack.watch(d, 1.0)['auto_mode'] is False and stack.moves == []


def test_conditions_from_b_then_one_move_then_limits(stack):
    stack.see()
    with stack.node() as d:
        answer = switch_on_ros(stack)                     # the ROS test service
        assert answer is not None and answer.success, answer and answer.message
        for seen, reason in (({'tracks': [7], 'confirmed': 0}, 'confirmed_state'),
                             ({'tracks': [7], 'valid': False}, 'no_valid_candidate'),
                             ({'tracks': [7, 8]}, 'ambiguous_target')):
            stack.see(**seen)
            assert stack.watch(d, 0.6)['auto_hold_reasons'] == [reason]
        stack.see()
        assert stack.moves == []
        stack.see(tracks=[7])
        state = d.wait(lambda m: m['type'] == 'state'
                       and m['state'] == 'WAITING_FOR_PICKUP', 10)
        stack.watch(d, 0.5)
        mid = state['mission_id']
        assert state['dispatch_mode'] == 'auto' and stack.moves == [f'{mid}/handover']
        assert d.request('pickup', mid)['accepted']
        d.wait(lambda m: m['type'] == 'state' and m['state'] == 'SUCCEEDED', 10)
        # The same target stays limited; the cooldown also holds a new track ID.
        assert stack.watch(d, 0.5)['auto_hold_reasons'] == ['redispatch_wait',
                                                            'cooldown_wait']
        assert stack.watch(d, COOLDOWN_SEC + 0.5)['auto_hold_reasons'] == ['redispatch_wait']
        assert stack.moves == [f'{mid}/handover', f'{mid}/base']
        assert len(stack.rows('hold')) <= 3
        stack.see(tracks=[8])
        state = d.wait(lambda m: m['type'] == 'state' and m['mission_id'] not in ('', mid), 5)
        assert state['target_key'] == 'cam0/s1/8'
        # Canceled on the same path as an approved mission; then the cooldown again.
        d.wait(lambda m: m['type'] == 'state' and m['state'] == 'WAITING_FOR_PICKUP', 10)
        for _ in range(2):
            assert d.request('cancel', state['mission_id'])['accepted']
        stack.see(tracks=[9])
        assert stack.watch(d, 0.3)['auto_hold_reasons'] == ['cooldown_wait']
        assert d.request('auto_off')['accepted']
        state = stack.watch(d, COOLDOWN_SEC + 0.5)
        assert state['auto_off_reasons'] == ['operator_off'] and len(stack.moves) == 3
        on, = stack.rows('on')
        assert on['settings']['redispatch_ns'] == REDISPATCH_SEC * 10**9
        assert on['config_version'] and on['robot_session'] and on['source'] == ['cam0', 's1']


def test_auto_stays_off_after_a_loss_or_a_restart(stack):
    stack.see()
    with stack.node() as d:
        assert switch_on(d)['accepted']
        first = d.n
        stack.see(status=2)                               # B STALE
        stack.see(tracks=[7])
        state = stack.watch(d, 1.0)
        assert not state['auto_mode'] and state['auto_off_reasons'] == ['source_lost']
        # The resent request gets its first answer and switches nothing on.
        d.n = first - 1
        assert d.request('auto_on')['accepted']
        d.n = first + 100
        assert stack.watch(d, 0.5)['auto_mode'] is False

        stack.see()
        assert switch_on(d)['accepted']
        stack.stop(stack.a)                               # A gone
        d.wait(lambda m: m['type'] == 'state' and m['auto_off_reasons']
               == ['robot_state_lost'], 5)
        stack.start_a()
        stack.see(tracks=[7])
        state = d.wait(lambda m: m['type'] == 'state' and m['a_ready'], 20)
        assert stack.watch(d, 1.0)['auto_mode'] is False and stack.moves == []

        stack.see()
        assert switch_on(d)['accepted']
        db = stack.db
    stack.see(tracks=[7])
    with stack.node(db=db) as d:                          # C restarted
        state = stack.watch(d, 1.5)
        assert not state['auto_mode'] and state['auto_off_reasons'] == ['restart']
        assert stack.moves == []
