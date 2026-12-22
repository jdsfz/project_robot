"""
D disconnect policy (D reply #90): D lost for 10 s switches auto mode off, and it stays off.

What starts the 10 s and counts as connected is C provisional (robot_mission.d_outage).
"""

import json
import os
import sqlite3
import subprocess
import sys
import time

import pytest

from robot_mission import d_outage
from robot_mission.d_link import Protocol, Server
from robot_mission.d_outage import DOutage

from test_auto_node import COOLDOWN_SEC as COOLDOWN, lease_domain, Stack, switch_on, switch_on_ros
from test_d_link import Client, DClient, request

LIMIT = d_outage.LIMIT_NS


class Clock:
    now = 0

    def __call__(self):
        return self.now


@pytest.fixture
def out():
    clock = Clock()
    o = DOutage(clock=clock)
    o.at = lambda ns, call: (setattr(clock, 'now', ns), call())[1]
    o.offs = []
    o.save = lambda mono, ok=True: o.settle(mono, lambda: o.offs.append(mono) or ok)
    return o


# --------------------------------------------------------------- the time rule
def test_the_agreed_limit_is_ten_seconds():
    assert LIMIT == 10 * 10**9


def test_never_connected_never_blocks(out):
    assert not out.blocked(10**15) and out.save(10**15) is None and out.offs == []


def test_exactly_the_limit_expires_and_is_saved_once(out):
    out.at(0, out.up)
    assert not out.blocked(10 * LIMIT)                 # connected
    out.at(5, out.down)
    assert not out.blocked(5 + LIMIT - 1) and out.save(5 + LIMIT - 1) is None
    assert out.blocked(5 + LIMIT) and out.save(5 + LIMIT) is True
    assert out.save(6 + LIMIT) is None and out.offs == [5 + LIMIT]
    assert out.blocked(7 + LIMIT)                      # saved, but D is still gone
    out.at(8 + LIMIT, out.up)
    assert not out.blocked(8 + LIMIT) and out.save(8 + LIMIT) is None


@pytest.mark.parametrize('gap, owed', [(LIMIT - 1, False), (LIMIT, True)])
def test_a_reconnect_nobody_saw_in_between(out, gap, owed):
    """The executor was busy over the whole outage: a late reconnect must not hide it."""
    out.at(0, out.up)
    out.at(100, out.down)
    out.at(100 + gap, out.up)
    assert out.blocked(100 + gap) is owed
    assert out.save(100 + gap) is (True if owed else None)
    assert not out.blocked(101 + gap)


def test_short_outages_do_not_add_up(out):
    out.at(0, out.up)
    for i in range(5):
        out.at(i * 2 * LIMIT, out.down)
        out.at(i * 2 * LIMIT + LIMIT - 1, out.up)
    assert not out.blocked(100 * LIMIT) and out.save(100 * LIMIT) is None


def test_a_failed_save_blocks_until_it_works_even_after_a_reconnect(out):
    out.at(0, out.up)
    out.at(0, out.down)
    assert out.save(LIMIT, ok=False) is False
    out.at(LIMIT + 1, out.up)
    assert out.blocked(LIMIT + 1)
    assert out.save(LIMIT + 2) is True and not out.blocked(LIMIT + 2)


def test_a_second_outage_expiring_during_the_save_stays_owed(out):
    out.at(0, out.up)
    out.at(0, out.down)

    def slow():
        out.at(LIMIT + 1, out.up)
        out.at(LIMIT + 2, out.down)
        out.at(2 * LIMIT + 2, out.up)
        return True
    assert out.settle(LIMIT, slow) is True
    assert out.blocked(2 * LIMIT + 3) and out.save(2 * LIMIT + 3) is True
    assert not out.blocked(2 * LIMIT + 3)


# --------------------------------------------------------------- real sockets
@pytest.fixture
def link():
    made = []

    def make(**kw):
        calls, proto = [], Protocol(env='mock', run_id='s')
        s = Server('127.0.0.1', 0, encode=Protocol.encode, error=proto.error,
                   on_up=lambda: calls.append('up'), on_down=lambda: calls.append('down'),
                   **kw)
        made.append(s)
        return s, calls
    yield make
    for s in made:
        s.close()


def _until(pred, sec=3.0):
    end = time.monotonic() + sec
    while time.monotonic() < end:
        if pred():
            return True
        time.sleep(0.005)
    return False


def test_socket_close_and_busy_and_shutdown(link):
    s, calls = link()
    a = Client(s.address)
    assert _until(lambda: calls == ['up'])
    b = Client(s.address)
    assert b.read()['code'] == 'busy'
    b.close()
    a.close()
    assert _until(lambda: calls == ['up', 'down'])      # the busy one never counted
    c = Client(s.address)
    assert _until(lambda: calls == ['up', 'down', 'up'])
    s.close()
    assert calls == ['up', 'down', 'up']                # C's own shutdown is no outage
    c.close()


def test_a_silent_console_counts_from_the_idle_close(link):
    s, calls = link(idle_timeout=0.3)
    t0 = time.monotonic()
    c = Client(s.address)
    assert _until(lambda: calls == ['up', 'down']) and time.monotonic() - t0 >= 0.3
    c.close()


# ------------------------------------------------- node in process, short limit
@pytest.fixture
def node():
    rclpy = pytest.importorskip('rclpy')
    pytest.importorskip('project_robot_interfaces.msg')
    from robot_mission import mission_node
    rclpy.try_shutdown()
    rclpy.init(args=['--ros-args', '-p', 'd_tcp_enable:=true', '-p', 'd_tcp_port:=0'])
    n = mission_node.MissionNode()
    n.d_outage.limit_ns = 200_000_000
    yield n
    n.close_d_link()
    n.bridge.close()
    n.destroy_node()
    rclpy.try_shutdown()


def _force_on(node):
    """Auto mode on without B and A: only its record counts here."""
    node.bridge.controller._log('on', node.now(), {'operator': 'test'})
    assert node.bridge.controller.auto['on']


def _lose_d(node):
    c = Client(node.d_server.address)
    assert _until(lambda: node.d_server.connected)
    c.close()
    assert _until(lambda: not node.d_server.connected)


def _read(client, type_):
    while (msg := client.read())['type'] != type_:
        pass
    return msg


def test_node_shares_one_run_id(node):
    c = Client(node.d_server.address)
    assert _until(lambda: node.d_server.inbox)
    node.on_d_wake()
    assert _read(c, 'hello')['run_id'] == node.run_id == node.bridge.run_id
    c.close()


def test_node_late_reconnect_with_a_request_already_waiting(node):
    """No tick in the whole outage; closed, connected and auto_on wait in one queue."""
    _force_on(node)
    _lose_d(node)
    time.sleep(0.25)
    c = Client(node.d_server.address)
    c.send(request('late', 'auto_on') + b'\n')
    assert _until(lambda: any(e[0] == 'line' for e in list(node.d_server.inbox)))
    node.on_d_wake()
    state = _read(c, 'state')                            # already the first state says it
    assert not state['auto_mode'] and state['auto_off_reasons'] == ['d_disconnected']
    reply = _read(c, 'c_reply')
    # Judged after the off: refused for the missing B and A only, not as already_on.
    assert not reply['accepted']
    assert not {'already_on', 'd_disconnected'} & set(reply['reasons'])
    c.close()


def test_node_short_loss_keeps_auto_mode(node):
    node.d_outage.limit_ns = 60 * 10**9
    _force_on(node)
    _lose_d(node)
    node._apply_d_outage()
    assert node.bridge.controller.auto['on']


def test_node_ros_auto_on_is_refused_while_d_is_gone(node):
    from std_srvs.srv import Trigger
    _lose_d(node)
    time.sleep(0.25)
    answer = node.on_auto_on(Trigger.Request(), Trigger.Response())
    assert not answer.success and answer.message == 'refused: d_disconnected'
    # Auto mode was off before: its own reason stays.
    assert node.bridge.controller.auto['reasons'] == ['default_off']


def test_node_retries_a_failed_save_and_logs_it_once(node, monkeypatch):
    logs, real = [], node.bridge.d_disconnected
    monkeypatch.setattr(node, 'log', lambda level, text: logs.append((level, text)))
    monkeypatch.setattr(node.bridge, 'd_disconnected', lambda now, mono: (False, 'disk'))
    _force_on(node)
    _lose_d(node)
    time.sleep(0.25)
    for _ in range(3):
        node._apply_d_outage()
    assert [level for level, text in logs if 'D link: lost' in text] == ['error']
    c = Client(node.d_server.address)
    assert _until(lambda: node.d_server.connected)
    assert node.d_outage.blocked(time.monotonic_ns())     # reconnected, still not saved
    monkeypatch.setattr(node.bridge, 'd_disconnected', real)
    node._apply_d_outage()
    assert not node.d_outage.blocked(time.monotonic_ns())
    assert node.bridge.controller.auto['reasons'] == ['d_disconnected']
    c.close()


@pytest.mark.parametrize('before, by_bridge, level, words', [
    ('on', False, 'warn', 'auto mode switched off'),
    ('on', True, 'warn', 'auto mode switched off'),          # its step came first
    ('operator_off', False, 'info', 'already off reasons=operator_off'),
    ('default_off', False, 'info', 'already off reasons=default_off')])
def test_node_log_tells_a_switch_off_from_already_off(node, monkeypatch, before, by_bridge,
                                                      level, words):
    if before != 'default_off':
        _force_on(node)
    if before == 'operator_off':
        node.bridge.auto_off(node.now(), time.monotonic_ns())
    logs = []
    monkeypatch.setattr(node, 'log', lambda level, text: logs.append((level, text)))
    _lose_d(node)
    time.sleep(0.25)
    if by_bridge:
        node.bridge.d_disconnected(node.now(), time.monotonic_ns())
    node._apply_d_outage()
    (got, text), = [x for x in logs if 'lost for' in x[1]]
    assert got == level and words in text
    # A second outage changes nothing any more, also when the first one switched it off.
    _lose_d(node)
    time.sleep(0.25)
    logs.clear()
    node._apply_d_outage()
    (got, text), = [x for x in logs if 'lost for' in x[1]]
    assert got == 'info' and 'nothing changed' in text


@pytest.mark.parametrize('content', ['newer', 'garbage'])
def test_node_refuses_an_unusable_database_with_exit_code_2(tmp_path, content):
    """A reason instead of a traceback, and the file stays as it was."""
    pytest.importorskip('rclpy')
    pytest.importorskip('project_robot_interfaces.msg')
    path = tmp_path / 'm.db'
    if content == 'newer':
        with sqlite3.connect(path) as db:
            db.execute('PRAGMA user_version=99')
    else:
        path.write_bytes(b'not a database ' * 100)
    old = path.read_bytes()
    env = dict(os.environ, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    domain, lease = lease_domain()
    try:
        out = subprocess.run(
            [sys.executable, '-c', 'from robot_mission.mission_node import main; main()',
             '--ros-args', '-p', f'db_path:={path}'],
            env=env | {'ROS_DOMAIN_ID': str(domain)}, capture_output=True, text=True,
            timeout=30)
    finally:
        lease.close()
    text = out.stdout + out.stderr
    assert out.returncode == 2, text
    assert f'start refused: mission database db_path={path} cannot be used' in text
    assert 'Traceback' not in text
    assert ('schema version 99' if content == 'newer' else 'not a database') in text
    assert path.read_bytes() == old


def test_gazebo_node_refuses_a_newer_database_too(tmp_path):
    rclpy = pytest.importorskip('rclpy')
    pytest.importorskip('nav2_msgs.action')
    pytest.importorskip('project_robot_interfaces.msg')
    from rclpy.parameter import Parameter
    from robot_mission import mission_node
    from test_mission_node import GAZEBO
    path = tmp_path / 'm.db'
    with sqlite3.connect(path) as db:
        db.execute('PRAGMA user_version=99')
    rclpy.try_shutdown()
    args = []
    for p in [Parameter(name, value=value) for name, value in GAZEBO]:
        args += ['-p', f'{p.name}:={json.dumps(p.value)}']
    rclpy.init(args=['--ros-args', *args, '-p', 'use_sim_time:=true', '-p',
                     f'db_path:={path}'])
    try:
        with pytest.raises(mission_node.StartRefused, match='schema version 99'):
            mission_node.MissionNode()
    finally:
        rclpy.try_shutdown()


# --------------------------------------------- real processes, the real 10 s
@pytest.fixture(scope='module')
def stack(tmp_path_factory):
    pytest.importorskip('rclpy')
    pytest.importorskip('project_robot_interfaces.msg')
    s = Stack(tmp_path_factory.mktemp('d_disconnect'))
    yield s
    s.close()


def test_real_ten_seconds_with_an_open_auto_mission(stack):
    """Short loss tolerated; long loss: auto off, mission goes on, no new one, no return."""
    def state(d, **want):
        return d.wait(lambda m: m['type'] == 'state' and all(
            m[k] == v for k, v in want.items()), 10)

    stack.see()
    with stack.node() as d:
        port = d.client.sock.getpeername()[1]
        assert switch_on(d)['accepted']
        d.client.close()                                  # 3 s: tolerated
        stack.spin(3.0)
        d2 = DClient(port)
        assert state(d2)['auto_mode'] is True
        stack.see(tracks=[7])
        mid = state(d2, state='WAITING_FOR_PICKUP')['mission_id']
        assert stack.moves == [f'{mid}/handover']

        d2.client.close()
        lost, wall = time.monotonic(), time.time()
        stack.spin(8.0)
        assert stack.rows('off') == []                    # not before 10 s
        while not stack.rows('off') and time.monotonic() - lost < 15:
            stack.spin(0.05)
        took = time.monotonic() - lost
        print('off after', took, 's; wall clock', time.time() - wall, 's')
        assert [r['reasons'] for r in stack.rows('off')] == [['d_disconnected']]
        assert 9.9 <= took <= 11.0
        assert not switch_on_ros(stack).success
        # The open mission goes on without D: receipt over ROS, then the return.
        end = time.monotonic() + 5
        while not (answer := stack.call('receive')).success and time.monotonic() < end:
            stack.spin(0.2)
        assert answer.success, answer.message
        stack.spin(2.0)
        stack.see(tracks=[8])                             # a new target: nothing starts
        stack.spin(COOLDOWN + 0.5)
        assert stack.moves == [f'{mid}/handover', f'{mid}/base']

        d3 = DClient(port)
        d3.n = 100                                        # new request IDs, not resends
        back = state(d3)
        assert (back['auto_mode'], back['auto_off_reasons']) == (False, ['d_disconnected'])
        assert back['state'] == 'SUCCEEDED' and back['mission_id'] == mid
        assert not stack.watch(d3, 1.5)['auto_mode'] and len(stack.moves) == 2
        assert switch_on(d3)['accepted']                  # D's own decision
        new = d3.wait(lambda m: m['type'] == 'state' and m['mission_id'] not in ('', mid), 5)
        assert new['target_key'] == 'cam0/s1/8'
        d.client = d3.client
    assert json.dumps(stack.rows('off')).count('d_disconnected') == 1
