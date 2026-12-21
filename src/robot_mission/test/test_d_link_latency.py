"""
D TCP link latency: server wake-ups both ways, shared state per tick, Perf, node glue.

No protocol change: only when and how often C works. Benchmark: test/C/TCP성능.md.
"""

import json
import socket
import time

import pytest

from robot_mission import d_link
from robot_mission.d_link import Perf, Protocol, Server

from test_d_link import Client, Glue, request

MS = 1_000_000


@pytest.fixture
def server():
    proto = Protocol(env='mock', run_id='s')
    s = Server('127.0.0.1', 0, encode=Protocol.encode, error=proto.error)
    s.proto = proto
    yield s
    s.close()


def _wait(pred, sec=2.0):
    end = time.monotonic() + sec
    while time.monotonic() < end:
        if pred():
            return True
        time.sleep(0.002)
    return False


def _lines(s):
    return [e for e in list(s.inbox) if e[0] == 'line']


def test_wake_is_called_once_per_burst_until_woken(server):
    calls = []
    server.wake = lambda: calls.append(time.monotonic_ns())
    c = Client(server.address)
    assert _wait(lambda: calls)                       # 'connected' (and its log) wake
    assert len(calls) == 1
    c.send(b'{"v":1,"type":"ping"}\n' * 3)
    assert _wait(lambda: len(_lines(server)) == 3)
    assert len(calls) == 1                            # not acknowledged yet: coalesced
    server.woken()
    server.inbox.clear()
    c.send(b'{"v":1,"type":"ping"}\n')
    assert _wait(lambda: len(calls) == 2)
    c.close()


def test_line_events_carry_the_receive_time(server):
    c = Client(server.address)
    before = time.monotonic_ns()
    c.send(b'{"v":1,"type":"ping"}\n')
    assert _wait(lambda: _lines(server))
    kind, cid, raw, rx = _lines(server)[0]
    assert raw == b'{"v":1,"type":"ping"}' and before <= rx <= time.monotonic_ns()
    c.close()


def test_a_failing_wake_never_stops_the_server(server):
    def boom():
        raise RuntimeError('executor gone')
    server.wake = boom
    c = Client(server.address)
    c.send(b'{"v":1,"type":"ping"}\n')
    assert _wait(lambda: _lines(server)) and server.alive
    assert server.errors >= 1
    c.close()


def test_reply_leaves_at_once_not_after_the_poll_wait(server, monkeypatch):
    """With the poll wait made 5 s, only the outbound wake-up can deliver in time."""
    monkeypatch.setattr(Server, 'POLL_SEC', 5.0)
    c = Client(server.address)
    assert _wait(lambda: any(e[0] == 'connected' for e in server.inbox))
    cid = next(e[1] for e in server.inbox if e[0] == 'connected')
    time.sleep(0.05)                                  # the thread sits in select
    t0 = time.monotonic()
    server.send(cid, server.proto.hello())
    assert c.read(timeout=2.0)['type'] == 'hello'
    assert time.monotonic() - t0 < 1.0
    c.close()


def test_request_line_wakes_at_once_too(server, monkeypatch):
    monkeypatch.setattr(Server, 'POLL_SEC', 5.0)
    woke = []
    server.wake = lambda: woke.append(time.monotonic())
    c = Client(server.address)
    assert _wait(lambda: woke)
    server.woken()
    time.sleep(0.05)
    t0 = time.monotonic()
    c.send(b'{"v":1,"type":"ping"}\n')
    assert _wait(lambda: len(woke) == 2, 1.0) and woke[-1] - t0 < 1.0
    c.close()


def test_close_releases_the_wake_sockets_and_send_after_is_harmless(server):
    server.close()
    assert server._wake_r.fileno() == -1 and server._wake_w.fileno() == -1
    server._kicked = False
    server.send(1, {'type': 'x'})                     # no exception


def test_perf_keeps_maxima_and_resets_on_take():
    p = Perf()
    assert p.take() == dict.fromkeys(Perf.NAMES)
    p.sample('tcp_queue_ms', 3 * MS)
    p.sample('tcp_queue_ms', 1 * MS)
    p.sample('tick_ms', 1_234_567)
    out = p.take()
    assert out['tcp_queue_ms'] == 3.0 and out['tick_ms'] == 1.235
    assert out['tick_gap_ms'] is None and out['tcp_process_ms'] is None
    assert p.take()['tcp_queue_ms'] is None


def test_console_drain_records_queue_and_process_time():
    g = Glue()
    try:
        g.console.perf = Perf()
        g.r.step()
        inbox = __import__('collections').deque(
            [('line', 1, request('p1', 'auto_off'), time.monotonic_ns() - 7 * MS),
             ('line', 1, request('p2', 'auto_off'))])         # old 3-tuple still works
        assert g.console.drain(inbox, g.r.now, g.r.mono) == 2
        out = g.console.perf.take()
        assert out['tcp_queue_ms'] >= 7.0 and out['tcp_process_ms'] > 0
        assert len(g.of('c_reply')) == 2
    finally:
        g.r.bridge.close()


def test_step_with_the_owner_state_reads_no_second_snapshot():
    g = Glue()
    try:
        calls = []
        real = g.console.snapshot

        def counting(now, mono):
            calls.append(1)
            return real(now, mono)
        g.console.snapshot = counting
        g.r.step()
        data = real(g.r.now, g.r.mono)
        g.console.step(g.r.now, g.r.mono, state=(data, d_link.change_key(data)))
        assert calls == []
        g.console.step(g.r.now, g.r.mono)                 # without it: reads itself
        assert calls == [1]
    finally:
        g.r.bridge.close()


def test_shared_state_gives_d_the_same_messages():
    """D's state and holds are the same whether Console reads or is given the state."""
    a, b = Glue(), Glue()
    try:
        for g in (a, b):
            g.r.step()
            assert g.send(request('x1', 'approve'))[0]['accepted']
            g.r.reply('accepted')
        a.console.publish_state(a.r.now, a.r.mono, force=True)
        data = b.console.snapshot(b.r.now, b.r.mono)
        b.console.publish_state(b.r.now, b.r.mono, force=True,
                                state=(data, d_link.change_key(data)))

        def strip(g):
            return [json.loads(json.dumps(
                {k: v for k, v in m.items() if not k.endswith('_ms')}).replace(g.mid, 'M'))
                for m in g.out[-2:]]
        assert strip(a) == strip(b)
    finally:
        a.r.bridge.close()
        b.r.bridge.close()


# --------------------------------------------------------------- node (needs ROS)

@pytest.fixture
def tcp_node():
    rclpy = pytest.importorskip('rclpy')
    pytest.importorskip('project_robot_interfaces.msg')
    from robot_mission import mission_node
    rclpy.try_shutdown()
    rclpy.init(args=['--ros-args', '-p', 'd_tcp_enable:=true', '-p', 'd_tcp_port:=0'])
    node = mission_node.MissionNode()
    yield node, rclpy
    node.close_d_link()
    node.bridge.close()
    node.destroy_node()
    rclpy.try_shutdown()


def test_node_performance_topic_is_relative_and_published_only_when_subscribed(tcp_node):
    node, rclpy = tcp_node
    from std_msgs.msg import String
    pubs = {p.topic_name: p for p in node.publishers}
    assert '/mission/performance' in pubs
    assert pubs['/mission/performance'].msg_type is String
    sent = []
    node.perf_pub.publish = sent.append
    node.on_timer()
    node.on_timer()
    node.publish_perf()                               # nobody subscribes: nothing
    assert sent == [] and node.perf.take()['tick_ms'] is None   # but the period reset
    node.perf_pub.get_subscription_count = lambda: 1
    node.on_timer()
    time.sleep(0.01)
    node.on_timer()
    node.publish_perf()
    data = json.loads(sent[0].data)
    assert set(data) == set(d_link.Perf.NAMES)
    assert data['tick_ms'] > 0 and data['tick_gap_ms'] >= 10.0
    assert data['tcp_queue_ms'] is None and data['tcp_process_ms'] is None


def _requests(node, n):
    c = socket.create_connection(node.d_server.address, timeout=2)
    assert _wait(lambda: any(e[0] == 'connected' for e in node.d_server.inbox))
    lines = b''.join(request(f'b{i}', 'auto_off') + b'\n' for i in range(n))
    c.sendall(lines)
    assert _wait(lambda: len(_lines(node.d_server)) == n)
    return c


def test_node_wake_handles_lines_within_the_tick_budget(tcp_node):
    node, _ = tcp_node
    c = _requests(node, 7)
    node.on_d_wake()                                  # the guard condition callback
    assert node._d_budget == 0 and len(_lines(node.d_server)) == 2
    node.on_d_wake()                                  # budget used up: waits for a tick
    assert len(_lines(node.d_server)) == 2
    node.on_timer()                                   # new tick, new budget
    assert _lines(node.d_server) == [] and node._d_budget == d_link.REQUESTS_PER_TICK - 2
    out = node.perf.take()
    assert out['tcp_queue_ms'] is not None and out['tcp_process_ms'] is not None
    c.close()


def test_node_guard_condition_runs_a_request_without_the_timer(tcp_node):
    node, rclpy = tcp_node
    from rclpy.executors import SingleThreadedExecutor
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    for timer in node.timers:                         # no 0.1 s tick: only the wake-up
        timer.cancel()
    c = socket.create_connection(node.d_server.address, timeout=2)
    c.settimeout(2)
    end = time.monotonic() + 2
    while time.monotonic() < end and not node.console.cid:
        executor.spin_once(timeout_sec=0.01)
    c.sendall(request('g1', 'auto_off') + b'\n')
    buf, t0 = b'', time.monotonic()
    while b'"c_reply"' not in buf and time.monotonic() - t0 < 2:
        executor.spin_once(timeout_sec=0.005)
        try:
            c.setblocking(False)
            buf += c.recv(65536)
        except BlockingIOError:
            pass
    assert b'"c_reply"' in buf
    executor.remove_node(node)
    c.close()


def test_node_close_detaches_the_wake(tcp_node):
    node, _ = tcp_node
    server = node.d_server
    assert server.wake is not None
    node.close_d_link()
    assert server.wake is None and node.d_server is None
    node.on_d_wake()                                  # a late trigger does nothing
