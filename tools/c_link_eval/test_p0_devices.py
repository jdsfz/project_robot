"""p0_devices 시험. ROS 통신·Gazebo·Pi 없이 순수 로직과 가짜 노드 배선만 본다 (C 임의)."""

import json
from pathlib import Path
import sys
from types import SimpleNamespace as NS

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import p0_devices as p0  # noqa: E402,I100
from robot_mission import device_identity  # noqa: E402
from robot_mission.device_registry import decode  # noqa: E402

LOCAL = {'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST'}


class Bench:
    """가짜 구독과 시계로 응답기 셋과 조회기를 잇는다."""

    def __init__(self):
        self.t, self.live, self.subs = 0.0, True, []
        self.monitor = p0.SimMonitor(lambda: self.t)
        self.agents = {n: p0.SimAgent(n, p0.Counts(
            c['watch'], lambda topic, cb, n=n: self.open(n, topic, cb), self.subs.remove))
            for n, c in p0.ROLES.items()}

    def open(self, name, topic, callback):
        self.subs.append((name, topic, callback))
        return self.subs[-1]

    def send(self, topic, n=1):
        for _, _, callback in [s for s in self.subs if s[1] == topic]:
            for _ in range(n):
                callback(b'')

    def cycle(self, skip=()):
        request = self.monitor.poll()
        for name, agent in self.agents.items():
            report = agent.respond(request, self.t, self.live)
            if report is not None and name not in skip:
                assert self.monitor.accept(json.dumps(report))
        rows = self.monitor.snapshot()
        self.t += p0.PERIOD
        return rows


def states(rows):
    return {name: row['state'] for name, row in rows.items()}


def test_start_needs_gazebo_flag_and_localhost_only():
    assert p0.start_problems(True, LOCAL) == []
    assert p0.start_problems(False, LOCAL)
    for env in ({}, {'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SUBNET'},
                *(LOCAL | {name: 'x'} for name in p0.DDS_OVERRIDES)):
        assert p0.start_problems(True, env)


def test_main_refuses_before_touching_ros(monkeypatch, capsys):
    monkeypatch.setitem(sys.modules, 'rclpy', None)     # import 하면 ImportError
    monkeypatch.delenv('ROS_AUTOMATIC_DISCOVERY_RANGE', raising=False)
    assert p0.main(['--gazebo']) == 2 and p0.main([]) == 2
    assert '시작 거부' in capsys.readouterr().err


def test_sim_clock_must_move_forward():
    clock = p0.SimClock()
    assert not clock.live(0.0)
    clock.on_clock(100, 1.0)
    assert not clock.live(1.0)              # 한 번 온 것으로는 가는지 모른다
    clock.on_clock(200, 1.1)
    assert clock.live(1.1) and not clock.live(1.1 + p0.CLOCK_TIMEOUT)
    clock.on_clock(200, 5.0)
    assert not clock.live(5.0)              # 멈춘 시계
    clock.on_clock(50, 5.1)
    assert not clock.live(5.1)              # 되감김
    clock.on_clock(60, 5.2)
    assert clock.live(5.2)


def test_three_roles_online_with_role_specific_counts():
    bench = Bench()
    rows = bench.cycle()
    assert set(states(rows).values()) == {'ONLINE'} and list(rows) == [
        'robot-pi', 'sub-pi', 'cctv-pi']
    assert all(set(r['report']['rx'].values()) == {None} for r in rows.values())
    bench.send('/odom', 3)
    bench.send('/tf', 2)
    bench.send(p0.RAW_CCTV, 4)
    rx = {n: r['report']['rx'] for n, r in bench.cycle().items()}
    assert rx['sub-pi']['/odom'] == 3 and '/odom' not in rx['robot-pi']
    assert rx['robot-pi']['/tf'] == rx['sub-pi']['/tf'] == 2
    assert rx['cctv-pi'] == {p0.RAW_CCTV: 4}
    assert set(bench.cycle()['cctv-pi']['report']['rx'].values()) == {0}    # 구간마다 새로 센다


def test_rows_are_marked_simulated_and_measure_nothing():
    for name, row in Bench().cycle().items():
        assert row['simulated'] is True and row['watch'] == p0.ROLES[name]['watch']
        assert 'SIMULATED' in row['report']['hardware_model']
        assert row['report']['hostname'] == p0.SIM_HOST
        assert all(row['report'][k] is None for k in (
            'temperature_c', 'cpu_percent', 'memory_percent', 'uptime_sec'))
        assert '[가상]' in p0.line(name, row)


def test_ids_are_fake_unique_and_no_device_file_is_read(monkeypatch):
    def forbidden(*args, **kwargs):
        raise AssertionError('장치 파일이나 실제 장비 정보를 읽으면 안 된다')
    monkeypatch.setattr(device_identity, 'read_text', forbidden)
    monkeypatch.setattr(device_identity, 'Device', forbidden)
    monkeypatch.setattr(Path, 'read_text', forbidden)
    monkeypatch.setattr(Path, 'open', forbidden)
    monkeypatch.setattr('builtins.open', forbidden)
    rows = Bench().cycle()
    boards = [r['report']['board_id'] for r in rows.values()]
    assert len(set(boards)) == 3
    assert boards == [p0.fake_id('board', n) for n in p0.ROLES]


def test_stopped_simulation_goes_offline_and_recovers():
    bench = Bench()
    bench.cycle()
    bench.live = False
    for _ in range(4):
        rows = bench.cycle()
    assert set(states(rows).values()) == {'OFFLINE'}
    assert all(r['report'] is None for r in rows.values())
    bench.live = True
    rows = bench.cycle()
    assert set(states(rows).values()) == {'ONLINE'}
    assert set(rows['cctv-pi']['report']['rx'].values()) == {None}   # 새 관측 구간


def test_one_silent_role_does_not_hide_the_others():
    bench = Bench()
    bench.cycle()
    for _ in range(4):
        rows = bench.cycle(skip=('sub-pi',))
    assert states(rows) == {'robot-pi': 'ONLINE', 'sub-pi': 'OFFLINE', 'cctv-pi': 'ONLINE'}


def test_subscriptions_close_after_polls_stop():
    bench = Bench()
    bench.cycle()
    assert len(bench.subs) == sum(len(c['watch']) for c in p0.ROLES.values())
    for agent in bench.agents.values():
        agent.counts.expire(p0.TIMEOUT - 0.1)
    assert bench.subs
    for agent in bench.agents.values():
        agent.counts.expire(p0.TIMEOUT)
    assert not bench.subs


def test_agent_answers_a_valid_request_once():
    agent = Bench().agents['robot-pi']
    assert agent.respond('not-a-token', 0.0, True) is None
    assert agent.respond('a' * 32, 0.0, False) is None
    assert agent.respond('a' * 32, 0.0, True)
    assert agent.respond('a' * 32, 0.1, True) is None


def test_wire_format_against_the_existing_protocol():
    """robot-pi·sub-pi 보고는 기존 조회기도 받는다. raw CCTV 는 기존 SIGNALS 에 있을 때만 받는다."""
    bench = Bench()
    for name, agent in bench.agents.items():
        raw = json.dumps(agent.respond('b' * 32, 0.0, True))
        known = set(p0.ROLES[name]['watch']) <= device_identity.SIGNALS.keys()
        assert (decode(raw) is not None) is known
        assert known or name == 'cctv-pi'


@pytest.mark.parametrize('change', [
    {'hostname': 'robot-pi'}, {'rx': {p0.KNOWN_CCTV: 1}}, {'rx': None}, {'extra': 1},
    {'request': 'c' * 32}, {'device_id': 'other'}, {'rx': {p0.RAW_CCTV: -1}}])
def test_monitor_refuses_real_or_malformed_reports(change):
    bench = Bench()
    report = bench.agents['cctv-pi'].respond(bench.monitor.poll(), 0.0, True)
    assert not bench.monitor.accept(json.dumps(report | change))
    assert not any(bench.monitor.accept(x) for x in ('', '[]', 'x' * 3000))
    assert bench.monitor.accept(json.dumps(report))


def test_swapped_board_is_not_online():
    bench = Bench()
    report = bench.agents['cctv-pi'].respond(bench.monitor.poll(), 0.0, True)
    report['board_id'] = p0.ROLES['sub-pi']['board_id']
    assert bench.monitor.accept(json.dumps(report))
    assert bench.monitor.snapshot()['cctv-pi']['state'] == 'BOARD_MISMATCH'


class FakeNode:
    """rclpy Node 대신. 통신하지 않고 만든 것만 기억하며, 발행은 구독자에게 바로 넘긴다."""

    def __init__(self):
        self.subs, self.pubs, self.timers, self.queue = [], [], [], []

    def create_subscription(self, kind, topic, callback, qos, raw=False):
        self.subs.append((topic, callback, raw, kind))
        return self.subs[-1]

    def destroy_subscription(self, sub):
        self.subs.remove(sub)

    def create_publisher(self, kind, topic, qos):
        self.pubs.append(topic)
        return NS(publish=lambda msg: self.queue.append((topic, msg)))

    def create_timer(self, period, callback, clock=None):
        self.timers.append((period, callback))

    def get_logger(self):
        return NS(info=lambda text: None, warning=lambda text: None)

    def run(self):
        sent = []
        while self.queue:
            topic, msg = self.queue.pop(0)
            sent.append((topic, msg))
            for t, callback, _, _ in list(self.subs):
                if t == topic:
                    callback(msg)
        return sent


@pytest.mark.parametrize('monitor', [True, False])
def test_node_wiring_publishes_only_device_topics(monitor):
    pytest.importorskip('rclpy')
    for name in ('nav_msgs', 'tf2_msgs', 'sensor_msgs', 'action_msgs', 'rosgraph_msgs'):
        pytest.importorskip(name + '.msg')
    from std_msgs.msg import String
    now, node = [0.0], FakeNode()
    p0.configure(node, monitor, lambda: now[0])
    assert set(node.pubs) == ({p0.REPORT, p0.REQUEST, p0.STATUS} if monitor else {p0.REPORT})
    clock = next(cb for t, cb, _, _ in node.subs if t == '/clock')
    for sec in (1, 2):
        clock(NS(clock=NS(sec=sec, nanosec=0)))
    if not monitor:
        node.queue.append((p0.REQUEST, String(data='d' * 32)))
        assert [t for t, _ in node.run()].count(p0.REPORT) == 3
        return
    poll = next(cb for period, cb in node.timers if period == p0.PERIOD)
    poll()
    node.run()
    watched = [s for s in node.subs if s[2]]
    assert len(watched) == sum(len(c['watch']) for c in p0.ROLES.values())
    image = next(s for s in watched if s[0] == p0.RAW_CCTV)
    assert image[3].__name__ == 'Image'
    image[1](b'')
    now[0] = 1.0
    poll()
    rows = json.loads([m for t, m in node.run() if t == p0.STATUS][-1].data)
    assert set(states(rows).values()) == {'ONLINE'}
    assert rows['cctv-pi']['report']['rx'] == {p0.RAW_CCTV: 1}
