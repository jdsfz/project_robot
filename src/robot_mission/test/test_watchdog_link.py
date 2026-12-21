"""
C side of A's watchdog link (12-21, A reply fdbfb6ff: C-A3.3 #1, C-A8 #3, C-A9 #4).

- Heartbeat "<session> <seq>" at 5 Hz on /mission/heartbeat for A's mission_watchdog.
- /nav/stalled (Bool, transient local) true blocks readiness and goal sends.
- E-stop from RobotStatus.stop_reason == 2 or the direct /safety/stop_reason == 2,
  passed to MissionBridge.on_estop(active, now, mono) on every actual report from A
  (never from a timer); a fresh e-stop also refuses a new goal in ALink.command.
- The 12-21 Gazebo demo params file (B front layout, cancel-all only there).

Pure tests run without ROS; the node tests skip when rclpy or the interfaces are missing.
"""

from pathlib import Path
import time
from types import SimpleNamespace as NS

import pytest
import yaml

from robot_mission import a_link
from robot_mission.a_link import ALink, Heartbeat, NS_PER_SEC

MS = 1_000_000
POINTS = {'handover': [0.2, 2.9, 0.0], 'base': [-1.6, 2.9, 0.0]}
PKG = Path(__file__).resolve().parents[1]
CONFIG = PKG / 'config'


def status(stop_reason=0, session='a1'):
    return NS(session=session, battery_percent=80.0, pose_valid=True,
              stop_reason=stop_reason, charging=False,
              pose=NS(position=NS(x=0.0, y=0.0)), goal_id='', nav_state=0)


@pytest.fixture
def link():
    logs = []
    lk = ALink(POINTS, log=lambda level, text: logs.append((level, text)))
    lk.logs = logs
    return lk


def parse_beat(text):
    """A's parser (raspbot_bringup mission_watchdog.parse_beat), copied to stay ROS-free."""
    parts = text.split()
    if len(parts) != 2 or not parts[1].isdigit():
        return None
    return parts[0], int(parts[1])


# ---------------------------------------------------------------- heartbeat
def test_heartbeat_text_matches_a_parser_and_counts_up():
    beat = Heartbeat('3c8c8c82')
    texts = [beat.beat() for _ in range(3)]
    assert texts == ['3c8c8c82 0', '3c8c8c82 1', '3c8c8c82 2']
    assert [parse_beat(t) for t in texts] == [('3c8c8c82', i) for i in range(3)]


@pytest.mark.parametrize('session', ['', 'a b', None, 'a\tb'])
def test_heartbeat_session_must_be_one_token(session):
    with pytest.raises(ValueError):
        Heartbeat(session)


def test_heartbeat_period_is_5_hz_within_a_one_second_timeout():
    assert a_link.HEARTBEAT_PERIOD_SEC == 0.2
    assert a_link.HEARTBEAT_PERIOD_SEC * 4 < 1.0   # A timeout 1.0 s (C-A3.3 #4)


# ---------------------------------------------------------------- /nav/stalled
def test_stalled_blocks_readiness_and_goal_sends(link):
    link.on_status(status(), 0, 0)
    assert link.ready(True) is True
    assert link.on_stalled(True) is True
    assert link.ready(True) is False
    requests, events = link.command(
        {'kind': 'move', 'goal': 'm1/handover', 'session': 'a1', 'point': 'handover'},
        10, 10, server_ready=True)
    assert requests == [] and '"rejected"' in events[0]
    assert any('stalled' in text for _, text in link.logs)


def test_stalled_false_allows_sends_again(link):
    link.on_status(status(), 0, 0)
    link.on_stalled(True)
    assert link.on_stalled(False) is True
    assert link.on_stalled(False) is False   # no change, no log
    requests, _ = link.command(
        {'kind': 'move', 'goal': 'm2/handover', 'session': 'a1', 'point': 'handover'},
        10, 10, server_ready=True)
    assert isinstance(requests[0], a_link.Send)


def test_unknown_stalled_does_not_block(link):
    assert link.stalled is None and link.ready(True) is True
    assert link.ready(False) is False


# ---------------------------------------------------------------- e-stop
def test_estop_from_robot_status(link):
    link.on_status(status(0), 0, 0)
    assert link.estop_report(0) is False
    link.on_status(status(a_link.STOP_ESTOP), 100 * MS, 100 * MS)
    assert link.estop_report(100 * MS) is True
    assert link.estop_report(150 * MS) is True   # every report carries the state
    link.on_status(status(0), 300 * MS, 300 * MS)
    assert link.estop_report(300 * MS) is False
    changes = [t for _, t in link.logs if 'e-stop' in t]
    assert len(changes) == 2   # logged on change only


def test_estop_from_the_direct_topic_before_robot_status(link):
    link.on_status(status(0), 0, 0)
    link.on_stop_reason(a_link.STOP_ESTOP, 10 * MS)
    assert link.estop_report(10 * MS) is True
    assert link.readiness(10 * MS)['sensors_ok'] is False


def test_release_waits_for_every_fresh_source(link):
    link.on_stop_reason(a_link.STOP_ESTOP, 0)
    assert link.estop_report(0) is True
    link.on_status(status(a_link.STOP_ESTOP), 50 * MS, 50 * MS)
    link.on_stop_reason(0, 60 * MS)
    assert link.estop_report(60 * MS) is True    # the 5 Hz status still says 2
    link.on_status(status(0), 250 * MS, 250 * MS)
    assert link.estop_report(250 * MS) is False


def test_silence_reports_nothing(link):
    link.on_stop_reason(a_link.STOP_ESTOP, 0)
    assert link.estop_report(0) is True
    later = a_link.STOP_REASON_FRESH_NS + 10 * NS_PER_SEC
    assert link.estop_report(later) is None


def test_stale_direct_value_does_not_count(link):
    link.on_stop_reason(a_link.STOP_ESTOP, 0)
    assert link.estop_report(a_link.STOP_REASON_FRESH_NS + 1) is None


def move(link, goal, mono):
    return link.command({'kind': 'move', 'goal': goal, 'session': 'a1', 'point': 'base'},
                        mono, mono, server_ready=True)


def test_fresh_direct_estop_refuses_a_new_goal_before_sending(link):
    link.on_status(status(0), 0, 0)
    link.on_stop_reason(a_link.STOP_ESTOP, 10 * MS)   # status still says 0
    requests, events = move(link, 'm1/base', 20 * MS)
    assert requests == [] and '"rejected"' in events[0]
    assert any('emergency stop active' in t for _, t in link.logs)


def test_estop_in_robot_status_refuses_a_new_goal(link):
    link.on_status(status(a_link.STOP_ESTOP), 0, 0)
    requests, events = move(link, 'm1/base', 10 * MS)
    assert requests == [] and '"rejected"' in events[0]


def test_goal_is_sent_once_every_fresh_source_is_released(link):
    link.on_status(status(0), 0, 0)
    link.on_stop_reason(a_link.STOP_ESTOP, 10 * MS)
    link.on_stop_reason(0, 30 * MS)
    requests, _ = move(link, 'm2/base', 40 * MS)
    assert isinstance(requests[0], a_link.Send)


def test_stale_direct_estop_does_not_refuse(link):
    link.on_stop_reason(a_link.STOP_ESTOP, 0)
    mono = a_link.STOP_REASON_FRESH_NS + MS
    link.on_status(status(0), mono, mono)
    requests, _ = move(link, 'm3/base', mono)
    assert isinstance(requests[0], a_link.Send)


def test_other_stop_reasons_are_not_estop_but_not_ready(link):
    link.on_status(status(0), 0, 0)
    link.on_stop_reason(3, 10 * MS)   # obstacle
    assert link.estop_report(10 * MS) is False
    assert link.readiness(10 * MS)['sensors_ok'] is False


def test_readiness_unchanged_without_direct_topic(link):
    link.on_status(status(0), 0, 0)
    assert link.readiness(0)['sensors_ok'] is True


# ---------------------------------------------------------------- demo config
def _params(name):
    data = yaml.safe_load((CONFIG / name).read_text(encoding='utf-8'))
    return data['/**']['ros__parameters']


def test_demo_config_uses_b_front_layout_and_cancel_all():
    p = _params('mission.gazebo_demo.yaml')
    assert p['env'] == 'gazebo'
    assert p['point_base'] == [-1.6, 2.9, 0.0]
    assert p['point_handover'] == [0.2, 2.9, 0.0]
    assert p['cancel_all_on_unknown_goal'] is True
    assert p['heartbeat_topic'] == '/mission/heartbeat'
    assert p['stalled_topic'] == '/nav/stalled'
    assert p['stop_reason_topic'] == '/safety/stop_reason'
    problems = a_link.startup_problems(
        'gazebo', sim_defaults=[], points={k: p['point_' + k] for k in a_link.POINTS},
        map_frame=p['map_frame'], nav_action=p['nav_action'],
        status_timeout_sec=p['status_timeout_sec'], stop_speed_mps=p['stop_speed_mps'],
        stop_hold_sec=p['stop_hold_sec'], stop_turn_radps=p['stop_turn_radps'],
        use_sim_time=True)
    assert problems == []


def test_cancel_all_stays_off_outside_the_demo_file():
    for name in ('mission.gazebo.yaml', 'mission.real.yaml', 'mission.mock.yaml'):
        assert _params(name).get('cancel_all_on_unknown_goal', False) is False, name


def test_demo_file_is_selected_only_through_params_file():
    pytest.importorskip('launch')
    import importlib.util
    spec = importlib.util.spec_from_file_location(
        'mission_launch', PKG / 'launch' / 'mission.launch.py')
    ml = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(ml)
    demo = str(CONFIG / 'mission.gazebo_demo.yaml')
    specs = ml.plan('gazebo', params_file=demo, namespace='r1')
    params = specs[-1]['parameters']
    assert params[0] == demo
    assert params[1]['heartbeat_topic'] == '/r1/mission/heartbeat'
    assert params[1]['stalled_topic'] == '/r1/nav/stalled'
    assert params[1]['stop_reason_topic'] == '/r1/safety/stop_reason'


# ---------------------------------------------------------------- node (ROS)
GAZEBO = [('env', 'gazebo'), ('sim_handover_point', 'bay_1'),
          ('sim_map_version', 'classroom_v1'), ('sim_config_version', 'c1'),
          ('point_handover', [0.2, 2.9, 0.0]), ('point_base', [-1.6, 2.9, 0.0]),
          ('sim_loaded', True), ('sim_min_battery', 0.2), ('sim_frame_timeout_ns', 1000000000),
          ('sim_response_timeout_ns', 2000000000), ('sim_stop_timeout_ns', 4000000000)]


@pytest.fixture
def ros():
    rclpy = pytest.importorskip('rclpy')
    msgs = pytest.importorskip('project_robot_interfaces.msg')
    pytest.importorskip('nav2_msgs.action')
    if not hasattr(msgs, 'RobotStatus'):
        pytest.skip('RobotStatus not built')
    import json
    from robot_mission import mission_node
    nodes, extra = [], []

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

    yield NS(make=make, rclpy=rclpy, extra=extra)
    for node in nodes:
        node.bridge.close()
        node.destroy_node()
    for node in extra:
        node.destroy_node()
    rclpy.try_shutdown()


def _spin(rclpy, nodes, sec, until=lambda: False):
    from rclpy.executors import SingleThreadedExecutor
    ex = SingleThreadedExecutor()
    for n in nodes:
        ex.add_node(n)
    end = time.monotonic() + sec
    while time.monotonic() < end and not until():
        ex.spin_once(timeout_sec=0.02)
    for n in nodes:
        ex.remove_node(n)


def test_node_publishes_a_5_hz_heartbeat_a_can_parse(ros):
    from std_msgs.msg import String
    node = ros.make(GAZEBO)
    probe = ros.rclpy.create_node('beat_probe')
    ros.extra.append(probe)
    got = []
    probe.create_subscription(String, '/mission/heartbeat',
                              lambda m: got.append((time.monotonic(), m.data)), 10)
    _spin(ros.rclpy, [node, probe], 2.5)
    beats = [parse_beat(text) for _, text in got]
    assert len(beats) >= 8 and None not in beats
    assert {s for s, _ in beats} == {node.heartbeat.session}
    seqs = [n for _, n in beats]
    assert seqs == sorted(seqs) and len(set(seqs)) == len(seqs)
    gaps = [b[0] - a[0] for a, b in zip(got, got[1:])]
    assert max(gaps) < 0.6   # well inside A's 1.0 s timeout


def test_node_stops_the_heartbeat_once_closing(ros):
    node = ros.make(GAZEBO)
    sent = []
    node.heartbeat_pub = NS(publish=sent.append, topic_name='/mission/heartbeat')
    node.send_heartbeat()
    node.closing = True
    node.send_heartbeat()
    assert len(sent) == 1


def test_heartbeat_can_be_switched_off(ros):
    node = ros.make(GAZEBO + [('heartbeat_enable', False)])
    assert node.heartbeat is None
    node.send_heartbeat()   # no error


def test_node_reads_a_latched_stalled_true(ros):
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import Bool
    node = ros.make(GAZEBO)
    pub_node = ros.rclpy.create_node('stall_pub')
    ros.extra.append(pub_node)
    pub = pub_node.create_publisher(
        Bool, '/nav/stalled', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    pub.publish(Bool(data=True))
    _spin(ros.rclpy, [node, pub_node], 3.0, until=lambda: node.link.stalled is True)
    assert node.link.stalled is True
    node.nav.server_is_ready = lambda: True
    assert node._a_ready() is False
    node.on_stalled(NS(data=False))
    assert node._a_ready() is True


def test_node_passes_every_estop_report_with_both_clocks(ros):
    node = ros.make(GAZEBO)
    calls = []
    node.bridge.on_estop = lambda active, now, mono: calls.append((active, now, mono))
    before = time.monotonic_ns()
    node.on_stop_reason(NS(data=a_link.STOP_ESTOP))
    node.on_stop_reason(NS(data=a_link.STOP_ESTOP))
    node.on_stop_reason(NS(data=0))
    assert [c[0] for c in calls] == [True, True, False]
    assert all(isinstance(now, int) and now > 0 and mono >= before
               for _, now, mono in calls)
    node.on_timer()   # no timer refresh
    assert len(calls) == 3


def test_node_estop_reaches_the_real_bridge(ros):
    node = ros.make(GAZEBO)
    if not hasattr(node.bridge, 'estop_state'):
        pytest.skip('MissionBridge.estop_state not available')
    node.on_stop_reason(NS(data=a_link.STOP_ESTOP))
    assert node.bridge.estop_state(time.monotonic_ns())[0] == 'active'
    node.on_stop_reason(NS(data=0))
    assert node.bridge.estop_state(time.monotonic_ns())[0] == 'released'
