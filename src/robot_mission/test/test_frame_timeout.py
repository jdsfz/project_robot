"""
Wall-clock receipt limit of B frames, apart from the ROS age limit (Gazebo demo only).

A slow simulation gave input_lost at 1.11 s wall and 0.2 s ROS. The numbers are C
provisional, not agreed with B (C-B1 #4).
"""

import json
from pathlib import Path

import pytest
from robot_mission.mission_bridge import (
    MAX_FRAME_RECEIPT_TIMEOUT_NS, MissionBridge, receipt_timeout_problem, SimConfig)
from test_mission_node import GAZEBO, MS, ros, Run  # noqa: F401 - ros is a fixture

import yaml

SEC = 10**9
CONFIG = Path(__file__).resolve().parents[1] / 'config'
KEY = 'sim_frame_receipt_timeout_ns'


class SlowRun(Run):
    """Run with a 2 s A freshness, as with the Gazebo status_timeout_sec."""

    wall_limit = 2 * SEC

    def make(self, once):
        return MissionBridge(
            self.path, publish=self.sent.append,
            log=lambda level, text: self.logs.append(text),
            command_ready=lambda: self.ready,
            config=SimConfig(heartbeat_freshness_ns=2 * SEC,
                             frame_receipt_timeout_ns=self.wall_limit))

    def silent(self, wall_ms, ros_ms, *, a_alive=True):
        """Let time pass on both clocks without a B frame."""
        self.now += ros_ms * MS
        self.offset += (wall_ms - ros_ms) * MS
        if a_alive:
            self.status('heartbeat')

    def tick(self):
        self.bridge.tick(self.now, self.mono)


class StrictRun(SlowRun):
    wall_limit = None


def start(cls):
    r = cls()
    r.step()
    assert r.approve()[0]
    r.reply('accepted')
    assert r.state.phase == 'moving'
    # A new frame, so every age below counts from here.
    r.frame()
    return r


@pytest.fixture
def slow():
    r = start(SlowRun)
    yield r
    r.bridge.close()


@pytest.fixture
def strict():
    r = start(StrictRun)
    yield r
    r.bridge.close()


def lost(r):
    assert (r.state.phase, r.state.reason) == ('halting', 'input_lost')
    assert r.kinds() == ['move', 'cancel']


def going(r):
    assert (r.state.phase, r.state.reason, r.state.recovering) == ('moving', '', False)
    assert r.kinds() == ['move']


# Every path that watches a mission must use the same limit.
PATHS = {'tick': lambda r: r.tick(), 'a_status': lambda r: r.status('accepted', r.state.goal),
         'approve': lambda r: r.approve(),
         'recover': lambda r: r.bridge.recover(r.now, r.mono),
         'receive': lambda r: r.bridge.receive(r.now, r.mono),
         'auto_on': lambda r: r.bridge.auto_on(r.now, r.mono)}


@pytest.mark.parametrize('path', PATHS)
def test_slow_simulation_keeps_the_mission_on_every_path(slow, path):
    slow.silent(1110, 200)
    PATHS[path](slow)
    slow.tick()
    going(slow)


def test_default_keeps_the_strict_wall_limit(strict):
    strict.silent(999, 200)
    strict.tick()
    going(strict)
    strict.silent(1, 0)
    strict.tick()
    lost(strict)


@pytest.mark.parametrize('wall_ms,ros_ms', [(1999, 999), (1999, 0)])
def test_just_inside_both_limits(slow, wall_ms, ros_ms):
    slow.silent(wall_ms, ros_ms)
    slow.tick()
    going(slow)


@pytest.mark.parametrize('wall_ms,ros_ms', [
    (2000, 200),     # wall limit, whatever the ROS age
    (2000, 0),       # frozen simulation clock
    (1110, 1000),    # ROS age limit inside the wall limit
    (1000, 1000)])   # real dropout at normal speed: as early as before
def test_real_dropout_still_cancels_once(slow, wall_ms, ros_ms):
    slow.silent(wall_ms, ros_ms)
    slow.tick()
    lost(slow)
    slow.tick()
    lost(slow)


@pytest.mark.parametrize('status', [0, 2, 3, 4])
def test_bad_status_is_never_tolerated(slow, status):
    frame = slow.bridge.frame
    slow.silent(100, 20)
    bad = type(frame)(**(vars(frame) | {'source_status': status, 'observations': []}))
    bad.header = type(frame.header)(stamp=type(frame.header.stamp)(
        sec=slow.now // SEC, nanosec=slow.now % SEC), frame_id='map')
    slow.bridge.on_frame(bad, slow.now, slow.mono)
    lost(slow)


def test_old_frames_that_keep_arriving_do_not_count_as_accepted(slow):
    """Receipt is recent, but no accepted frame is younger than 1 s on the ROS clock."""
    old = slow.bridge.frame
    for _ in range(9):
        slow.silent(110, 110)
        slow.bridge.on_frame(old, slow.now, slow.mono)
    going(slow)
    slow.silent(110, 10)
    slow.bridge.on_frame(old, slow.now, slow.mono)
    lost(slow)


@pytest.mark.parametrize('ros_ms,ok', [(200, True), (1000, False)])
def test_source_ok_for_a_new_mission(ros_ms, ok):
    r = SlowRun()
    r.step()
    r.silent(1110, ros_ms)
    assert r.bridge.inputs(r.mono, ros_now=r.now).source_ok is ok
    assert len(r.bridge.holds(r.now, r.mono)) == ok
    assert r.bridge.approve(r.now, r.mono)[0] is ok
    assert r.kinds() == ['move'] * ok     # the claim after the approval agrees
    r.bridge.close()


@pytest.mark.parametrize('ros_ms,ok', [(200, True), (1000, False)])
def test_auto_mode_uses_the_same_rule(ros_ms, ok):
    r = SlowRun()
    r.step()
    r.silent(1110, ros_ms)
    assert r.bridge.auto_on(r.now, r.mono)[0] is ok
    r.bridge.close()


def test_a_answer_in_a_slow_simulation_is_followed():
    r = SlowRun()
    r.step()
    assert r.approve()[0] and r.state.phase == 'sent'
    r.silent(1110, 200, a_alive=False)
    r.status('accepted', r.state.goal)    # the answer itself, before any tick
    going(r)
    r.bridge.close()


def test_unknown_or_reversed_ros_clock_gives_no_extension(slow):
    wall = slow.mono + 1110 * MS
    assert slow.bridge.inputs(wall, ros_now=slow.now).source_ok is True
    for ros_now in (None, 0, slow.now - 1):
        assert slow.bridge.inputs(wall, ros_now=ros_now).source_ok is False
    assert slow.bridge.inputs(slow.mono - 1, ros_now=slow.now).source_ok is False


def test_a_stall_that_silences_a_too_locks_instead(slow):
    """At 2 s wall A's status also expires, and that recovery lock is judged first."""
    slow.silent(2100, 0, a_alive=False)
    slow.tick()
    assert slow.state.recovering and slow.state.reason == 'robot_state_lost'
    assert slow.kinds() == ['move', 'cancel']


# ---------------------------------------------------------------- start rules and files
@pytest.mark.parametrize('env,value,frame,ok', [
    ('gazebo', None, SEC, True), ('real', None, SEC, True), ('mock', None, SEC, True),
    ('gazebo', 2 * SEC, SEC, True), ('gazebo', SEC, SEC, True),
    ('real', 2 * SEC, SEC, False), ('mock', 2 * SEC, SEC, False),
    ('gazebo', 2 * SEC + 1, SEC, False), ('gazebo', SEC - 1, SEC, False),
    ('gazebo', 0, SEC, False), ('gazebo', True, SEC, False), ('gazebo', '2', SEC, False),
    ('gazebo', 2e9, SEC, False), ('gazebo', 2 * SEC, 'x', False),
    ('gazebo', 2 * SEC, 0, False)])
def test_start_rule(env, value, frame, ok):
    problem = receipt_timeout_problem(
        env, SimConfig(frame_timeout_ns=frame, frame_receipt_timeout_ns=value))
    assert (problem == '') is ok
    assert ok or KEY in problem


def test_only_the_demo_file_sets_it():
    def params(path):
        return yaml.safe_load(path.read_text(encoding='utf-8'))['/**']['ros__parameters']
    files = {p.name: params(p) for p in CONFIG.glob('*.yaml')}
    assert [name for name, p in files.items() if KEY in p] == ['mission.gazebo_demo.yaml']
    demo = files['mission.gazebo_demo.yaml']
    assert demo[KEY] == MAX_FRAME_RECEIPT_TIMEOUT_NS == 2 * SEC
    assert demo['sim_frame_timeout_ns'] == SEC
    assert receipt_timeout_problem('gazebo', SimConfig(
        frame_timeout_ns=demo['sim_frame_timeout_ns'],
        frame_receipt_timeout_ns=demo[KEY])) == ''


def test_node_passes_the_limit_to_the_bridge_and_the_diagnosis(ros):  # noqa: F811
    make, _ = ros
    node = make(GAZEBO + [(KEY, 2 * SEC)])
    assert node.bridge.config.frame_receipt_timeout_ns == 2 * SEC
    assert node.bridge.config.frame_timeout_ns == SEC
    report = node.obs_diag_report()
    assert report['limit_ms'] == 1000.0 and report['receipt_limit_ms'] == 2000.0
    json.dumps(report)


@pytest.mark.parametrize('params', [
    [(KEY, 2 * SEC)],                             # mock
    GAZEBO + [('env', 'real'), (KEY, 2 * SEC)],
    GAZEBO + [(KEY, 2 * SEC + 1)], GAZEBO + [(KEY, True)]])
def test_node_refuses_to_start(ros, params):  # noqa: F811
    make, mission_node = ros
    with pytest.raises(mission_node.StartRefused) as error:
        make(params)
    assert KEY in str(error.value)


def test_gazebo_without_the_key_is_strict(ros):  # noqa: F811
    make, _ = ros
    node = make(GAZEBO)
    assert node.bridge.config.frame_receipt_timeout_ns is None
    assert node.obs_diag_report()['receipt_limit_ms'] == 1000.0
