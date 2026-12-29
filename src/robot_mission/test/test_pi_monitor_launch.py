"""
pi_monitor.launch.py checks.

plan() and the ready check need no ROS. The live tests start the real launch file on localhost
with their own ROS domain and free ports, and are skipped when the sourced install is too old
(robot_console without input_link, or telemetry_server without PI_TELEMETRY_READY).
"""

import importlib.util
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
import urllib.error
import urllib.request

import pytest
from robot_mission import telemetry_server, telemetry_wire as wire

PKG = Path(__file__).resolve().parents[1]
LAUNCH = PKG / 'launch' / 'pi_monitor.launch.py'
DOMAIN = '84'       # test only, localhost only


def _load():
    spec = importlib.util.spec_from_file_location('pi_monitor_launch', LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


PM = _load()


# ---- plan() ----

def test_plan_starts_only_the_relay_and_the_console():
    server, console = PM.plan('console.yaml')
    assert (server['package'], server['executable']) == ('robot_mission', 'telemetry_server')
    assert (console['package'], console['executable']) == ('robot_console', 'console_node')
    assert server['additional_env'] == {
        'C_TELEMETRY_PORT': '18766', 'C_TELEMETRY_VERSION': '1', 'C_TELEMETRY_ROBOTS': 'r1'}
    assert server['parameters'] == [{'use_sim_time': False, 'camera_transport': 'compressed'}]


@pytest.mark.parametrize('parent', [
    {},
    {'C_TELEMETRY_VERSION': '2'},
    {'C_TELEMETRY_ROBOTS': 'r1,r2'},
    {'C_TELEMETRY_VERSION': '2', 'C_TELEMETRY_ROBOTS': 'r1,r2'}])
def test_plan_keeps_ctm1_and_r1_whatever_the_parent_environment_says(parent):
    # D's console reads CTM1 only, so a CTM2 setting left in the shell must not reach the relay.
    parent = {'C_TELEMETRY_PORT': '19999', **parent}
    server, _ = PM.plan('console.yaml', telemetry_port='2')
    env = {**parent, **server['additional_env']}    # launch: additional_env wins over the parent
    version, robots = wire.version_from_env(env), wire.robots_from_env(env)
    assert (version, robots, wire.port_from_env(env)) == (1, ('r1',), 2)
    assert telemetry_server.check_setup(version, robots) == ('r1',)


def test_plan_console_parameters():
    _, console = PM.plan('console.yaml', http_port='1', telemetry_port='2', mission_port='3')
    base, over = console['parameters']      # D's file first, launch values win
    assert base == 'console.yaml'
    assert over == {
        'use_sim_time': False, 'http_host': '127.0.0.1', 'http_port': 1,
        'input_link': 'telemetry', 'telemetry_host': '127.0.0.1', 'telemetry_port': 2,
        'mission_link': 'tcp', 'mission_tcp_host': '127.0.0.1', 'mission_tcp_port': 3,
        'camera_transport': 'compressed', 'camera_reliability': 'best_effort',
        'cctv_transport': 'compressed', 'cctv_topic': '/cctv/image_raw/compressed',
        'cctv_observations_topic': '/perception/cctv/observations'}


def test_plan_without_cctv_turns_both_inputs_off():
    over = PM.plan('c', cctv='false')[1]['parameters'][1]
    assert over['cctv_topic'] == over['cctv_observations_topic'] == ''


@pytest.mark.parametrize('bad', ['', '0', '65536', '-1', '08080', '80a', '8080.0', ' 80', '８０'])
@pytest.mark.parametrize('name', ['http_port', 'telemetry_port', 'mission_port'])
def test_plan_refuses_bad_ports(name, bad):
    with pytest.raises(ValueError, match=name):
        PM.plan('c', **{name: bad})


@pytest.mark.parametrize('ports', [
    {'http_port': '18766'}, {'mission_port': '18766'}, {'http_port': '8765'}])
def test_plan_refuses_equal_ports(ports):
    with pytest.raises(ValueError, match='differ'):
        PM.plan('c', **ports)


def test_plan_refuses_bad_cctv():
    with pytest.raises(ValueError, match='cctv'):
        PM.plan('c', cctv='yes')


# ---- ready line and exits ----

READY = b'PI_TELEMETRY_READY 18766\n'


def test_ready_line_in_pieces_is_seen_once():
    watch = PM.ReadyWatch(18766)
    text = b'[telemetry] start\n' + READY
    seen = [watch.feed(text[i:i + 1]) for i in range(len(text))]
    assert seen.count(True) == 1 and seen[-1] and watch.ready
    assert watch.feed(READY) is False


@pytest.mark.parametrize('text', [
    b'PI_TELEMETRY_READY 187660\n', b'PI_TELEMETRY_READY 1876\n', b'PI_TELEMETRY_READY\n',
    b'PI_TELEMETRY_READY 18766', b'not PI_TELEMETRY_READY 18766\n', b'C telemetry 18766\n'])
def test_other_lines_are_not_ready(text):
    watch = PM.ReadyWatch(18766)
    assert not watch.feed(text) and not watch.ready


@pytest.mark.parametrize('code', [0, 1, -9])
def test_any_exit_on_its_own_is_a_failure(code):
    assert PM.exit_error('x', code, False)
    assert PM.exit_error('x', code, True) is None


# ---- live, localhost only ----

def _installed():
    """True when the sourced install has both new interfaces."""
    code = ('import inspect, robot_console.console_node as c, robot_mission.telemetry_server as t;'
            'from launch_ros.actions import Node;'
            'assert "input_link" in inspect.getsource(c);'
            'assert "PI_TELEMETRY_READY" in inspect.getsource(t)')
    return subprocess.run([sys.executable, '-c', code], capture_output=True,
                          timeout=30).returncode == 0


@pytest.fixture(scope='module')
def installed():
    if not _installed():
        pytest.skip('needs a sourced, up-to-date robot_mission and robot_console install')


def _free_ports(count):
    socks = [socket.socket() for _ in range(count)]
    try:
        for s in socks:
            s.bind(('127.0.0.1', 0))
        return [s.getsockname()[1] for s in socks]
    finally:
        for s in socks:
            s.close()


class Run:
    """One `ros2 launch` of the file in its own process group."""

    def __init__(self, tmp_path, http, telemetry, mission, *extra):
        self.log = tmp_path / 'launch.log'
        env = dict(os.environ, ROS_DOMAIN_ID=DOMAIN, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                   ROS_LOG_DIR=str(tmp_path / 'ros'), PYTHONUNBUFFERED='1')
        env.pop('ROS_STATIC_PEERS', None)
        self.http = http
        with self.log.open('wb') as out:
            self.proc = subprocess.Popen(
                ['ros2', 'launch', str(LAUNCH), f'http_port:={http}',
                 f'telemetry_port:={telemetry}', f'mission_port:={mission}', *extra],
                stdout=out, stderr=subprocess.STDOUT, env=env, start_new_session=True)

    def text(self):
        return self.log.read_text(encoding='utf-8', errors='replace')

    def state(self):
        with urllib.request.urlopen(f'http://127.0.0.1:{self.http}/api/state', timeout=2) as r:
            return json.load(r)

    def wait_state(self, ok, timeout=20):
        end = time.monotonic() + timeout
        while time.monotonic() < end and self.proc.poll() is None:
            try:
                state = self.state()
                if ok(state):
                    return state
            except (urllib.error.URLError, OSError):
                pass
            time.sleep(0.2)
        raise AssertionError(self.text())

    def pids(self, name):
        """Processes of this run (same session) whose command line has name."""
        found = []
        for p in Path('/proc').glob('[0-9]*'):
            try:
                if (os.getsid(int(p.name)) == self.proc.pid
                        and name.encode() in (p / 'cmdline').read_bytes()
                        and int(p.name) != self.proc.pid):
                    found.append(int(p.name))
            except OSError:
                pass
        return found

    def close(self):
        if self.proc.poll() is None:
            self.proc.send_signal(signal.SIGINT)
            try:
                self.proc.wait(15)
            except subprocess.TimeoutExpired:
                pass
        try:
            os.killpg(self.proc.pid, signal.SIGKILL)    # only this run's own group
        except ProcessLookupError:
            pass
        self.proc.wait(5)


@pytest.fixture
def start(tmp_path, installed):
    runs = []

    def go(*args):
        runs.append(Run(tmp_path, *args))
        return runs[-1]

    yield go
    for run in runs:
        run.close()


def test_live_console_uses_our_relay_and_stops_cleanly(start):
    http, telemetry, mission = _free_ports(3)
    run = start(http, telemetry, mission, 'cctv:=false')
    link = run.wait_state(lambda s: s['input_link'].get('connects'))['input_link']
    assert (link['mode'], link['host'], link['port']) == ('telemetry', '127.0.0.1', telemetry)
    assert len(run.pids('telemetry_server')) == len(run.pids('console_node')) == 1
    for other in ('mission_node', 'fake_observation_publisher', 'mock_a', 'perception_node'):
        assert run.pids(other) == []
    run.proc.send_signal(signal.SIGINT)
    assert run.proc.wait(15) == 0, run.text()
    assert run.pids('telemetry_server') == run.pids('console_node') == []


def test_live_ctm2_left_in_the_shell_still_starts_a_ctm1_relay(start, monkeypatch):
    monkeypatch.setenv('C_TELEMETRY_VERSION', '2')      # Run copies os.environ
    monkeypatch.setenv('C_TELEMETRY_ROBOTS', 'r1,r2')
    http, telemetry, mission = _free_ports(3)
    run = start(http, telemetry, mission, 'cctv:=false')
    run.wait_state(lambda s: s['input_link'].get('connects'))
    assert f'C telemetry 127.0.0.1:{telemetry} (r1' in run.text(), run.text()
    assert 'C telemetry CTM2' not in run.text()


def test_live_used_telemetry_port_never_starts_the_console(start):
    http, mission = _free_ports(2)
    with socket.socket() as foreign:        # another server already on the port
        foreign.bind(('127.0.0.1', 0))
        foreign.listen()
        foreign.settimeout(0.1)
        run = start(http, foreign.getsockname()[1], mission)
        assert run.proc.wait(25) == 1, run.text()
        with pytest.raises(TimeoutError):
            foreign.accept()                # nobody connected to the wrong server
    assert 'telemetry_server ended on its own' in run.text()
    assert 'console_node-' not in run.text()


@pytest.mark.parametrize('victim,other', [
    ('telemetry_server', 'console_node'), ('console_node', 'telemetry_server')])
def test_live_one_process_dying_stops_the_other(start, victim, other):
    run = start(*_free_ports(3))
    run.wait_state(lambda s: s['input_link'].get('connects'))
    for pid in run.pids(victim):
        os.kill(pid, signal.SIGKILL)
    assert run.proc.wait(20) == 1, run.text()
    assert f'{victim} ended on its own' in run.text() and run.pids(other) == []


def test_live_used_http_port_fails(start):
    telemetry, mission = _free_ports(2)
    with socket.socket() as foreign:
        foreign.bind(('127.0.0.1', 0))
        foreign.listen()
        run = start(foreign.getsockname()[1], telemetry, mission)
        assert run.proc.wait(30) == 1, run.text()
    assert 'console_node ended on its own' in run.text()
