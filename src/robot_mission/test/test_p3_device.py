"""Device responder install and launch. Live tests use localhost and temporary folders only."""
import importlib.util
import json
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
DOMAIN = 86         # test only, localhost only
ROS = Path('/opt/ros/jazzy/setup.bash')
needs_ros = pytest.mark.skipif(not ROS.is_file(), reason='ROS 2 Jazzy missing')


def module(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    loaded = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(loaded)
    return loaded


device = module(REPO / 'tools/c_deploy/device.py', 'c_device')
agent = module(REPO / 'src/robot_mission/launch/device_agent.launch.py', 'c_device_launch')
DEVICES = REPO / 'src/robot_mission/config/devices.json'


@pytest.fixture
def bundle(tmp_path):
    """Only the files a release carries: no git, build or install folder."""
    root = tmp_path / 'robot-c'
    for name in ['tools/c_deploy/device.py', 'src/robot_mission/config/devices.json',
                 *(f'src/robot_mission/robot_mission/{m}' for m in device.MODULES)]:
        (root / name).parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(REPO / name, root / name)
    return root


def cli(*args, **env):
    return subprocess.run([sys.executable, *map(str, args)], capture_output=True, text=True,
                          timeout=60, env=dict(os.environ, **env))


def install(bundle, name='sub-pi', *extra, target='device-1'):
    prefix = bundle.parent / target
    done = cli(bundle / 'tools/c_deploy/device.py', 'install', '--prefix', prefix, '--device-id',
               name, '--domain-id', DOMAIN, '--discovery', 'LOCALHOST', *extra)
    return prefix, done


def fake_board(root, model='Raspberry Pi 4 Model B Rev 1.5', serial='12ab'):
    tree = root / 'proc/device-tree'
    tree.mkdir(parents=True)
    (tree / 'model').write_text(model + '\x00')
    (tree / 'serial-number').write_text(serial + '\x00')
    return root


def test_install_is_complete_and_never_overwrites(bundle):
    prefix, done = install(bundle)
    assert done.returncode == 0, done.stderr
    assert sorted(str(p.relative_to(prefix)) for p in prefix.rglob('*') if p.is_file()) == sorted([
        'device', 'install.json', device.INVENTORY, device.MARKER,
        *(f'{device.MODULE_DIR}/{m}' for m in device.MODULES)])
    before = (prefix / 'install.json').read_bytes()
    assert install(bundle, 'cctv-pi')[1].returncode == 2
    assert (prefix / 'install.json').read_bytes() == before


@pytest.mark.parametrize('extra', [
    ('--device-id', 'unknown'), ('--domain-id', '102'), ('--domain-id', '-1'),
    ('--peers', 'a;$(id)'), ('--rmw', 'x y'), ('--discovery', 'OFF'),
    ('--devices-file', '/nonexistent.json')])
def test_bad_install_leaves_nothing(bundle, extra):
    prefix, done = install(bundle, 'sub-pi', *extra)
    assert done.returncode == 2 and not prefix.exists()
    assert [p.name for p in bundle.parent.iterdir()] == ['robot-c']


@pytest.mark.parametrize('missing', ['--device-id', '--domain-id', '--discovery'])
def test_required_values_have_no_default(bundle, missing):
    args = ['install', '--prefix', bundle.parent / 'x', '--device-id', 'sub-pi',
            '--domain-id', DOMAIN, '--discovery', 'SUBNET']
    at = args.index(missing)
    done = cli(bundle / 'tools/c_deploy/device.py', *args[:at], *args[at + 2:])
    assert done.returncode == 2 and missing in done.stderr


def test_board_checks_without_ros(bundle, tmp_path):
    prefix, _ = install(bundle, 'sub-pi', '--discovery', 'SUBNET',
                        '--peers', '100.64.0.1;pi-5.example')
    report = device.inspect(prefix, fake_board(tmp_path / 'pi4'))
    assert report['problems'] == [] and not report['board_registered'] and report['notes']
    assert report['environment'] == {'ROS_DOMAIN_ID': str(DOMAIN),
                                     'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SUBNET',
                                     'ROS_STATIC_PEERS': '100.64.0.1;pi-5.example'}
    assert report['watch'] == json.loads(DEVICES.read_text())['sub-pi']['watch']
    wrong = device.inspect(prefix, fake_board(tmp_path / 'pi5', 'Raspberry Pi 5 Model B'))
    assert '다릅니다' in wrong['problems'][0]
    assert device.inspect(prefix, tmp_path / 'empty')['problems']

    devices = json.loads(DEVICES.read_text())
    devices['sub-pi']['board_id'] = report['board_id']
    custom = tmp_path / 'pinned.json'
    custom.write_text(json.dumps(devices))
    pinned, done = install(bundle, 'sub-pi', '--devices-file', custom, target='device-2')
    assert done.returncode == 0, done.stderr
    assert device.inspect(pinned, tmp_path / 'pi4')['board_registered']
    with pytest.raises(ValueError, match='등록한 보드가 아닙니다'):
        device.inspect(pinned, fake_board(tmp_path / 'swapped', serial='34cd'))
    other, _ = install(bundle, 'cctv-pi', '--devices-file', custom, target='device-3')
    with pytest.raises(ValueError, match='sub-pi'):
        device.inspect(other, tmp_path / 'pi4')


def test_device_settings_stay_outside_the_release(bundle):
    done = install(bundle, target='robot-c/device')[1]
    assert done.returncode == 2 and '묶음' in done.stderr and not (bundle / 'device').exists()


@needs_ros
@pytest.mark.parametrize('action', ['run', 'check', '_run', '_check'])
def test_no_command_bypasses_a_pinned_board(bundle, tmp_path, action):
    devices = json.loads(DEVICES.read_text())
    devices['sub-pi']['board_id'] = 'a' * 32       # this computer is not that board
    custom = tmp_path / 'pinned.json'
    custom.write_text(json.dumps(devices))
    prefix, _ = install(bundle, 'sub-pi', '--devices-file', custom)
    command = [prefix / 'device', action]
    if action.startswith('_'):
        command = device.ros_command(prefix, action)
    done = subprocess.run(command, env={'PATH': '/usr/bin:/bin', 'ROS_DOMAIN_ID': str(DOMAIN)},
                          capture_output=True, text=True, timeout=30)
    assert done.returncode == 2 and '등록한 보드가 아닙니다' in done.stderr


def test_changed_installation_is_refused(bundle):
    prefix, _ = install(bundle)
    with (prefix / device.INVENTORY).open('a') as stream:
        stream.write(' ')
    for action in ('check', 'run'):
        done = cli(prefix / 'device', action)
        assert done.returncode == 2 and 'devices.json' in done.stderr


def test_localhost_with_peers_is_refused(bundle):
    prefix, done = install(bundle, 'sub-pi', '--peers', '100.64.0.1')
    assert done.returncode == 2 and 'LOCALHOST' in done.stderr and not prefix.exists()
    prefix, done = install(bundle)
    assert done.returncode == 0, done.stderr
    path = prefix / 'install.json'
    path.write_text(json.dumps(dict(json.loads(path.read_text()), peers='100.64.0.1')))
    for action in ('check', 'run'):
        done = cli(prefix / 'device', action)
        assert done.returncode == 2 and 'LOCALHOST' in done.stderr


def test_launch_refuses_localhost_with_peers():
    env = {**ENV, 'ROS_STATIC_PEERS': '100.64.0.1'}
    assert agent.plan(DEVICES, env, 'sub-pi')['device_id'] == 'sub-pi'
    env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    with pytest.raises(ValueError, match='ROS_STATIC_PEERS'):
        agent.plan(DEVICES, env, 'sub-pi')
    assert agent.plan(DEVICES, {**env, 'ROS_STATIC_PEERS': ''}, 'sub-pi')


def test_edited_settings_are_validated_again(bundle):
    prefix, _ = install(bundle)
    path = prefix / 'install.json'
    good = json.loads(path.read_text())
    for change in ({'domain_id': '86'}, {'domain_id': True}, {'discovery': ''}, {'extra': 1},
                   {'device_id': 'x'}, {'files': {}}):
        path.write_text(json.dumps(dict(good, **change)))
        assert cli(prefix / 'device', 'check').returncode == 2, change


ENV = {'ROS_DOMAIN_ID': '7', 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SUBNET'}


def test_launch_plan():
    assert agent.plan(DEVICES, ENV, 'cctv-pi') == {
        'device_id': 'cctv-pi', 'devices_file': str(DEVICES)}


def test_launch_refuses_a_different_pinned_board(tmp_path, capsys):
    root = fake_board(tmp_path / 'pi4')
    agent.plan(DEVICES, ENV, 'sub-pi', root=root)
    assert '보드 미등록' in capsys.readouterr().out
    devices = json.loads(DEVICES.read_text())
    from robot_mission.device_identity import Device
    devices['sub-pi']['board_id'] = Device(devices, 'sub-pi', root).board_id
    custom = tmp_path / 'pinned.json'
    custom.write_text(json.dumps(devices))
    agent.plan(DEVICES, ENV, 'sub-pi', str(custom), root)
    assert capsys.readouterr().out == ''
    for name, board in [('sub-pi', fake_board(tmp_path / 'other', serial='34cd')),
                        ('cctv-pi', root), ('sub-pi', tmp_path / 'empty')]:
        with pytest.raises(ValueError, match='등록'):
            agent.plan(DEVICES, ENV, name, str(custom), board)


@pytest.mark.parametrize('env, name, path, text', [
    ({'ROS_DOMAIN_ID': ''}, 'sub-pi', '', 'ROS_DOMAIN_ID'),
    ({'ROS_DOMAIN_ID': '200'}, 'sub-pi', '', 'ROS_DOMAIN_ID'),
    ({'ROS_AUTOMATIC_DISCOVERY_RANGE': ''}, 'sub-pi', '', 'DISCOVERY'),
    ({'ROS_LOCALHOST_ONLY': '1'}, 'sub-pi', '', 'LOCALHOST_ONLY'),
    ({}, '', '', '등록되지 않은'), ({}, 'sub-pi', 'devices.json', '절대')])
def test_launch_refuses_missing_values(env, name, path, text):
    with pytest.raises(ValueError, match=text):
        agent.plan(DEVICES, {**ENV, **env}, name, path)


# A separate process: rclpy reads the domain at init, and pytest must not join a graph.
PROBE = '''
import json, sys, time, uuid
import rclpy
from robot_mission.device_registry import decode
from std_msgs.msg import String
rclpy.init()
node = rclpy.create_node('c_device_test')
got = []
node.create_subscription(String, '/mission/devices/report', lambda m: got.append(m.data), 10)
pub = node.create_publisher(String, '/mission/devices/request', 1)
def spin(seconds, done=lambda: False):
    end = time.monotonic() + seconds
    while time.monotonic() < end and not done():
        rclpy.spin_once(node, timeout_sec=.1)
spin(20, lambda: pub.get_subscription_count() and node.count_publishers('/mission/devices/report'))
spin(1)
out = {'before_request': len(got), 'reports': []}
for _ in range(2):
    size = len(got)
    pub.publish(String(data=uuid.uuid4().hex))
    spin(5, lambda: len(got) > size)
    spin(.5)
    out['reports'].append([decode(m) for m in got[size:]])
out['topics'] = sorted(t for t, _ in node.get_publisher_names_and_types_by_node(
    'c_device_agent', '/'))
print(json.dumps(out))
'''


def ros_shell(script, *args, **env):
    clean = {k: os.environ[k] for k in ('HOME', 'USER', 'LANG') if k in os.environ}
    clean.update(PATH='/usr/bin:/bin', ROS_DOMAIN_ID=str(DOMAIN), PYTHONDONTWRITEBYTECODE='1',
                 ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', **env)
    return ['/bin/bash', '--noprofile', '--norc', '-c',
            f'source {ROS} && ' + script, 'x', *map(str, args)], clean


def probe(modules):
    command, env = ros_shell('export PYTHONPATH="$1:$PYTHONPATH"; exec python3 -c "$2"',
                             modules, PROBE)
    done = subprocess.run(command, env=env, capture_output=True, text=True, timeout=60)
    assert done.returncode == 0, done.stderr
    return json.loads(done.stdout)


def check_answers(result, name):
    assert result['before_request'] == 0
    first, second = result['reports']
    assert len(first) == len(second) == 1 and first[0] and second[0]
    watch = json.loads(DEVICES.read_text())[name]['watch']
    assert first[0]['device_id'] == name
    assert first[0]['rx'] == dict.fromkeys(watch)
    assert set(second[0]['rx']) == set(watch)
    assert all(type(n) is int for n in second[0]['rx'].values())
    assert not [t for t in result['topics'] if 'cmd_vel' in t or 'safety' in t]


@needs_ros
@pytest.mark.parametrize('name, stop', [('robot-pi', signal.SIGINT), ('sub-pi', signal.SIGTERM),
                                        ('cctv-pi', signal.SIGTERM)])
def test_standalone_agent_answers_and_stops(bundle, tmp_path, name, stop):
    prefix, done = install(bundle, name)
    assert done.returncode == 0, done.stderr
    shutil.rmtree(bundle)       # nothing may depend on the unpacked release
    log = tmp_path / 'agent.log'
    # Leftovers that must not reach the agent: another domain and a broken workspace.
    hostile = dict(os.environ, ROS_DOMAIN_ID='3', PYTHONPATH='/nonexistent',
                   ROS_AUTOMATIC_DISCOVERY_RANGE='OFF', RMW_IMPLEMENTATION='rmw_missing')
    with log.open('w') as stream:
        proc = subprocess.Popen([prefix / 'device', 'run'], env=hostile, stdout=stream,
                                stderr=subprocess.STDOUT)
    try:
        check_answers(probe(prefix / 'lib'), name)
        proc.send_signal(stop)
        assert proc.wait(10) == 0, log.read_text()
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait()
    assert 'Traceback' not in log.read_text()
    assert not list(prefix.rglob('__pycache__'))


@needs_ros
def test_ros_check_resolves_every_watched_type(bundle):
    model = Path('/proc/device-tree/model').exists()
    for name, cfg in json.loads(DEVICES.read_text()).items():
        prefix, _ = install(bundle, name, target='check-' + name)
        done = cli(prefix / 'device', 'check', '--ros')
        assert model or done.returncode == 1, done.stderr      # not a Raspberry Pi
        assert f'{len(cfg["watch"])}개' in done.stdout


@needs_ros
def test_launch_file_runs_the_agent_and_reports_failure(bundle, tmp_path):
    """Overlay made of source files, so the shared install/ is not used or changed."""
    prefix, _ = install(bundle)
    program = prefix / 'lib/robot_mission/device_agent'
    program.write_text('#!/usr/bin/python3\nimport sys\n'
                       'from robot_mission.device_monitor import agent_main\n'
                       'sys.exit(agent_main())\n')
    program.chmod(0o755)
    launch = REPO / 'src/robot_mission/launch/device_agent.launch.py'
    script = ('export AMENT_PREFIX_PATH="$1:$AMENT_PREFIX_PATH" PYTHONPATH="$1/lib:$PYTHONPATH"; '
              'exec ros2 launch "$2" device_id:="$3"')
    command, env = ros_shell(script, prefix, launch, 'sub-pi', ROS_LOG_DIR=str(tmp_path / 'ros'))
    log = tmp_path / 'launch.log'
    with log.open('w') as stream:
        proc = subprocess.Popen(command, env=env, stdout=stream, stderr=subprocess.STDOUT)
    try:
        check_answers(probe(prefix / 'lib'), 'sub-pi')
        proc.send_signal(signal.SIGINT)
        assert proc.wait(15) == 0, log.read_text()
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGTERM)
            time.sleep(3)
            proc.kill()
            proc.wait()
    command[-1] = 'nobody'
    assert subprocess.run(command, env=env, capture_output=True, timeout=30).returncode != 0
    program.write_text('#!/bin/sh\nexit 0\n')
    command[-1] = 'sub-pi'
    assert subprocess.run(command, env=env, capture_output=True, timeout=30).returncode != 0
