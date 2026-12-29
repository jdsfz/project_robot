"""Offline device tests. No rclpy.init(), network, local sensors or physical Pi."""
import json
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from robot_mission.device_identity import Device, REPORT, REQUEST, STATUS, load_inventory
from robot_mission.device_registry import PERIOD, Registry, TIMEOUT


@pytest.fixture
def devices():
    return load_inventory(Path(__file__).parents[1] / 'config/devices.json')


def fake_pi(root, devices, model='Raspberry Pi 5 Model B Rev 1.0', name=''):
    for path, content in [('proc/device-tree/model', model + '\x00'),
                          ('proc/sys/kernel/random/boot_id', 'boot-A'),
                          ('proc/uptime', '91.50 2.0'),
                          ('sys/class/thermal/thermal_zone0/temp', '47850')]:
        file = root / path
        file.parent.mkdir(exist_ok=True, parents=True)
        file.write_text(content)
    metrics = Mock()
    metrics.cpu_percent.return_value = 23.5
    metrics.virtual_memory.return_value.percent = 40
    return Device(devices, name, root, metrics, lambda: 'fake-pi')


def test_model_selection_and_missing_sensors(tmp_path, devices):
    pi = fake_pi(tmp_path, devices, 'Raspberry Pi 4 Model B Rev 1.5', 'cctv-pi')
    assert pi.name == 'cctv-pi'
    assert pi.respond('') is None
    report = pi.respond('1' * 32)
    assert report['temperature_c'] == pytest.approx(47.85, abs=.06)
    assert report['uptime_sec'] == 91.5
    assert report['memory_percent'] == 40
    assert report['cpu_percent'] == 23.5
    assert pi.respond('1' * 32) is None
    (tmp_path / 'sys/class/thermal/thermal_zone0/temp').write_text('n/a')
    pi.metrics.cpu_percent.side_effect = OSError()
    report = pi.respond('2' * 32)
    assert report['temperature_c'] is None and report['cpu_percent'] is None


def test_ambiguous_selection_requires_an_assignment(tmp_path, devices):
    with pytest.raises(ValueError, match='sub-pi, cctv-pi'):
        fake_pi(tmp_path, devices, 'Raspberry Pi 4 Model B')
    with pytest.raises(ValueError):
        fake_pi(tmp_path, devices, 'Raspberry Pi 400')
    devices['robot_02'] = devices['robot-pi']
    with pytest.raises(ValueError):
        fake_pi(tmp_path, devices)
    assert fake_pi(tmp_path, devices, name='robot_02').name == 'robot_02'
    with pytest.raises(ValueError):
        fake_pi(tmp_path, devices, name='unknown')


@pytest.mark.parametrize('model, state', [
    ('', 'UNKNOWN_MODEL'), ('Raspberry Pi 4 Model B', 'MODEL_MISMATCH'),
    ('Raspberry Pi 5', 'ONLINE')])
def test_compare_actual_model_with_inventory(tmp_path, devices, model, state):
    pi = fake_pi(tmp_path, devices, model, 'robot-pi')
    c = Registry(devices)
    assert c.accept(json.dumps(pi.respond(c.poll())))
    assert c.snapshot()['robot-pi']['state'] == state


def test_expiry_and_reboot(tmp_path, devices):
    pi = fake_pi(tmp_path, devices)
    now = 10.0
    c = Registry(devices, lambda: now)
    assert c.snapshot()['robot-pi']['state'] == 'WAITING'
    raw = json.dumps(pi.respond(c.poll()))
    assert c.accept(raw)
    assert not c.accept(raw)
    now += TIMEOUT
    assert all(s['state'] == 'OFFLINE' and s['report'] is None
               for s in c.snapshot().values())
    assert not c.accept(raw)
    pi.boot = 'boot-B'
    assert c.accept(json.dumps(pi.respond(c.poll())))
    assert c.snapshot()['robot-pi']['boot_changes'] == 1
    assert c.snapshot()['robot-pi']['state'] == 'ONLINE'


def test_duplicate_and_recovery(tmp_path, devices):
    now = 0
    c = Registry(devices, lambda: now)
    a, b = fake_pi(tmp_path, devices), fake_pi(tmp_path, devices)
    token = c.poll()
    for device in (a, b):
        assert c.accept(json.dumps(device.respond(token)))
    row = c.snapshot()['robot-pi']
    assert row['state'] == 'DUPLICATE' and row['report'] is None
    now += PERIOD
    assert c.accept(json.dumps(a.respond(c.poll())))
    now = TIMEOUT
    assert c.snapshot()['robot-pi']['state'] == 'ONLINE'


def test_invalid_reports_and_late_packets(tmp_path, devices):
    now = 0
    c = Registry(devices, lambda: now)
    pi = fake_pi(tmp_path, devices)
    old = pi.respond(c.poll())
    msg = pi.respond(c.poll())
    for raw in ('[', '{}', '[]', 'a' * 2049, json.dumps(old)):
        assert not c.accept(raw)
    for change in ({'cpu_percent': True}, {'memory_percent': 125}, {'hostname': 'a\nb'},
                   {'temperature_c': float('nan')}, {'extra': 5}, {'device_id': 'other'}):
        assert not c.accept(json.dumps(dict(msg, **change)))
    now += PERIOD
    assert not c.accept(json.dumps(msg))
    assert c.snapshot()['robot-pi']['state'] == 'WAITING'


class Bus:
    """Deliver String messages in memory without creating a ROS participant."""

    def __init__(self):
        self.messages = []
        self.handlers = {}
        self.node = Mock()
        self.node.create_publisher.side_effect = self.publisher
        self.node.create_subscription.side_effect = self.subscribe

    def subscribe(self, kind, topic, callback, depth, **kwargs):
        self.handlers.setdefault(topic, []).append(callback)

    def publisher(self, kind, topic, depth):
        def send(msg):
            self.messages.append((topic, msg.data))
            for handler in self.handlers.get(topic, []):
                handler(msg)
        return SimpleNamespace(publish=send)


def test_only_explicit_polls_generate_reports(tmp_path, devices, monkeypatch):
    from robot_mission import device_monitor as m
    bus = Bus()
    monkeypatch.setattr(m, 'inventory', lambda node: devices)
    monkeypatch.setattr(m, 'Clock', Mock())
    for name, cfg in devices.items():
        pi = fake_pi(tmp_path, devices, cfg['model_prefix'], name)
        monkeypatch.setattr(m, 'Device', Mock(return_value=pi))
        m.configure_agent(bus.node)
    assert bus.messages == []
    assert not bus.node.create_timer.called
    m.configure_monitor(bus.node)
    assert [topic for topic, _ in bus.messages].count(REPORT) == 3
    assert {topic for topic, _ in bus.messages} == {REQUEST, REPORT, STATUS}
    assert bus.messages[-1][0] == STATUS
    assert all(r['state'] == 'ONLINE' for r in json.loads(bus.messages[-1][1]).values())
    bus.handlers['/mission/heartbeat'][0](b'beat')
    bus.handlers['/mission/heartbeat'][0](b'beat')
    bus.handlers['/cmd_vel'][0](b'command')
    bus.handlers['/odom'][0](b'pose')
    bus.handlers['/navigate_to_pose/_action/status'][0](b'goal status')
    bus.handlers['/cctv/image_raw/compressed'][0](b'frame')
    bus.node.create_timer.call_args_list[0].args[1]()
    assert [topic for topic, _ in bus.messages].count(REPORT) == 6
    rows = json.loads(bus.messages[-1][1])
    assert rows['robot-pi']['robot_id'] == rows['sub-pi']['robot_id'] == 'r1'
    assert rows['sub-pi']['camera_id'] is None and rows['cctv-pi']['robot_id'] is None
    assert rows['sub-pi']['report']['rx']['/mission/heartbeat'] == 2
    assert rows['sub-pi']['report']['rx']['/odom'] == 1
    assert rows['robot-pi']['report']['rx']['/navigate_to_pose/_action/status'] == 1
    assert rows['robot-pi']['report']['rx']['/safety/estop'] == 0
    assert rows['cctv-pi']['report']['rx'] == {'/cctv/image_raw/compressed': 1}
    line = m.signal_line('robot-pi', rows['robot-pi'])
    assert 'Raspberry Pi 5' in line and '/cmd_vel 1건' in line
    assert '/cctv' not in line and '/mission/heartbeat' not in line
    nav = m.signal_line('sub-pi', rows['sub-pi'])
    assert 'r1/sub-pi' in nav and '/mission/heartbeat 2건' in nav and '/cctv' not in nav
    assert 'CCTV/cctv-pi' in m.signal_line('cctv-pi', rows['cctv-pi'])


def test_signal_watch_expires_and_restarts_without_old_counts(monkeypatch):
    from robot_mission import device_monitor as m
    bus = Bus()
    clock = SimpleNamespace(monotonic=Mock(return_value=0))
    monkeypatch.setattr(m, 'time', clock)
    monkeypatch.setattr(m, 'Clock', Mock())
    topic = '/safety/estop'
    watch = m.SignalWatch(bus.node, [topic])
    assert not bus.handlers
    assert watch.sample() == {topic: None}
    bus.handlers[topic][0](b'event')
    assert watch.sample() == {topic: 1}
    assert watch.sample() == {topic: 0}
    bus.handlers[topic][0](b'event')
    clock.monotonic.return_value = TIMEOUT
    watch.expire()
    bus.node.destroy_subscription.assert_called_once()
    watch.timer.cancel.assert_called_once()
    assert watch.sample() == {topic: None}
    assert watch.sample() == {topic: 0}


def test_stable_board_id_and_pinned_registration(tmp_path, devices):
    serial = tmp_path / 'proc/device-tree/serial-number'
    serial.parent.mkdir(parents=True)
    serial.write_text('00001234ABCDEF01\x00')
    a = fake_pi(tmp_path, devices)
    assert a.board_id and '00001234ABCDEF01' not in json.dumps(a.respond('e' * 32))
    devices['robot-pi']['board_id'] = a.board_id
    devices['robot_02'] = dict(devices['robot-pi'], board_id='2' * 32)
    b = fake_pi(tmp_path, devices)
    assert b.name == a.name and b.board_id == a.board_id and b.instance != a.instance
    c = Registry(devices)
    assert c.accept(json.dumps(b.respond(c.poll())))
    assert c.snapshot()['robot-pi']['state'] == 'ONLINE'
    for text, expected in [('123456', 'BOARD_MISMATCH'), ('0000', 'UNKNOWN_BOARD')]:
        serial.write_text(text)
        other = fake_pi(tmp_path, devices, name='robot-pi')
        c = Registry(devices)
        assert c.accept(json.dumps(other.respond(c.poll())))
        assert c.snapshot()['robot-pi']['state'] == expected


@pytest.mark.parametrize('enabled', ['false', 'true'])
def test_monitor_launch_is_opt_in(monkeypatch, enabled):
    import runpy
    import launch.event_handlers as handlers
    import launch_ros.actions as actions
    import launch.actions as launch_actions

    launch = Path(__file__).parents[1] / 'launch/pi_monitor.launch.py'
    pm = runpy.run_path(str(launch))
    fake_node = Mock()
    on_io = Mock()
    monkeypatch.setattr(actions, 'Node', fake_node)
    monkeypatch.setattr(handlers, 'OnProcessIO', on_io)
    monkeypatch.setattr(handlers, 'OnProcessExit', Mock())
    monkeypatch.setattr(launch_actions, 'RegisterEventHandler', Mock())
    monkeypatch.setattr(launch_actions, 'TimerAction', Mock())
    monkeypatch.setattr('ament_index_python.packages.get_package_share_directory',
                        lambda name: '/fake')
    context = SimpleNamespace(launch_configurations=dict(http_port='8080', mission_port='8765',
                              telemetry_port='18766', cctv='false', devices=enabled))
    pm['_launch'](context)
    callback = on_io.call_args.kwargs['on_stdout']
    assert callback(SimpleNamespace(text=b'not ready\n')) is None
    assert fake_node.call_count == 2
    ready = SimpleNamespace(text=b'PI_TELEMETRY_READY 18766\n')
    actions = callback(ready)
    assert len(actions) == (2 if enabled == 'true' else 1)
    assert callback(ready) is None
    names = [call.kwargs['executable'] for call in fake_node.call_args_list]
    assert names.count('device_monitor') == int(enabled == 'true')
    assert 'device_agent' not in names


def test_same_model_boards_and_wrong_assignment(tmp_path, devices):
    model = 'Raspberry Pi 4 Model B'
    serial = tmp_path / 'proc/device-tree/serial-number'
    serial.parent.mkdir(parents=True)
    c = Registry(devices)
    token = c.poll()
    for name, number in [('sub-pi', '12345'), ('cctv-pi', 'abcde')]:
        serial.write_text(number)
        pi = fake_pi(tmp_path, devices, model, name)
        devices[name]['board_id'] = pi.board_id
        assert fake_pi(tmp_path, devices, model).name == name
        assert c.accept(json.dumps(pi.respond(token)))
    assert c.snapshot()['sub-pi']['state'] == c.snapshot()['cctv-pi']['state'] == 'ONLINE'
    with pytest.raises(ValueError, match='cctv-pi'):
        fake_pi(tmp_path, devices, model, 'sub-pi')
    # The monitor can have pins even when the agent's inventory is stale.
    c = Registry(devices)
    wrong = dict(pi.respond(c.poll()), device_id='sub-pi')
    assert c.accept(json.dumps(wrong))
    assert c.snapshot()['sub-pi']['state'] == 'BOARD_MISMATCH'


def test_one_board_claiming_two_roles(tmp_path, devices):
    now = 0
    c = Registry(devices, lambda: now)
    token = c.poll()
    for name in ('sub-pi', 'cctv-pi'):
        pi = fake_pi(tmp_path, devices, 'Raspberry Pi 4', name)
        pi.board_id = 'f' * 32
        assert c.accept(json.dumps(pi.respond(token)))
    for name in ('sub-pi', 'cctv-pi'):
        row = c.snapshot()[name]
        assert row['state'] == 'BOARD_CONFLICT' and row['report'] is None
    now += PERIOD
    assert c.accept(json.dumps(pi.respond(c.poll())))
    now = TIMEOUT
    assert c.snapshot()['cctv-pi']['state'] == 'ONLINE'
    assert c.snapshot()['sub-pi']['state'] == 'OFFLINE'


def test_inventory_rejects_duplicate_assignments(tmp_path, devices):
    path = tmp_path / 'bad.json'
    for name in ('sub-pi', 'cctv-pi'):
        devices[name]['board_id'] = 'a' * 32
    path.write_text(json.dumps(devices))
    with pytest.raises(ValueError, match='board_id'):
        load_inventory(path)
    path.write_text('{"sub-pi": {}, "sub-pi": {}}')
    with pytest.raises(ValueError, match='중복'):
        load_inventory(path)


def test_watch_mismatch_is_not_a_valid_signal_reading(tmp_path, devices):
    from robot_mission.device_monitor import signal_line
    c = Registry(devices)
    pi = fake_pi(tmp_path, devices, 'Raspberry Pi 4', 'sub-pi')
    wrong = dict(pi.respond(c.poll()), rx={'/cctv/image_raw/compressed': 22})
    assert c.accept(json.dumps(wrong))
    row = c.snapshot()['sub-pi']
    assert row['state'] == 'WATCH_MISMATCH'
    assert '22건' not in signal_line('sub-pi', row)
