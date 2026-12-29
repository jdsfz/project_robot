"""Explicit device polling, with read-only signal observation on the responding Pi."""
import json
import time
from functools import partial
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data

from robot_mission.device_identity import Device, REPORT, REQUEST, SIGNALS, STATUS, load_inventory
from robot_mission.device_registry import PERIOD, Registry, TIMEOUT

from rosidl_runtime_py.utilities import get_message

from std_msgs.msg import String


def inventory(node):
    """Resolve the installed default or an explicitly supplied local file."""
    default = Path(get_package_share_directory('robot_mission')) / 'config/devices.json'
    return load_inventory(node.declare_parameter('devices_file', str(default)).value)


def packet(data):
    """Encode one ROS string message."""
    return String(data=json.dumps(data, allow_nan=False, ensure_ascii=False))


class SignalWatch:
    """Count raw callbacks only between polls. Do not store messages or images."""

    def __init__(self, node, topics):
        """Defer creating subscriptions until the first valid request."""
        self.node = node
        self.topics = topics
        self.subs = []
        self.counts = {}
        self.last = None
        self.timer = None

    def count(self, topic, _raw):
        """Record receipt without decoding the message."""
        self.counts[topic] += 1

    def expire(self):
        """Release observers after the monitor stops polling."""
        if self.last is not None and time.monotonic() - self.last >= TIMEOUT:
            for sub in self.subs:
                self.node.destroy_subscription(sub)
            self.subs.clear()
            self.last = None
            self.timer.cancel()

    def sample(self):
        """Return null for a new window and zero only after observing an interval."""
        self.expire()
        if self.last is None:
            for topic in self.topics:
                qos = qos_profile_sensor_data
                if topic in ('/tf_static', '/navigate_to_pose/_action/status'):
                    # Late-joining observers may receive the publisher's retained state.
                    qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
                self.subs.append(self.node.create_subscription(
                    get_message(SIGNALS[topic]), topic, partial(self.count, topic),
                    qos, raw=True))
            if self.timer is None:
                self.timer = self.node.create_timer(
                    1.0, self.expire, clock=Clock(clock_type=ClockType.STEADY_TIME))
            else:
                self.timer.reset()
            self.counts = dict.fromkeys(self.topics)
        self.last = time.monotonic()
        counts, self.counts = self.counts, dict.fromkeys(self.topics, 0)
        return counts


def configure_agent(node):
    """Wait silently for C polls. Never publish periodic unsolicited data."""
    name = node.declare_parameter('device_id', '').value
    devices = inventory(node)
    device = Device(devices, name)
    watch = SignalWatch(node, devices[device.name].get('watch', []))
    publisher = node.create_publisher(String, REPORT, 10)

    def answer(msg):
        report = device.respond(msg.data)
        if report is not None:
            report['rx'] = watch.sample()
            publisher.publish(packet(report))

    node.create_subscription(String, REQUEST, answer, 1)
    node.get_logger().info(f'{device.name} ({device.model}) C 조회 대기 중')


def signal_line(name, row):
    """Display measured topics separately from the device assignment."""
    report = row['report']
    label = f'{row["robot_id"] or "CCTV"}/{name} ({row["role"]}) [{row["state"]}]'
    if not report:
        return f'{label} 수신 정보 없음'
    model = report['hardware_model'] or '모델 미확인'
    parts = [f'{label} {model}', f'{REQUEST} 수신']
    if 'board_id' not in row:
        parts.append(f'보드 미등록 ({report["board_id"] or "ID 없음"})')
    if row['state'] != 'ONLINE':
        return ' | '.join(parts + ['등록 정보 확인 필요 · 신호 집계 표시 보류'])
    if 'rx' not in report:
        parts.append('신호별 집계 미지원')
    else:
        for topic, count in report['rx'].items():
            label = '관측 시작' if count is None else f'{count}건'
            parts.append(f'{topic} {label}')
    return ' | '.join(parts)


def configure_monitor(node):
    """Poll while the user runs this node and expose the aggregate as JSON."""
    registry = Registry(inventory(node))
    request = node.create_publisher(String, REQUEST, 1)
    status = node.create_publisher(String, STATUS, 1)
    previous = {}

    def show():
        rows = registry.snapshot()
        status.publish(packet(rows))
        for name, row in rows.items():
            state, report = row['state'], row['report']
            if previous.get(name) == (state, report):
                continue
            previous[name] = state, report
            node.get_logger().info(signal_line(name, row))

    def poll():
        show()
        request.publish(String(data=registry.poll()))

    def receive(msg):
        if registry.accept(msg.data):
            show()

    node.create_subscription(String, REPORT, receive, 32)
    node.create_timer(PERIOD, poll, clock=Clock(clock_type=ClockType.STEADY_TIME))
    poll()


def run(name, configure, args):
    """Create ROS resources only from an explicit CLI entry point."""
    rclpy.init(args=args)
    node = None
    try:
        node = Node(name)
        configure(node)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (OSError, ValueError) as error:
        if node:
            node.get_logger().error(str(error))
        return 2
    finally:
        if node:
            node.destroy_node()
        rclpy.try_shutdown()
    return 0


def agent_main(args=None):
    """Run on the reporting device."""
    return run('c_device_agent', configure_agent, args)


def monitor_main(args=None):
    """Run on the C computer."""
    return run('c_device_monitor', configure_monitor, args)
