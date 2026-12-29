#!/usr/bin/env python3
"""
Gazebo 전용 가상 장비 응답기: AMR 1대의 robot-pi·sub-pi 와 고정 CCTV cctv-pi 를 PC 한 대에서 흉내 낸다.

C 임의, 다른 파트 미합의. 실물 장비 상태가 아니다. ONLINE 은 주행 허가나 실물 연결 증거가 아니다.

하는 일
- 기존 장비 조회 규약(robot_mission.device_identity·device_registry)을 그대로 쓴다.
    /mission/devices/request (받음) → /mission/devices/report (역할마다 한 건) → /mission/devices/status
- 역할마다 따로 구독해, 직전 조회 뒤 실제로 받은 메시지 수(rx)를 센다. 첫 조회는 null(관측 시작)이다.
  본문은 풀지도 저장하지도 않는다. 이동·정지 등 제어 토픽은 구독만 하고 아무것도 발행하지 않는다.
- CCTV 는 Gazebo 가 내는 raw 영상 /cctv/image_raw (sensor_msgs/Image) 를 센다.

실물과 섞이지 않게 막는 것 (하나라도 어긋나면 시작하지 않거나 답하지 않는다)
- --gazebo 를 직접 적어야 시작한다.
- ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST 이고 DDS 우회 변수가 없어야 시작한다.
- 앞으로 가는 /clock 이 최근 CLOCK_TIMEOUT 초 안에 있어야 답한다. Gazebo 를 멈추면 OFFLINE 이 된다.
- 보드·부팅 ID, 기종, 호스트명은 가짜 값이다. 이 PC 나 Pi 의 장치 파일, devices.json 은 읽지 않는다.
  CPU·메모리·온도·가동 시간은 재지 않으므로 null 이다.

사용 (Gazebo 를 LOCALHOST 범위로 띄운 뒤, 같은 ROS_DOMAIN_ID 의 다른 터미널에서)
    source /opt/ros/jazzy/setup.bash && source install/setup.bash
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    python3 tools/c_link_eval/p0_devices.py --gazebo
    ros2 topic echo /mission/devices/status --once      # 다른 터미널. 행마다 simulated: true

--no-monitor 는 응답기만 띄운다. 기존 `ros2 run robot_mission device_monitor` 로는 가상 robot-pi·sub-pi 만
보인다: 기존 규약의 SIGNALS 에 raw /cctv/image_raw 가 없어 cctv-pi 보고가 버려진다. 그래서 기본은 내장 조회기다.
내장 조회기와 device_monitor, 실물 device_agent 를 함께 띄우지 않는다 (rx 집계 구간이 나뉘거나 DUPLICATE).
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import time
import uuid

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src' / 'robot_mission'))

from robot_mission.device_identity import (  # noqa: E402,I100
    REPORT, REQUEST, SIGNALS, STATUS, TOKEN)
from robot_mission.device_registry import PERIOD, Registry, TIMEOUT  # noqa: E402
from robot_mission.onboard_control import DDS_OVERRIDES, ros_local_only  # noqa: E402

RAW_CCTV = '/cctv/image_raw'
# 기존 규약이 아는 CCTV 이름. 내장 조회기가 형식 검사를 다시 쓰려고 안에서만 바꿔 부른다.
KNOWN_CCTV = '/cctv/image_raw/compressed'
TYPES = {**SIGNALS, RAW_CCTV: 'sensor_msgs/msg/Image'}
LATCHED = ('/tf_static', '/navigate_to_pose/_action/status')
CLOCK_TIMEOUT = 2.0     # 초, 단조 시계. C 임의
SIM_HOST = 'gazebo-simulated'


def fake_id(kind, name):
    """이름으로만 만드는 가짜 32자리 ID. 실제 장치에서 온 값이 아니다."""
    return hashlib.sha256(f'p0-gazebo-simulated:{kind}:{name}'.encode()).hexdigest()[:32]


def _role(name, role, model, robot, camera, watch):
    return {'role': role, 'model_prefix': model, 'robot_id': robot, 'camera_id': camera,
            'board_id': fake_id('board', name), 'watch': list(watch)}


# 관측 토픽은 src/robot_mission/config/devices.json 의 역할 구분과 같고, CCTV 만 raw 다.
ROLES = {
    'robot-pi': _role('robot-pi', 'sensors_motor_safety', 'Raspberry Pi 5', 'r1',
                      'raspbot_cam_0', (
                          '/cmd_vel', '/cmd_vel_teleop', '/cmd_vel_safe', '/safety/estop',
                          '/safety/stop_reason', '/ultrasonic', '/battery_state', '/tf',
                          '/tf_static', '/navigate_to_pose/_action/status')),
    'sub-pi': _role('sub-pi', 'navigation', 'Raspberry Pi 4', 'r1', None, (
        '/odom', '/tf', '/tf_static', '/ultrasonic', '/mission/heartbeat', '/cmd_vel_nav')),
    'cctv-pi': _role('cctv-pi', 'fixed_cctv', 'Raspberry Pi 4', None, 'cctv_0', (RAW_CCTV,)),
}


def start_problems(gazebo, environ):
    """시작하면 안 되는 이유. 없으면 []."""
    out = [] if gazebo else ['--gazebo 가 필요하다 (Gazebo 전용, 실물 금지)']
    if not ros_local_only(environ):
        out.append('ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST 이고 다음 변수가 모두 비어 있어야 한다: '
                   + ', '.join(DDS_OVERRIDES))
    return out


class SimClock:
    """시뮬레이션 시계가 지금 앞으로 가고 있는가."""

    def __init__(self):
        self.stamp = self.moved = None

    def on_clock(self, stamp_ns, mono):
        if self.stamp is not None and stamp_ns > self.stamp:
            self.moved = mono
        self.stamp = stamp_ns       # 되감김(월드 초기화)은 다음 전진부터 다시 센다

    def live(self, mono):
        return self.moved is not None and 0 <= mono - self.moved < CLOCK_TIMEOUT


class Counts:
    """조회 사이에 받은 건수. 조회가 TIMEOUT 넘게 없으면 구독을 닫는다 (기존 SignalWatch 와 같은 뜻)."""

    def __init__(self, topics, subscribe, unsubscribe):
        self.topics, self._subscribe, self._unsubscribe = topics, subscribe, unsubscribe
        self.subs, self.counts, self.last = [], {}, None

    def count(self, topic):
        if self.counts.get(topic) is None:
            self.counts[topic] = 0
        self.counts[topic] += 1

    def expire(self, mono):
        if self.last is not None and mono - self.last >= TIMEOUT:
            for sub in self.subs:
                self._unsubscribe(sub)
            self.subs, self.last = [], None

    def sample(self, mono):
        """새 관측 구간이면 모두 null, 아니면 직전 조회 뒤의 건수."""
        self.expire(mono)
        if self.last is None:
            self.subs = [self._subscribe(topic, lambda _raw, t=topic: self.count(t))
                         for topic in self.topics]
            result = dict.fromkeys(self.topics)
        else:
            result = self.counts
        self.last, self.counts = mono, dict.fromkeys(self.topics, 0)
        return result


class SimAgent:
    """가상 장비 하나. 새 조회에만 한 번 답한다."""

    def __init__(self, name, counts):
        self.name, self.counts = name, counts
        self.instance, self.boot = uuid.uuid4().hex, f'simulated-{uuid.uuid4().hex}'
        self.last_request = None

    def respond(self, request, mono, clock_live):
        """보고 dict. 형식이 틀리거나 이미 답했거나 시뮬레이션 시계가 멎었으면 None."""
        if not clock_live or not TOKEN.fullmatch(request) or request == self.last_request:
            return None
        self.last_request = request
        cfg = ROLES[self.name]
        return {
            'request': request, 'device_id': self.name, 'instance': self.instance,
            'hardware_model': cfg['model_prefix'] + ' (SIMULATED)', 'hostname': SIM_HOST,
            'boot_id': self.boot, 'board_id': cfg['board_id'],
            'temperature_c': None, 'cpu_percent': None, 'memory_percent': None,
            'uptime_sec': None, 'rx': self.counts.sample(mono)}


def _rename(items, old, new):
    return {new if k == old else k: v for k, v in items.items()}


class SimMonitor:
    """기존 Registry 로 상태를 정한다. 가상 응답기가 아닌 보고는 받지 않는다."""

    def __init__(self, clock=time.monotonic):
        self.registry = Registry({
            name: cfg | {'watch': [KNOWN_CCTV if t == RAW_CCTV else t for t in cfg['watch']]}
            for name, cfg in ROLES.items()}, clock)

    def poll(self):
        return self.registry.poll()

    def accept(self, raw):
        if len(raw) > 2048:
            return False
        try:
            msg = json.loads(raw)
        except (ValueError, RecursionError):
            return False
        if not isinstance(msg, dict) or msg.get('hostname') != SIM_HOST:
            return False
        rx = msg.get('rx')
        if not isinstance(rx, dict) or KNOWN_CCTV in rx:
            return False        # 압축 토픽 건수를 raw 건수로 잘못 보이지 않게 한다
        msg['rx'] = _rename(rx, RAW_CCTV, KNOWN_CCTV)
        return self.registry.accept(json.dumps(msg))

    def snapshot(self):
        rows = self.registry.snapshot()
        for name, row in rows.items():
            row['simulated'], row['watch'] = True, list(ROLES[name]['watch'])
            if row['report']:
                row['report']['rx'] = _rename(row['report']['rx'], KNOWN_CCTV, RAW_CCTV)
        return rows


def line(name, row):
    """사람이 읽는 한 줄."""
    head = f'[가상] {row["robot_id"] or "CCTV"}/{name} ({row["role"]}) [{row["state"]}]'
    if not row['report']:
        return head + ' 수신 정보 없음'
    return ' | '.join([head] + [
        f'{topic} ' + ('관측 시작' if n is None else f'{n}건')
        for topic, n in row['report']['rx'].items()])


def configure(node, monitor=True, now=time.monotonic):
    """노드에 가상 응답기 셋과 (선택) 내장 조회기를 붙인다."""
    from rclpy.clock import Clock, ClockType
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock as ClockMsg
    from rosidl_runtime_py.utilities import get_message
    from std_msgs.msg import String

    clock, steady = SimClock(), Clock(clock_type=ClockType.STEADY_TIME)

    def subscribe(topic, callback):
        qos = (QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
               if topic in LATCHED else qos_profile_sensor_data)
        return node.create_subscription(get_message(TYPES[topic]), topic, callback, qos, raw=True)

    agents = [SimAgent(name, Counts(cfg['watch'], subscribe, node.destroy_subscription))
              for name, cfg in ROLES.items()]
    report = node.create_publisher(String, REPORT, 10)

    def answer(msg):
        mono = now()
        live = clock.live(mono)
        for agent in agents:
            data = agent.respond(msg.data, mono, live)
            if data is not None:
                report.publish(String(data=json.dumps(data, allow_nan=False)))

    def expire():
        for agent in agents:
            agent.counts.expire(now())

    node.create_subscription(
        ClockMsg, '/clock',
        lambda m: clock.on_clock(m.clock.sec * 10**9 + m.clock.nanosec, now()),
        qos_profile_sensor_data)
    node.create_subscription(String, REQUEST, answer, 1)
    node.create_timer(1.0, expire, clock=steady)
    node.get_logger().warning(
        'Gazebo 전용 가상 장비 3개(robot-pi, sub-pi, cctv-pi). 실물 상태가 아님. /clock 이 가야 응답한다')
    if not monitor:
        return
    registry, shown = SimMonitor(now), {}
    request = node.create_publisher(String, REQUEST, 1)
    status = node.create_publisher(String, STATUS, 1)

    def show():
        rows = registry.snapshot()
        status.publish(String(data=json.dumps(rows, allow_nan=False, ensure_ascii=False)))
        for name, row in rows.items():
            text = line(name, row)
            if shown.get(name) != text:
                shown[name] = text
                node.get_logger().info(text)

    def poll():
        show()
        request.publish(String(data=registry.poll()))

    def receive(msg):
        if registry.accept(msg.data):
            show()

    node.create_subscription(String, REPORT, receive, 32)
    node.create_timer(PERIOD, poll, clock=steady)


def main(argv=None):
    ap = argparse.ArgumentParser(description='Gazebo 전용 가상 장비 응답기 (실물 금지, C 임의)')
    ap.add_argument('--gazebo', action='store_true', help='Gazebo 시험임을 확인 (필수)')
    ap.add_argument('--no-monitor', action='store_true', help='내장 조회기 없이 응답기만')
    args = ap.parse_args(argv)
    problems = start_problems(args.gazebo, os.environ)
    if problems:
        for problem in problems:
            print(f'시작 거부: {problem}', file=sys.stderr)
        return 2
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    rclpy.init(args=[])
    node = None
    try:
        node = Node('c_p0_sim_devices')
        configure(node, not args.no_monitor)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
