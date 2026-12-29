#!/usr/bin/env python3
"""
P0 시험용 가짜 UTP(Pi 5 ↔ Pi 4) 단절 중계. **Gazebo 전용, 실물에서 쓰지 않는다.**

C 가 시험을 위해 임의로 만든 것이며 다른 파트와 합의한 이름·값이 아니다 (토픽 /p0/*, 시간 모두).

    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    python3 tools/c_link_eval/p0_link.py

Nav2 쪽(Pi 4 라고 치는 쪽)만 이름을 바꿔 띄운다. nav.launch.py 를 부르는 쪽의 GroupAction 맨 앞에
NAV_REMAPS 를 SetRemap 으로 넣는다. 속도는 'cmd_vel' 이 아니라 'cmd_vel_smoothed' 를 바꿔야 한다:
velocity_smoother 의 출력 이름이 그것이고, 'cmd_vel' 을 바꾸면 controller·behavior 의 cmd_vel_nav 연결이
깨진다. sim.launch.py(safety_monitor)와 C 임무 노드는 바꾸지 않는다.

    /p0/nav_cmd_vel → /cmd_vel          연결되고 armed 일 때만 (예외: 아래 sensor_up)
    /odom           → /p0/odom          link_up 과 sensor_up 이 True 일 때만 (armed 와 무관: 선이
                                        이어지면 센서는 바로 온다)
    /ultrasonic     → /p0/ultrasonic    위와 같음
    /p0/link_up   (Bool, 받음)  처음 True. False 면 양방향을 바로 막고 0 속도를 낸다
    /p0/cmd_up    (Bool, 받음)  처음 True. False = 명령 방향(Nav2 → 로봇)만 끊김. 속도는 0 도 넘기지
                                않고, odom·초음파는 계속 넘긴다
    /p0/sensor_up (Bool, 받음)  처음 True. False = 센서 방향(로봇 → Nav2)만 끊김. odom·초음파를 막고,
                                Nav2 의 0 명령만 넘긴다 (0 이 아닌 명령은 막는다)
    /p0/rearm     (Bool, 받음)  True 만 뜻이 있다. 아래 조건이 맞는 순간에 온 것만 받는다
                                (모아 두지 않음)
    /p0/link_ok   (Bool, 10 Hz 냄)  armed 이면 True. 이 노드가 죽으면 끊기므로 받는 쪽도 시한을 둔다

셋 가운데 하나라도 False 가 되면 armed 가 풀리고(안전 쪽) 0 을 낸다. 한 방향만 끊겨도 link_ok 는 False 다.
같은 값이 되풀이되면 아무것도 바꾸지 않는다. sensor_up 만 False 인 동안은 명령 선이 살아 있는 것이므로
Nav2 가 0 을 계속 내면 그대로 /cmd_vel 로 간다 (그동안 safety_monitor 의 Nav2 입력은 끊기지 않는다).
셋이 모두 True 로 돌아오면 rearm 전까지는 예전처럼 0 도 넘기지 않는다.

다시 켜기: 세 값이 모두 True 이고 마지막으로 이어진 뒤 HOLD_SEC 이상 지났고, 그동안 Nav2 의 속도 명령이
없거나 0 이었을 때 온 rearm. 거부 사유: link_down, cmd_down, sensor_down, link_just_up, nav_moving.
막을 때의 0 은 ZERO_BURST 번만 내고 조용히 한다. safety_monitor 는 비상 정지 뒤 Nav2 입력이 '끊겨야'
풀기 때문에, 0 을 계속 내면 비상 정지 해제가 끝나지 않는다.

시작 거부·종료: LOCALHOST 가 아님, /clock 이 흐르지 않음, raspbot_driver(실물 모터)가 보임, /cmd_vel 에 다른
발행자가 있음(이름을 안 바꾼 Nav2 가 중계를 비켜 감). 끝날 때는 0 을 한 번 낸다.

한계: 속도·odom·초음파만 끊는다. 방향별 단절도 이 세 토픽에만 적용된다. Nav2 action,
/mission/heartbeat, /robot/status, /tf 는 끊지 않으므로 전체 UTP
단절이 아니다. 0 을 직접 내므로 A 의 명령 만료 정지(cmd_timeout)를 검증하지 않는다. 다시 띄우면
처음 상태(연결, armed)로 돌아간다: 시험 도중 재시작하지 않는다.
"""
import math
import os
from pathlib import Path
import signal
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src' / 'robot_mission'))

from robot_mission.onboard_control import ros_local_only  # noqa: E402,I100

NAV_CMD, CMD = '/p0/nav_cmd_vel', '/cmd_vel'
LINK_UP, REARM, LINK_OK = '/p0/link_up', '/p0/rearm', '/p0/link_ok'
CMD_UP, SENSOR_UP = '/p0/cmd_up', '/p0/sensor_up'
# Link 의 값 이름: (토픽, 끊겼을 때 rearm 거부 사유, 로그에 쓰는 이름)
FLAGS = {'up': (LINK_UP, 'link_down', '선'),
         'cmd_up': (CMD_UP, 'cmd_down', '명령 방향'),
         'sensor_up': (SENSOR_UP, 'sensor_down', '센서 방향')}
SENSORS = {'/odom': '/p0/odom', '/ultrasonic': '/p0/ultrasonic'}
# nav.launch.py 에만 적용할 이름 바꾸기 (SetRemap 의 src, dst)
NAV_REMAPS = (('cmd_vel_smoothed', NAV_CMD), ('odom', '/p0/odom'),
              ('/ultrasonic', '/p0/ultrasonic'))

# 모두 C 임의, 다른 파트 미합의
TICK_SEC = 0.1
HOLD_SEC = 0.5          # Nav2 가 멈춰 있고 선이 이어져 있어야 하는 시간
ZERO_BURST = 3          # 막힐 때 내는 0 명령 수 (한 틱에 하나)
CLOCK_WAIT_SEC = 20.0   # 시작할 때 /clock 을 기다리는 시간
CLOCK_LOST_SEC = 5.0    # 도는 중 /clock 이 이만큼 안 오면 끝낸다
ZERO_EPS = 1e-6
REAL_NODES = ('raspbot_driver',)


def moving(values):
    """속도 성분 가운데 0 이 아닌 것이 있는가. 숫자가 아니면(NaN) 움직임으로 본다."""
    return any(not abs(v) <= ZERO_EPS for v in values)


class Link:
    """선의 상태. ROS 없음. 시각은 단조 시계의 초이고 부르는 쪽이 준다."""

    def __init__(self, now):
        self.up, self.armed = True, True
        self.cmd_up = self.sensor_up = True     # 방향별 단절 (False = 그 방향만 끊김)
        self._up_since = now        # 마지막으로 (어느 방향이든) 이어진 시각
        self._moved = -math.inf     # Nav2 가 0 이 아닌 속도를 마지막으로 낸 시각
        self._zeros = 0             # 아직 낼 0 명령 수

    def set(self, name, value, now):
        """FLAGS 의 값 하나 (up | cmd_up | sensor_up). 막혀서 지금 0 을 내야 하면 True."""
        if name not in FLAGS:
            raise ValueError(name)
        if value is getattr(self, name):
            return False            # 되풀이된 값은 아무것도 바꾸지 않는다
        setattr(self, name, value)
        if value:
            self._up_since = now    # 이어져도 armed 는 그대로 False
            return False
        self.armed = False          # 한 방향만 끊겨도 푼다 (안전 쪽)
        self._zeros = ZERO_BURST
        return self.take_zero()

    def set_up(self, up, now):
        """/p0/link_up 하나. 막혀서 지금 0 을 내야 하면 True."""
        return self.set('up', up, now)

    def sensors(self):
        """odom·초음파를 Nav2 쪽으로 넘겨도 되는가 (armed 와 무관)."""
        return self.up and self.sensor_up

    def nav(self, values, now):
        """Nav2 속도 하나. 로봇으로 넘겨도 되면 True."""
        if moving(values):
            self._moved = now
        if not all(math.isfinite(v) for v in values):
            return False
        if self.armed:
            return True
        # 센서 방향만 끊긴 동안: 명령 선은 살아 있으므로 Nav2 의 0 명령은 넘긴다
        return self.up and self.cmd_up and not self.sensor_up and not moving(values)

    def rearm(self, value, now):
        """/p0/rearm 하나. ('' 이면 armed, 아니면 거부 사유)."""
        if value is not True:
            return 'not_true'
        if self.armed:
            return 'already_armed'
        for name, (_, refused, _) in FLAGS.items():
            if not getattr(self, name):
                return refused
        if now - self._up_since < HOLD_SEC:
            return 'link_just_up'
        if now - self._moved < HOLD_SEC:
            return 'nav_moving'
        self.armed, self._zeros = True, 0
        return ''

    def take_zero(self):
        """이번에 0 명령을 내야 하면 True."""
        if self._zeros <= 0:
            return False
        self._zeros -= 1
        return True


class ClockWatch:
    """/clock 이 앞으로 흐르는가. ROS 없음."""

    def __init__(self):
        self.seen = self._stamp = None
        self.running = False

    def on_clock(self, stamp_ns, now):
        self.running = self.running or (self._stamp is not None and stamp_ns > self._stamp)
        self._stamp, self.seen = stamp_ns, now

    def lost(self, now):
        return self.seen is None or now - self.seen > CLOCK_LOST_SEC


def graph_problem(node_names, cmd_publishers):
    """계속 돌면 안 되는 ROS 그래프이면 사유, 아니면 ''. cmd_publishers 는 이 노드 것을 포함한 수."""
    real = [name for name in node_names if name in REAL_NODES]
    if real:
        return f'실물 모터 노드가 보임: {real}'
    if cmd_publishers > 1:
        return f'{CMD} 에 다른 발행자가 있음 (Nav2 이름 바꾸기 확인: {NAV_REMAPS[0]})'
    return ''


def _nodes(node):
    return [name for name, _ in node.get_node_names_and_namespaces()]


def wait_for_simulation(node, clock, spin_once):
    """/clock 이 흐를 때까지 기다린다. 시뮬레이션이 아니면 RuntimeError. /cmd_vel 발행기를 만들기 전이다."""
    end = time.monotonic() + CLOCK_WAIT_SEC
    while not clock.running:
        if time.monotonic() >= end:
            raise RuntimeError('/clock 이 흐르지 않음: Gazebo 시뮬레이션에서만 쓴다')
        spin_once(node, timeout_sec=0.2)
    problem = graph_problem(_nodes(node), node.count_publishers(CMD) + 1)
    if problem:
        raise RuntimeError(problem)


def run(node, clock, spin_once):
    """중계를 만들고 돈다. 문제가 생기면 0 을 내고 RuntimeError."""
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.clock import Clock, ClockType
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Bool

    link, log = Link(time.monotonic()), node.get_logger()
    cmd = node.create_publisher(Twist, CMD, 10)
    ok = node.create_publisher(Bool, LINK_OK, 10)
    problems = []

    def on_nav(msg):
        values = (msg.linear.x, msg.linear.y, msg.linear.z,
                  msg.angular.x, msg.angular.y, msg.angular.z)
        if link.nav(values, time.monotonic()):
            cmd.publish(msg)

    def report():
        ok.publish(Bool(data=link.armed))

    def on_flag(name):
        label = FLAGS[name][2]

        def handle(msg):
            before = getattr(link, name)
            if link.set(name, msg.data is True, time.monotonic()):
                cmd.publish(Twist())
            if getattr(link, name) is not before:
                log.warning(f'{label} 이어짐: rearm 을 기다림' if getattr(link, name)
                            else f'{label} 끊김: armed 를 풀고 0 을 냄')
                report()
        return handle

    def on_rearm(msg):
        refused = link.rearm(msg.data, time.monotonic())
        log.warning(f'rearm 거부: {refused}' if refused else 'rearm: 속도를 다시 넘김')
        report()

    def tick():
        if link.take_zero():
            cmd.publish(Twist())
        report()

    def check():
        problem = ('/clock 이 끊김' if clock.lost(time.monotonic())
                   else graph_problem(_nodes(node), node.count_publishers(CMD)))
        if problem:
            problems.append(problem)

    # 깊이 1: 밀린 옛 속도를 뒤늦게 넘기지 않는다
    node.create_subscription(Twist, NAV_CMD, on_nav, 1)
    for name, (topic, _, _) in FLAGS.items():
        node.create_subscription(Bool, topic, on_flag(name), 10)
    node.create_subscription(Bool, REARM, on_rearm, 10)
    for (source, target), kind in zip(SENSORS.items(), (Odometry, LaserScan)):
        out = node.create_publisher(kind, target, 10)
        node.create_subscription(
            kind, source, lambda msg, out=out: out.publish(msg) if link.sensors() else None,
            qos_profile_sensor_data)
    steady = Clock(clock_type=ClockType.STEADY_TIME)    # 시뮬레이션이 멈춰도 돈다
    node.create_timer(TICK_SEC, tick, clock=steady)
    node.create_timer(1.0, check, clock=steady)
    log.warning(f'P0 가짜 UTP 중계 시작 (Gazebo 전용, C 임의). Nav2 이름 바꾸기: {NAV_REMAPS}')
    try:
        while not problems:
            spin_once(node, timeout_sec=0.2)
        raise RuntimeError(problems[0])
    finally:
        cmd.publish(Twist())
        ok.publish(Bool(data=False))


def _interrupt(*_):
    raise KeyboardInterrupt


def main():
    if not ros_local_only(os.environ):
        print('p0_link: ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST 가 필요함 (DDS 설정 변수도 없어야 함)',
              file=sys.stderr)
        return 2
    import rclpy
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from rosgraph_msgs.msg import Clock

    # 신호를 직접 받는다: 끝날 때 0 을 낸 뒤에 ROS 를 닫는다
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _interrupt)
    signal.signal(signal.SIGTERM, _interrupt)
    node, code = None, 0
    try:
        node = rclpy.create_node(
            'p0_link', parameter_overrides=[Parameter('use_sim_time', value=True)])
        clock = ClockWatch()
        node.create_subscription(
            Clock, '/clock',
            lambda m: clock.on_clock(m.clock.sec * 10**9 + m.clock.nanosec, time.monotonic()),
            qos_profile_sensor_data)
        wait_for_simulation(node, clock, rclpy.spin_once)
        run(node, clock, rclpy.spin_once)
    except KeyboardInterrupt:
        pass
    except RuntimeError as error:
        print(f'p0_link: {error}', file=sys.stderr)
        code = 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
