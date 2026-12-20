"""
안전 계층: 여러 이동 명령 중 하나를 골라 제한한 뒤 로봇으로 보낸다.

입력  /cmd_vel_teleop (수동, 우선)  /cmd_vel (Nav2 자율)  /safety/estop (Bool)  /ultrasonic (LaserScan)
출력  /cmd_vel_safe (Twist, 20 Hz)  /safety/stop_reason (UInt8, 아래 REASON_* 값)

요구사항: A-SAF-01 명령 만료, A-SAF-02 정지 우선, A-SAF-04 수동/자동 배타,
         A-SAF-05 센서 끊기면 자율 정지, A-SAF-07 속도 제한, A-OBS-01 전방 장애물 정지
"""
import math

from geometry_msgs.msg import Twist
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, UInt8

REASON_NONE = 0
REASON_CMD_TIMEOUT = 1
REASON_ESTOP = 2
REASON_OBSTACLE = 3
REASON_SENSOR_LOST = 4


def clamp(v, limit):
    return max(-limit, min(limit, v))


def still_held(now, held, estop, sources, timeout):
    """
    비상 정지를 풀어도 바로 움직이지 않게 붙잡아 둘 입력 이름들 (설계 7장: 자동 재개 금지).

    비상 정지 중에는 모든 입력을 붙잡는다. 풀린 뒤에는 입력이 0 명령을 보내거나
    끊길 때까지(= 사람이 키를 떼거나 Nav2 목표를 취소할 때까지) 계속 붙잡는다.
    sources: {이름: (보낸 시각, (vx, vy, wz)) 또는 None}
    """
    if estop:
        return set(sources)
    return {name for name in held
            if sources[name] is not None and now - sources[name][0] <= timeout
            and any(abs(v) > 1e-6 for v in sources[name][1])}


def decide(now, teleop, nav, estop, front, p):
    """
    ROS 없이 시험할 수 있는 판단 함수.

    teleop, nav: (보낸 시각, (vx, vy, wz)) 또는 None
    front: (받은 시각, 전방 최소 거리 m) 또는 None
    p: 설정값 dict
    반환: ((vx, vy, wz), 정지 사유)
    """
    stop = (0.0, 0.0, 0.0)
    if estop:
        return stop, REASON_ESTOP

    def fresh(src):
        return src is not None and now - src[0] <= p['cmd_timeout']

    if fresh(teleop):
        cmd, manual = teleop[1], True
    elif fresh(nav):
        cmd, manual = nav[1], False
    else:
        latest = max((s for s in (teleop, nav) if s), default=None, key=lambda s: s[0])
        moving = latest is not None and any(abs(v) > 1e-6 for v in latest[1])
        return stop, (REASON_CMD_TIMEOUT if moving else REASON_NONE)

    vx = clamp(cmd[0], p['max_linear'])
    vy = clamp(cmd[1], p['max_linear'])
    wz = clamp(cmd[2], p['max_angular'])

    sensor_ok = front is not None and now - front[0] <= p['sensor_timeout']
    if not sensor_ok and not manual:
        return stop, REASON_SENSOR_LOST  # 자율 주행은 센서 없이 움직이지 않음. 수동은 허용
    if sensor_ok and front[1] < p['stop_distance'] and vx > 0.0:
        return (0.0, vy, wz), REASON_OBSTACLE  # 앞으로만 막고 후진·회전·옆 이동은 허용
    return (vx, vy, wz), REASON_NONE


class SafetyMonitor(Node):
    def __init__(self):
        super().__init__('safety_monitor')
        self.p = {
            'cmd_timeout': self.declare_parameter('cmd_timeout', 0.5).value,
            'sensor_timeout': self.declare_parameter('sensor_timeout', 1.0).value,
            'max_linear': self.declare_parameter('max_linear', 0.2).value,
            'max_angular': self.declare_parameter('max_angular', 1.0).value,
            'stop_distance': self.declare_parameter('stop_distance', 0.15).value,
        }
        self.teleop = self.nav = self.front = None
        self.estop = False
        self.held = set()  # 비상 정지 해제 뒤에도 붙잡아 둔 입력
        self.last_reason = None

        self.create_subscription(Twist, 'cmd_vel_teleop', lambda m: self.on_cmd(m, 'teleop'), 10)
        self.create_subscription(Twist, 'cmd_vel', lambda m: self.on_cmd(m, 'nav'), 10)
        self.create_subscription(Bool, 'safety/estop', self.on_estop, 10)
        self.create_subscription(LaserScan, 'ultrasonic', self.on_scan, 10)
        self.out = self.create_publisher(Twist, 'cmd_vel_safe', 10)
        self.reason_pub = self.create_publisher(UInt8, 'safety/stop_reason', 10)
        # 벽시계가 뒤로 튀면(이 WSL PC는 ~32 s마다 ~1.9 s) 정지 반영이 그만큼 늦음 → 판정·타이머 모두 단조 시계
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.05, self.tick, clock=self.steady)

    def now(self):
        return self.steady.now().nanoseconds * 1e-9

    def on_cmd(self, m, source):
        setattr(self, source, (self.now(), (m.linear.x, m.linear.y, m.angular.z)))

    def on_estop(self, m):
        self.estop = m.data
        msg = '켜짐' if m.data else '해제 (이동 중이던 입력은 0 명령·취소 뒤에 다시 받음)'
        self.get_logger().warn(f'비상 정지 {msg}')

    def on_scan(self, m):
        ranges = [r for r in m.ranges if math.isfinite(r) and m.range_min <= r <= m.range_max]
        self.front = (self.now(), min(ranges, default=math.inf))

    def tick(self):
        now = self.now()
        self.held = still_held(now, self.held, self.estop,
                               {'teleop': self.teleop, 'nav': self.nav}, self.p['cmd_timeout'])
        (vx, vy, wz), reason = decide(
            now, self.teleop, self.nav, self.estop or bool(self.held), self.front, self.p)
        t = Twist()
        t.linear.x, t.linear.y, t.angular.z = vx, vy, wz
        self.out.publish(t)
        self.reason_pub.publish(UInt8(data=reason))
        if reason != self.last_reason:  # A-NFR-03: 정지 사유가 바뀔 때만 기록
            self.get_logger().info(f'정지 사유 {self.last_reason} -> {reason}')
            self.last_reason = reason


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # Ctrl+C 를 직접 받아 정리한 뒤 끝냄
    node = SafetyMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.out.publish(Twist())  # A-SAF-03: 종료할 때 정지 명령 한 번
        node.destroy_node()
        rclpy.shutdown()
