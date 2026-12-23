"""
시뮬레이션용 모의 배터리 (자동 충전 시연용, SAF-08·DEL-10). 실물은 배터리 전압을 읽어 같은 토픽으로 낸다.

움직이면 빨리, 서 있으면 천천히 닳고, 충전 위치(dock) 반경 안에 멈춰 있으면 충전된다.
입력  /cmd_vel_safe (움직임 판단)  TF map→base_link (충전 위치 판정)
출력  /battery_state (sensor_msgs/BatteryState, 1 Hz, percentage 0~1)
"""
import math
import signal
import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import BatteryState
from tf2_ros import Buffer, TransformException, TransformListener


def step(percent, dt_min, moving, at_dock, p):
    """dt_min 분 뒤의 배터리 % 와 충전 중 여부."""
    if at_dock and not moving:
        return min(100.0, percent + p['charge_per_min'] * dt_min), True
    drain = p['move_drain_per_min'] if moving else p['idle_drain_per_min']
    return max(0.0, percent - drain * dt_min), False


class BatterySim(Node):
    def __init__(self):
        super().__init__('battery_sim')
        d = self.declare_parameter
        self.p = {k: d(k, v).value for k, v in {
            'idle_drain_per_min': 0.5, 'move_drain_per_min': 3.0, 'charge_per_min': 20.0,
            'dock_x': -2.0, 'dock_y': -3.455, 'dock_radius': 0.15}.items()}
        self.percent = d('initial_percent', 100.0).value
        self.moving = False
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.create_subscription(Twist, 'cmd_vel_safe', self.on_cmd, 10)
        self.pub = self.create_publisher(BatteryState, 'battery_state', 10)
        # shortcut: 벽시계로 닳게 함(/clock 1 kHz 는 CPU 를 많이 씀). 시뮬을 멈춰도 닳는다, 시연엔 충분
        self.last = time.monotonic()
        # 벽시계가 뒤로 튀어도 1 Hz 유지
        self.create_timer(1.0, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_cmd(self, m):
        self.moving = any(abs(v) > 1e-3 for v in (m.linear.x, m.linear.y, m.angular.z))

    def at_dock(self):
        try:
            t = self.tf.lookup_transform('map', 'base_link', Time()).transform.translation
        except TransformException:
            return False
        return math.hypot(t.x - self.p['dock_x'], t.y - self.p['dock_y']) <= self.p['dock_radius']

    def tick(self):
        now = time.monotonic()
        dt_min, self.last = (now - self.last) / 60.0, now
        self.percent, charging = step(self.percent, dt_min, self.moving, self.at_dock(), self.p)
        m = BatteryState(percentage=self.percent / 100.0, present=True)
        m.header.stamp = self.get_clock().now().to_msg()
        if self.percent >= 100.0:
            m.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_FULL
        elif charging:
            m.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_CHARGING
        else:
            m.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        self.pub.publish(m)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # Ctrl+C 를 직접 받아 정리한 뒤 끝냄
    # 백그라운드(&)로 뜨면 SIGINT 가 '무시'로 물려와 Ctrl+C 를 못 받음. SIGTERM(launch 강제 종료)도 finally 를 거치게 함
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = BatterySim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
