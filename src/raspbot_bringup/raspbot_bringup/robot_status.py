"""
C·D 파트에 로봇 상태를 알린다 (A-NAV-05).

입력  /navigate_to_pose/_action/status  /safety/stop_reason  /battery_state  TF map→base_link
출력  /robot/status (project_robot_interfaces/RobotStatus, 5 Hz)

/clock(1 kHz)을 받으면 파이썬 노드가 CPU 를 많이 써서 시뮬 시간을 쓰지 않는다.
위치가 살아 있는지는 TF 시각이 벽시계로 max_pose_age 초 안에 앞으로 갔는지로 본다.
/battery_state 를 max_battery_age 초 넘게 못 받으면 배터리 NaN·charging false (C-A6 #4).
"""
import math
import signal
import time
import uuid

from action_msgs.msg import GoalStatus, GoalStatusArray
from project_robot_interfaces.msg import RobotStatus
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import BatteryState
from std_msgs.msg import UInt8
from tf2_ros import Buffer, TransformException, TransformListener

NAV_STATE = {
    GoalStatus.STATUS_ACCEPTED: RobotStatus.NAV_MOVING,
    GoalStatus.STATUS_EXECUTING: RobotStatus.NAV_MOVING,
    GoalStatus.STATUS_CANCELING: RobotStatus.NAV_MOVING,  # 아직 서는 중 (C-A1 #4), 끝나면 CANCELED
    GoalStatus.STATUS_SUCCEEDED: RobotStatus.NAV_SUCCEEDED,
    GoalStatus.STATUS_CANCELED: RobotStatus.NAV_CANCELED,
    GoalStatus.STATUS_ABORTED: RobotStatus.NAV_FAILED,
}


def latest_goal(statuses):
    """가장 최근에 받은 목표의 (nav_state, goal_id). 목표가 없으면 (IDLE, '')."""
    if not statuses:
        return RobotStatus.NAV_IDLE, ''
    s = max(statuses, key=lambda g: (g.goal_info.stamp.sec, g.goal_info.stamp.nanosec))
    return NAV_STATE.get(s.status, RobotStatus.NAV_IDLE), bytes(s.goal_info.goal_id.uuid).hex()


def battery_report(last, now, max_age):
    """last=(받은 단조 시각, %, 충전 중) 또는 None → (%, 충전 중). 끊겼으면 모름(NaN, False)."""
    if last is None or now - last[0] > max_age:
        return math.nan, False
    return last[1], last[2]


class PoseFreshness:
    """TF 시각이 마지막으로 앞으로 간 벽시계 시각을 기억해 위치가 살아 있는지 판단."""

    def __init__(self, max_age):
        self.max_age = max_age
        self.stamp = None
        self.wall = -math.inf

    def valid(self, stamp_ns, wall_now):
        if self.stamp is None or stamp_ns > self.stamp:
            self.stamp, self.wall = stamp_ns, wall_now
        return wall_now - self.wall <= self.max_age


class RobotStatusNode(Node):
    def __init__(self):
        super().__init__('robot_status')
        self.fresh = PoseFreshness(self.declare_parameter('max_pose_age', 1.0).value)
        self.max_battery_age = self.declare_parameter('max_battery_age', 3.0).value  # 1 Hz의 3배
        self.battery = None
        self.msg = RobotStatus(session=uuid.uuid4().hex, battery_percent=math.nan)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.create_subscription(
            GoalStatusArray, 'navigate_to_pose/_action/status', self.on_nav, 10)
        self.create_subscription(UInt8, 'safety/stop_reason', self.on_stop, 10)
        self.create_subscription(BatteryState, 'battery_state', self.on_battery, 10)
        self.pub = self.create_publisher(RobotStatus, 'robot/status', 10)
        # 벽시계가 뒤로 튀면(이 WSL PC는 ~30 s마다 ~2 s) 시스템 시계 타이머가 그만큼 멈춤 → 단조 시계로 돈다
        self.create_timer(0.2, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f'session {self.msg.session}')

    def on_nav(self, m):
        self.msg.nav_state, self.msg.goal_id = latest_goal(m.status_list)

    def on_stop(self, m):
        self.msg.stop_reason = m.data

    def on_battery(self, m):
        self.battery = (time.monotonic(), m.percentage * 100.0,
                        m.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_CHARGING)

    def tick(self):
        try:
            t = self.tf.lookup_transform('map', 'base_link', Time())
            self.msg.pose_valid = self.fresh.valid(
                Time.from_msg(t.header.stamp).nanoseconds, time.monotonic())
            p = self.msg.pose
            p.position.x, p.position.y = t.transform.translation.x, t.transform.translation.y
            p.orientation = t.transform.rotation
        except TransformException:
            self.msg.pose_valid = False
        self.msg.battery_percent, self.msg.charging = battery_report(
            self.battery, time.monotonic(), self.max_battery_age)
        self.msg.header.stamp = self.get_clock().now().to_msg()
        self.msg.header.frame_id = 'map'
        self.pub.publish(self.msg)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # Ctrl+C 를 직접 받아 정리한 뒤 끝냄
    # 백그라운드(&)로 뜨면 SIGINT 가 '무시'로 물려와 Ctrl+C 를 못 받음. SIGTERM(launch 강제 종료)도 finally 를 거치게 함
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = RobotStatusNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
