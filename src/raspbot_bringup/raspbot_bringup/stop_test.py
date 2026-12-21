"""
실물 정지 시험 도구 (T-A-02: 명령 끊김 정지 시간, 최대 속도 정지). real.launch.py 와 같이 실행.

/cmd_vel_teleop 으로 speed(m/s)를 drive_s 초 동안 10 Hz 로 보내다가 그냥 끊는다 (정지 명령을 안 보냄).
끊은 순간부터 /cmd_vel_safe(safety_monitor)와 /odom 속도(raspbot_driver 자체 만료)가 0 이 될 때까지
걸린 시간을 잰다. 이건 소프트웨어가 모터에 0 을 내기까지의 시간이고, 바퀴가 실제로 멈춘 시간·
미끄러진 거리는 영상·줄자로 따로 잰다 (엔코더 없음, raspbot_driver.py 의 odom 은 명령 적분).

실행: ros2 run raspbot_bringup stop_test --ros-args -p speed:=0.2 -p drive_s:=2.0
"""
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node


def stop_delay(cut, samples):
    """끊은 시각 cut 이후 속도가 처음 0 이 된 시각까지의 초. 못 찾으면 None. samples = [(t, 속도)]."""
    for t, v in samples:
        if t >= cut and abs(v) < 1e-6:
            return t - cut
    return None


class StopTest(Node):
    def __init__(self):
        super().__init__('stop_test')
        self.speed = self.declare_parameter('speed', 0.2).value
        self.drive_s = self.declare_parameter('drive_s', 2.0).value
        self.wait_s = self.declare_parameter('wait_s', 3.0).value
        self.pub = self.create_publisher(Twist, 'cmd_vel_teleop', 10)
        self.safe, self.odom = [], []
        self.create_subscription(
            Twist, 'cmd_vel_safe', lambda m: self.safe.append((time.monotonic(), m.linear.x)), 10)
        self.create_subscription(Odometry, 'odom', lambda m: self.odom.append(
            (time.monotonic(), m.twist.twist.linear.x, m.pose.pose.position.x)), 10)

    def run(self):
        t0 = time.monotonic()
        cmd = Twist()
        cmd.linear.x = float(self.speed)
        while time.monotonic() - t0 < self.drive_s:
            self.pub.publish(cmd)
            rclpy.spin_once(self, timeout_sec=0.1)
        cut = time.monotonic()  # 마지막 명령을 보낸 직후 = 끊은 시각
        while time.monotonic() - cut < self.wait_s:
            rclpy.spin_once(self, timeout_sec=0.05)

        moving = [v for t, v in self.safe if t < cut]
        d_safe = stop_delay(cut, self.safe)
        d_odom = stop_delay(cut, [(t, v) for t, v, _ in self.odom])
        x_cut = next((x for t, _, x in reversed(self.odom) if t < cut), None)
        x_end = self.odom[-1][2] if self.odom else None
        fmt = '{:.3f} s'.format
        self.get_logger().info(
            f'speed {self.speed} m/s, drive {self.drive_s} s | '
            f'끊기 전 /cmd_vel_safe 최대 {max(moving, default=0.0):.3f} m/s | '
            f'끊고 /cmd_vel_safe 0 까지 {fmt(d_safe) if d_safe is not None else "0 안 됨"} | '
            f'/odom 속도 0 까지 {fmt(d_odom) if d_odom is not None else "0 안 됨"} | '
            'odom 끊은 뒤 이동 '
            f'{(x_end - x_cut) if None not in (x_cut, x_end) else float("nan"):.3f} m (명령 적분)')
        return 0 if d_safe is not None and d_odom is not None else 1


def main():
    rclpy.init()
    node = StopTest()
    try:
        return node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()
