"""
실물 라즈봇 드라이버 (A-MAN-02·04, A-SAF-01·03, A-NAV-01). Raspberry Pi 에서 실행.

입력  /cmd_vel_safe (Twist)  ← safety_monitor 가 거른 명령만 받는다
출력  모터(Raspbot_Lib Ctrl_Muto), /odom + TF odom→base_link, /ultrasonic (LaserScan)

모의 모드(모터 값만 로그)는 mock:=true 로 켰을 때만. 안 켰는데 Raspbot_Lib 를 못 쓰면
오류를 남기고 종료 코드 1로 끝난다 (C-A4 #9: 모터가 안 붙었는데 정상처럼 보이면 안 됨).
"""
import math
import signal
import time

from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster

WHEELS = ('fl', 'rl', 'fr', 'rr')


def wheel_speeds(vx, vy, wz, r, lx, ly):
    """메카넘 역기구학: 차체 속도(m/s, rad/s) → 바퀴 각속도(rad/s). 상세설계서 6장."""
    k = lx + ly
    return {
        'fl': (vx - vy - k * wz) / r,
        'fr': (vx + vy + k * wz) / r,
        'rl': (vx + vy - k * wz) / r,
        'rr': (vx - vy + k * wz) / r,
    }


def to_power(omega, gain, max_power):
    """바퀴 각속도 → 모터 파워(정수). gain 은 실측 보정값."""
    return int(round(max(-max_power, min(max_power, omega * gain))))


def integrate(x, y, th, vx, vy, wz, dt):
    """명령 속도를 적분한 위치 추정 (엔코더가 없을 때)."""
    c, s = math.cos(th), math.sin(th)
    return x + (c * vx - s * vy) * dt, y + (s * vx + c * vy) * dt, th + wz * dt


class RaspbotDriver(Node):
    def __init__(self, **kwargs):
        super().__init__('raspbot_driver', **kwargs)
        d = self.declare_parameter
        self.r = d('wheel_radius', 0.030).value
        self.lx = d('half_wheelbase', 0.0586).value
        self.ly = d('half_track', 0.0679).value
        self.gain = d('power_gain', 8.0).value
        self.max_power = d('max_power', 100).value
        self.timeout = d('cmd_timeout', 0.5).value
        self.motor_id = {w: d(f'motor_id.{w}', i).value
                         for i, w in enumerate(('fl', 'rl', 'fr', 'rr'))}
        self.direction = {w: d(f'direction.{w}', 1).value for w in WHEELS}
        self.use_ultrasonic = d('ultrasonic', True).value
        self.camera_pan = d('camera_pan', 122).value
        self.camera_tilt = d('camera_tilt', 49).value

        self.bot = None
        if d('mock', False).value:
            self.get_logger().warn('모의 모드 (mock:=true): 모터를 움직이지 않음')
        else:
            try:
                from Raspbot_Lib import Raspbot
                self.bot = Raspbot()
                # Raspbot() 은 I2C 버스만 열고, 라이브러리가 통신 오류를 삼킴 → 해 없는 읽기(라인 트래커)로 확인
                if self.bot.read_data_array(0x0a, 1) is None:
                    raise OSError('보드가 I2C 읽기에 응답하지 않음')
                self.bot.Ctrl_Servo(1, self.camera_pan)  # 카메라 좌우 (ID 1)
                # 접근 방향에 따라 약 2° 달라짐(B 실측 12-21) → 늘 위에서 내려와 맞춤
                self.bot.Ctrl_Servo(2, min(110, self.camera_tilt + 10))
                time.sleep(0.3)
                self.bot.Ctrl_Servo(2, self.camera_tilt)
                time.sleep(0.5)
                if self.use_ultrasonic:
                    self.bot.Ctrl_Ulatist_Switch(1)
            except Exception as e:  # noqa: BLE001  라이브러리 없음·I2C 오류 모두
                raise RuntimeError(
                    f'Raspbot_Lib 연결 실패 ({e}). PC 시험이면 mock:=true') from e
            self.get_logger().info('Raspbot_Lib 연결됨')

        self.cmd = (0.0, 0.0, 0.0)
        self.last_cmd = None
        self.pose = (0.0, 0.0, 0.0)
        # 명령 만료·적분 간격은 단조 시계 (벽시계 건너뜀에 안 걸리게). 메시지 stamp 은 ROS 시각 그대로
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.last_tick = self.steady.now()
        self.last_powers = None

        self.create_subscription(Twist, 'cmd_vel_safe', self.on_cmd, 10)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.scan_pub = self.create_publisher(LaserScan, 'ultrasonic', 10)
        self.tfb = TransformBroadcaster(self)
        self.create_timer(0.05, self.tick, clock=self.steady)
        if self.use_ultrasonic:
            self.create_timer(0.1, self.read_ultrasonic, clock=self.steady)

    def on_cmd(self, m):
        self.cmd = (m.linear.x, m.linear.y, m.angular.z)
        self.last_cmd = self.steady.now()

    def drive(self, vx, vy, wz):
        w = wheel_speeds(vx, vy, wz, self.r, self.lx, self.ly)
        powers = {k: self.direction[k] * to_power(w[k], self.gain, self.max_power) for k in WHEELS}
        if powers != self.last_powers:
            self.get_logger().info(f'모터 {powers}')  # A-NFR-03: 바뀔 때만 기록
            self.last_powers = powers
        if self.bot:
            for k in WHEELS:
                self.bot.Ctrl_Muto(self.motor_id[k], powers[k])

    def tick(self):
        now = self.steady.now()
        dt = (now - self.last_tick).nanoseconds * 1e-9
        self.last_tick = now
        age = (now - self.last_cmd).nanoseconds * 1e-9 if self.last_cmd else None
        fresh = age is not None and age <= self.timeout
        # 드라이버 자체 명령 만료 (마지막 방어선)
        vx, vy, wz = self.cmd if fresh else (0.0, 0.0, 0.0)
        self.drive(vx, vy, wz)

        # shortcut: 엔코더가 없어 명령 속도를 적분함. 미끄러짐·속도 오차가 그대로 쌓임 → 실측 보정(T-A-08) 필요
        self.pose = integrate(*self.pose, vx, vy, wz, dt)
        x, y, th = self.pose
        stamp = self.get_clock().now().to_msg()
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, 'odom', 'base_link'
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation.z, t.transform.rotation.w = math.sin(th / 2), math.cos(th / 2)
        self.tfb.sendTransform(t)
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, 'odom', 'base_link'
        o.pose.pose.position.x, o.pose.pose.position.y = x, y
        o.pose.pose.orientation = t.transform.rotation
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z = vx, vy, wz
        self.odom_pub.publish(o)

    def read_ultrasonic(self):
        if not self.bot:
            dist = math.inf  # 모의 모드: 앞이 비어 있음
        else:
            # 확인 필요(실습 08): Yahboom 예제의 초음파 읽기 방식. 단위 mm
            try:
                hi = self.bot.read_data_array(0x1b, 1)[0]
                lo = self.bot.read_data_array(0x1a, 1)[0]
            except Exception as e:  # noqa: BLE001  라이브러리는 I2C 오류 때 None 을 돌려줌
                # inf 를 내면 "앞이 비었다"가 됨. 안 내면 safety_monitor 가 sensor_timeout 뒤 자율 주행을 멈춤
                self.get_logger().warn(f'초음파 읽기 실패, 이번 값은 발행 안 함 ({e})',
                                       throttle_duration_sec=5.0)
                return
            dist = ((hi << 8) | lo) / 1000.0
        m = LaserScan()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'raspbot/base_link/ultrasonic'  # 시뮬과 같은 이름 → sim/real 설정 공유
        m.angle_min = m.angle_max = 0.0
        m.range_min, m.range_max = 0.02, 4.0
        m.ranges = [dist]
        self.scan_pub.publish(m)

    def stop(self):
        self.drive(0.0, 0.0, 0.0)
        if self.bot and self.use_ultrasonic:
            self.bot.Ctrl_Ulatist_Switch(0)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # 종료 신호를 직접 받아 정리한 뒤 끝냄
    stopping = False

    def on_signal(signum, frame):
        # 예외를 던지면 안 됨: Raspbot_Lib 의 맨 except 가 KeyboardInterrupt 까지 삼켜 신호를 잃음
        nonlocal stopping
        stopping = True
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # 정리(stop) 도중 두 번째 신호로 죽지 않게
        signal.signal(signal.SIGTERM, signal.SIG_IGN)

    # SIGINT 도 직접 등록: 백그라운드(&)로 띄우면 무시 상태로 물려받아 Python 이 처리하지 않음
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    try:
        node = RaspbotDriver()
    except RuntimeError as e:
        rclpy.logging.get_logger('raspbot_driver').error(str(e))
        rclpy.shutdown()
        return 1
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while not stopping:
            executor.spin_once()  # 0.05 s 타이머가 계속 깨우므로 신호 뒤 바로 빠져나옴
    finally:
        node.stop()  # A-SAF-03: 종료·예외 때 모터 정지
        node.destroy_node()
        rclpy.shutdown()
