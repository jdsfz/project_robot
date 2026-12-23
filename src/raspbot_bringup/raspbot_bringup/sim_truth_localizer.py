"""
시뮬 전용 위치 보정: Gazebo 정답 위치로 map→odom 을 계속 맞춘다 (12-21 인계점 0.37 m 부족).

입력  Gazebo /world/<world>/pose/info (gz.msgs.Pose_V, 모델 이름으로 찾음)  /odom (odom→base_link)
출력  /tf  map→odom = 정답(map→base_link) · odom⁻¹  (odom 마다, stamp = odom + transform_tolerance)

- 지도 좌표 = Gazebo 월드 좌표 (slam.yaml·nav.launch 의 시작 위치 약속과 같음), 모델 원점 = base_link.
- stamp 을 odom 보다 transform_tolerance 만큼 앞당겨 냄 (AMCL·slam_toolbox 와 같은 방식). odom stamp 그대로 내면
  컨트롤러가 최신 odom 시각으로 조회할 때 "extrapolation into the future" 로 목표가 실패함 (12-21 시험 1회).
  0.1 s 는 화면 켠 부하(약 13)에서 노드가 밀려 2 ms 모자라 복귀 ABORTED (12-21 1회) → 0.5 s.
  map→odom 은 천천히 바뀌는 보정값이라 앞당겨도 무해.
- 정답이 max_age 초 넘게 안 오면 마지막 map→odom 을 그대로 내고 WARN (odom 만으로 이어 감).
- 실물에는 정답이 없으므로 쓰지 않는다. 시뮬이 실물보다 좋아 보이는 점은 시험 기록에 밝힌다.
"""
import math
import os
import signal
import threading
import time

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from tf2_ros import TransformBroadcaster


def yaw_of(qz, qw, qx=0.0, qy=0.0):
    return math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


def map_to_odom(truth, odom):
    """truth=(x, y, yaw) map→base_link, odom=(x, y, yaw) odom→base_link → map→odom (x, y, yaw)."""
    tx, ty, tth = truth
    ox, oy, oth = odom
    th = tth - oth
    c, s = math.cos(th), math.sin(th)
    return tx - (c * ox - s * oy), ty - (s * ox + c * oy), math.atan2(math.sin(th), math.cos(th))


class SimTruthLocalizer(Node):
    def __init__(self):
        super().__init__('sim_truth_localizer')
        d = self.declare_parameter
        self.model = d('model', 'raspbot').value
        topic = d('pose_topic', '/world/classroom/pose/info').value
        self.max_age = d('max_age', 1.0).value
        self.lead = Duration(seconds=d('transform_tolerance', 0.5).value)
        # 정답이 오기 전에는 시작 위치(기존 static TF 와 같은 값)
        self.correction = (d('start_x', 0.0).value, d('start_y', -3.2).value,
                           d('start_yaw', 1.5708).value)
        self.truth = None          # (단조 시각, (x, y, yaw))
        self.lock = threading.Lock()
        self.warned = False
        self.tfb = TransformBroadcaster(self)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)

        from gz.msgs10.pose_v_pb2 import Pose_V  # 시뮬 PC 에만 있음
        from gz.transport13 import Node as GzNode
        self.gz = GzNode()
        if not self.gz.subscribe(Pose_V, topic, self.on_truth):
            raise RuntimeError(f'Gazebo 토픽 구독 실패: {topic}')
        # 같은 PC의 다른 시뮬과 섞이지 않게 GZ_PARTITION 을 찍어 둔다
        self.get_logger().info(f'정답 위치 {topic} 의 "{self.model}" 로 map→odom 보정 '
                               f'(GZ_PARTITION={os.environ.get("GZ_PARTITION", "(없음)")})')

    def on_truth(self, msg):  # gz 전송 스레드
        for p in msg.pose:
            if p.name == self.model:
                q = p.orientation
                with self.lock:
                    self.truth = (time.monotonic(),
                                  (p.position.x, p.position.y, yaw_of(q.z, q.w, q.x, q.y)))
                return

    def on_odom(self, m):
        with self.lock:
            truth = self.truth
        fresh = truth is not None and time.monotonic() - truth[0] <= self.max_age
        if fresh:
            p, q = m.pose.pose.position, m.pose.pose.orientation
            self.correction = map_to_odom(truth[1], (p.x, p.y, yaw_of(q.z, q.w, q.x, q.y)))
            self.warned = False
        elif not self.warned:
            self.get_logger().warn(f'정답 위치가 {self.max_age} s 넘게 없음 → 마지막 보정값 유지')
            self.warned = True
        x, y, th = self.correction
        t = TransformStamped()
        t.header.stamp = (Time.from_msg(m.header.stamp) + self.lead).to_msg()
        t.header.frame_id, t.child_frame_id = 'map', m.header.frame_id or 'odom'
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation.z, t.transform.rotation.w = math.sin(th / 2), math.cos(th / 2)
        self.tfb.sendTransform(t)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    # 백그라운드(&)로 뜨면 SIGINT 가 '무시'로 물려와 Ctrl+C 를 못 받음. SIGTERM(launch 강제 종료)도 finally 를 거치게 함
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = SimTruthLocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
