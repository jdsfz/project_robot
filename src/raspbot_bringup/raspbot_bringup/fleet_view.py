"""
로봇 여러 대를 RViz 한 화면에 그린다 (가상 시연용).

입력  /<로봇>/robot/status (RobotStatus, 5 Hz)
출력  /fleet/markers (visualization_msgs/MarkerArray, map 좌표)

로봇마다 TF 가 따로(/r1/tf)이고 프레임 이름이 같아 RViz 하나로는 둘 다 못 그림 → 상태의 위치로 그린다.
모의 로봇은 서로를 못 보고 통과하므로 두 로봇의 거리와 겹침(OVERLAP)을 화면에 같이 적는다.
"""
import itertools
import math
import time

from project_robot_interfaces.msg import RobotStatus
from raspbot_bringup import stop_signals
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from visualization_msgs.msg import Marker, MarkerArray

LENGTH, WIDTH = 0.209, 0.166            # 차체 (nav2.yaml footprint 와 같음)
TOUCH = math.hypot(LENGTH, WIDTH)       # 중심 거리가 이보다 작으면 방향에 따라 부딪힐 수 있음
MAX_AGE = 1.0                           # 이 시간(초) 넘게 상태가 없으면 화면에서 지움
COLORS = [(0.1, 0.5, 1.0), (1.0, 0.55, 0.1)]
NAV_TEXT = {RobotStatus.NAV_IDLE: 'IDLE', RobotStatus.NAV_MOVING: 'MOVING',
            RobotStatus.NAV_SUCCEEDED: 'ARRIVED', RobotStatus.NAV_FAILED: 'FAILED',
            RobotStatus.NAV_CANCELED: 'CANCELED'}


def closest(poses, now, max_age=MAX_AGE):
    """poses={이름: (x, y, 받은 시각)} 중 살아 있는 로봇끼리 가장 가까운 거리. 두 대가 안 되면 None."""
    live = [(x, y) for x, y, t in poses.values() if now - t <= max_age]
    return min((math.dist(a, b) for a, b in itertools.combinations(live, 2)), default=None)


class FleetView(Node):
    def __init__(self):
        super().__init__('fleet_view')
        self.robots = self.declare_parameter('robots', ['r1', 'r2']).value
        self.poses = {}
        self.min_distance = math.inf
        self.touching = False
        self.pub = self.create_publisher(MarkerArray, '/fleet/markers', 10)
        for i, name in enumerate(self.robots):
            self.create_subscription(RobotStatus, f'/{name}/robot/status',
                                     lambda m, i=i, name=name: self.on_status(i, name, m), 10)
        # 로봇이 먼저 꺼져 메시지가 끊겨도 가끔 깨어나야 파이썬이 Ctrl+C 를 처리함 (없으면 안 꺼짐)
        self.create_timer(0.5, lambda: None)

    def marker(self, ns, kind, color):
        m = Marker(ns=ns, type=kind)
        m.header.frame_id = 'map'
        m.lifetime.sec = int(MAX_AGE)
        m.pose.orientation.w = 1.0
        m.color.r, m.color.g, m.color.b = color
        m.color.a = 1.0
        return m

    def on_status(self, i, name, status):
        if not status.pose_valid:
            self.poses.pop(name, None)
            return
        x, y = status.pose.position.x, status.pose.position.y
        now = time.monotonic()
        self.poses[name] = (x, y, now)
        color = COLORS[i % len(COLORS)]

        body = self.marker(f'{name}/body', Marker.CUBE, color)
        body.pose = status.pose
        body.scale.x, body.scale.y, body.scale.z = LENGTH, WIDTH, 0.15
        heading = self.marker(f'{name}/heading', Marker.ARROW, (1.0, 1.0, 1.0))
        heading.pose.position.x, heading.pose.position.y = x, y
        heading.pose.position.z = 0.2
        heading.pose.orientation = status.pose.orientation
        heading.scale.x, heading.scale.y, heading.scale.z = 0.25, 0.04, 0.04
        label = self.marker(f'{name}/label', Marker.TEXT_VIEW_FACING, color)
        label.pose.position.x, label.pose.position.y = x, y + 0.25
        label.pose.position.z = 0.3
        label.scale.z = 0.16
        label.text = (f'{name.upper()} {status.battery_percent:.0f}% '     # RViz 글꼴에 한글 없음
                      f'{NAV_TEXT.get(status.nav_state, "?")}')
        if status.stop_reason == RobotStatus.STOP_ESTOP:
            label.text += ' ESTOP'
        self.pub.publish(MarkerArray(markers=[body, heading, label, *self.distance(now)]))

    def distance(self, now):
        d = closest(self.poses, now)
        if d is None:
            return []
        self.min_distance = min(self.min_distance, d)
        touching = d < TOUCH
        if touching and not self.touching:
            self.get_logger().warning(f'두 로봇이 겹침: 중심 거리 {d:.2f} m (실제라면 충돌)')
        self.touching = touching
        text = self.marker('fleet/distance', Marker.TEXT_VIEW_FACING,
                           (1.0, 0.1, 0.1) if touching else (0.1, 0.8, 0.1))
        text.pose.position.y, text.pose.position.z = 4.3, 0.3   # 앞벽 바깥
        text.scale.z = 0.25
        text.text = (f'distance {d:.2f} m (min {self.min_distance:.2f})'
                     + (' OVERLAP' if touching else ''))
        return [text]


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # Ctrl+C 를 직접 받아 정리한 뒤 끝냄
    stop_signals.install()
    node = FleetView()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
