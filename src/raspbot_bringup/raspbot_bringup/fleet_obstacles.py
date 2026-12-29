"""
로봇마다 '다른 로봇과 사람'을 칠한 지도를 내서 Nav2 가 돌아가게 한다 (2대 Gazebo 용).

입력  /map (칸 크기·원점을 그대로 씀)  /<로봇>/robot/status (RobotStatus, 5 Hz)
출력  /<로봇>/fleet_obstacles (nav_msgs/OccupancyGrid, 2 Hz) → 비용 지도의 fleet_layer (StaticLayer)

장애물 층(ObstacleLayer)은 지나간 자국이 남아서, 매번 통째로 바뀌는 지도로 낸다.
people = [x1, y1, x2, y2, …]. 시뮬에서는 월드의 작업자 자리를 그대로 준다 (실물은 CCTV 위치가 필요).
"""
import math

from nav_msgs.msg import OccupancyGrid
import numpy as np
from project_robot_interfaces.msg import RobotStatus
from raspbot_bringup import stop_signals
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions

ROBOT_R = 0.14          # m, 차체(209 x 166 mm) 대각선의 절반
PERSON_R = 0.30         # 0.20 이면 랙 사이에 선 사람 옆 4 cm 틈으로 경로가 나서 못 지나감 (12-29)
STUCK_R = 0.35          # 비상 정지로 선 로봇. 통로(폭 0.85) 옆 틈으로 비집다 끼어서(12-29) 다른 통로로 돌게 함


def paint(shape, origin, res, discs):
    """discs=[(x, y, 반지름)] 안에 가운데가 든 칸은 100, 나머지는 0 인 (높이, 폭) 배열."""
    h, w = shape
    x = origin[0] + (np.arange(w) + 0.5) * res
    y = origin[1] + (np.arange(h) + 0.5) * res
    grid = np.zeros(shape, np.int8)
    for cx, cy, r in discs:
        grid[(x[None, :] - cx) ** 2 + (y[:, None] - cy) ** 2 <= r * r] = 100
    return grid


class FleetObstacles(Node):
    def __init__(self):
        super().__init__('fleet_obstacles')
        self.robots = self.declare_parameter('robots', ['r1', 'r2']).value
        people = self.declare_parameter('people', [math.nan]).value
        self.people = [(x, y, PERSON_R) for x, y in zip(people[::2], people[1::2])]
        self.poses, self.map = {}, None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.pubs = {}
        for name in self.robots:
            self.create_subscription(RobotStatus, f'/{name}/robot/status',
                                     lambda m, name=name: self.on_status(name, m), 10)
            self.pubs[name] = self.create_publisher(
                OccupancyGrid, f'/{name}/fleet_obstacles', latched)
        self.create_timer(0.5, self.tick)

    def on_map(self, m):
        self.map = m.info

    def on_status(self, name, m):
        # 위치가 끊기면 마지막 자리를 그대로 둠 (사라진 것으로 보고 지나가면 부딪힘)
        if m.pose_valid:
            stuck = m.stop_reason == RobotStatus.STOP_ESTOP
            self.poses[name] = (m.pose.position.x, m.pose.position.y,
                                STUCK_R if stuck else ROBOT_R)

    def tick(self):
        if self.map is None:
            return
        origin = self.map.origin.position
        for name, pub in self.pubs.items():
            others = [p for other, p in self.poses.items() if other != name]
            m = OccupancyGrid(info=self.map)
            m.header.frame_id = 'map'
            m.header.stamp = self.get_clock().now().to_msg()
            m.data = paint((self.map.height, self.map.width), (origin.x, origin.y),
                           self.map.resolution, others + self.people).ravel().tolist()
            pub.publish(m)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # Ctrl+C 를 직접 받아 정리한 뒤 끝냄
    stop_signals.install()
    node = FleetObstacles()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
