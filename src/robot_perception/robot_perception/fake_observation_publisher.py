"""
가짜 대상 관측 발행 노드.

실제 영상 인식 대신 fake_scenarios의 시나리오를 TargetObservationArray로
발행한다. 메시지 필드와 상태 의미는 B·C 합의 전 초안이다.

파라미터
  scenario        demo | static (기본 demo)
  rate_hz         발행 주기 (기본 5.0)
  validity_sec    관측 유효시간 (기본 1.0, 합의 전 임시값)
  camera_id       입력원 이름 (기본 fake_cctv_0)
  frame_id        위치 좌표계 (기본 map)
  session_tag     session_id에 넣는 꼬리표 (기본: 시작마다 무작위, 시험용 고정값 가능)
"""

import secrets

from builtin_interfaces.msg import Time
from project_robot_interfaces.msg import (
    PpeState, TargetObservation, TargetObservationArray)
import rclpy
from rclpy.node import Node

from robot_perception import fake_scenarios


def _to_time(sec):
    ns = int(round(sec * 1e9))
    msg = Time()
    msg.sec, msg.nanosec = divmod(ns, 1_000_000_000)
    return msg


def _to_ppe(ppe):
    msg = PpeState()
    msg.state = ppe.state
    msg.confidence = float(ppe.confidence)
    msg.reason = ppe.reason
    # 가짜 시나리오의 판정은 일정하므로 확정 상태 = 판정 (12-15 confirmed_state 추가).
    # 끊긴 트랙·판정 불가는 UNKNOWN이라 확정도 UNKNOWN
    msg.confirmed_state = ppe.state
    return msg


class FakeObservationPublisher(Node):

    def __init__(self):
        super().__init__('fake_observation_publisher')
        self.scenario = self.declare_parameter('scenario', 'demo').value
        rate = self.declare_parameter('rate_hz', 5.0).value
        self.validity = self.declare_parameter('validity_sec', 1.0).value
        self.camera_id = self.declare_parameter(
            'camera_id', 'fake_cctv_0').value
        self.frame_id = self.declare_parameter('frame_id', 'map').value
        # C-B2 #8: 실제 B 노드처럼 다시 띄우면 session_id가 달라지게 한다
        self.session_tag = (self.declare_parameter('session_tag', '').value
                            or secrets.token_hex(3))

        if self.scenario not in fake_scenarios.SCENARIOS:
            raise ValueError(
                f'unknown scenario {self.scenario!r}; '
                f'choose from {sorted(fake_scenarios.SCENARIOS)}')
        self.make_frame = fake_scenarios.SCENARIOS[self.scenario]
        self.dt = 1.0 / rate

        self.pub = self.create_publisher(
            TargetObservationArray, '/perception/observations', 10)
        self.start = self.get_clock().now().nanoseconds * 1e-9
        self.prev_status = None
        self.seq = 0
        self.create_timer(self.dt, self.on_timer)
        self.get_logger().info(
            f'scenario={self.scenario} rate={rate}Hz '
            f'validity={self.validity}s -> /perception/observations')

    def session_id(self, index):
        return f'{self.camera_id}-{self.session_tag}-s{index}'

    def on_timer(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        frame = self.make_frame(now - self.start, self.dt, self.validity)
        session_id = self.session_id(frame.session_index)

        msg = TargetObservationArray()
        msg.header.stamp = _to_time(self.start + frame.stamp)
        msg.header.frame_id = self.frame_id
        msg.camera_id = self.camera_id
        msg.session_id = session_id
        msg.source_status = frame.source_status

        for o in frame.observations:
            self.seq += 1
            ob = TargetObservation()
            ob.observation_id = f'{session_id}-t{o.track_id}-{self.seq}'
            ob.track_id = o.track_id
            ob.track_state = o.track_state
            ob.helmet = _to_ppe(o.helmet)
            ob.vest = _to_ppe(o.vest)
            ob.gloves = _to_ppe(o.gloves)
            ob.position.x, ob.position.y, ob.position.z = map(
                float, o.position)
            ob.position_valid = o.position_valid
            ob.last_seen = _to_time(self.start + o.last_seen)
            ob.valid_until = _to_time(self.start + o.valid_until)
            ob.zone_event = o.zone_event
            ob.zone_id = o.zone_id
            msg.observations.append(ob)

        if frame.source_status != self.prev_status:
            self.get_logger().info(
                f'source_status={frame.source_status} session={session_id}')
            self.prev_status = frame.source_status
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = FakeObservationPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
