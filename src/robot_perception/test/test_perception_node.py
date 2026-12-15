"""perception_node 연동 시험: 영상 발행을 멈췄다 다시 보내며 상태 전이 확인."""

import time

from project_robot_interfaces.msg import PpeState, TargetObservation
from project_robot_interfaces.msg import TargetObservationArray as Obs
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from robot_perception.perception_node import PerceptionNode
from sensor_msgs.msg import Image

TOPIC = '/test_perception/image_raw'
OUT = '/test_perception/observations'


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.try_shutdown()


def test_disconnect_and_recover(ros):
    params = [
        Parameter('camera_id', value='test_cam'),
        Parameter('image_topic', value=TOPIC),
        Parameter('output_topic', value=OUT),
        Parameter('publish_rate_hz', value=20.0),
        Parameter('health.max_latency_sec', value=0.3),
        Parameter('health.disconnect_after_sec', value=0.6),
        Parameter('health.min_rate_hz', value=0.0),
        Parameter('health.expected_width', value=8),
        Parameter('health.expected_height', value=6),
        Parameter('health.allowed_encodings', value=['rgb8']),
    ]
    node = PerceptionNode(parameter_overrides=params)
    helper = rclpy.create_node('test_helper')
    pub = helper.create_publisher(Image, TOPIC, 10)
    got = []
    helper.create_subscription(Obs, OUT, got.append, 10)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    ex.add_node(helper)

    def run(seconds, send, until=None):
        """Seconds 동안(또는 until(최근 메시지)이 참이 될 때까지) 돌린다."""
        end = time.monotonic() + seconds
        next_send = 0.0
        while time.monotonic() < end:
            if until is not None and got and until(got[-1]):
                return True
            if send and time.monotonic() >= next_send:
                msg = Image()
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.header.frame_id = 'cam_optical'
                msg.width, msg.height, msg.encoding = 8, 6, 'rgb8'
                msg.step = 24
                msg.data = bytes(24 * 6)
                pub.publish(msg)
                next_send = time.monotonic() + 1 / 30
            ex.spin_once(timeout_sec=0.005)
        return until is None

    def status_is(status):
        return lambda m: m.source_status == status

    try:
        # 시작: 영상이 들어오면 CAMERA_OK, 첫 세션
        assert run(3.0, True, status_is(Obs.SOURCE_CAMERA_OK))
        assert got[-1].session_id == 'test_cam-s1'
        run(0.5, True)

        # 끊김: STALE을 거쳐 DISCONNECTED
        n = len(got)
        assert run(3.0, False, status_is(Obs.SOURCE_DISCONNECTED))
        seen = [m.source_status for m in got[n:]]
        assert Obs.SOURCE_STALE in seen
        assert seen.index(Obs.SOURCE_STALE) < seen.index(
            Obs.SOURCE_DISCONNECTED)

        # 복구: CAMERA_OK와 새 세션
        assert run(3.0, True, status_is(Obs.SOURCE_CAMERA_OK))
        assert got[-1].session_id == 'test_cam-s2'

        assert all(m.observations == [] for m in got)
        assert all(m.camera_id == 'test_cam' for m in got)
    finally:
        ex.shutdown()
        node.destroy_node()
        helper.destroy_node()


class FakePipeline:
    """모델 없이 사람 한 명을 내주는 인식기. present가 거짓이면 아무도 없음."""

    def __init__(self):
        self.present = True
        self.calls = 0

    def process(self, rgb):
        from robot_perception.association import (
            AssociationConfig, associate, Detection)
        self.calls += 1
        assert rgb.shape == (6, 8, 3)
        persons = [Detection('person', 0.9, (1, 1, 5, 6))] if self.present \
            else []
        heads = [Detection('head', 0.8, (2, 1, 4, 2))] if self.present else []
        return associate(persons, heads, AssociationConfig()), 0.001


def test_tracks_published_with_tracker(ros):
    params = [
        Parameter('camera_id', value='test_cam'),
        Parameter('image_topic', value=TOPIC),
        Parameter('output_topic', value=OUT),
        Parameter('publish_rate_hz', value=10.0),
        Parameter('health.min_rate_hz', value=0.0),
        Parameter('tracking.min_hits', value=2),
        Parameter('tracking.expire_after_sec', value=0.5),
        Parameter('tracking.confirm_window_sec', value=0.5),
        Parameter('tracking.confirm_min_samples', value=3),
    ]
    fake = FakePipeline()
    node = PerceptionNode(pipeline=fake, parameter_overrides=params)
    helper = rclpy.create_node('test_helper2')
    pub = helper.create_publisher(Image, TOPIC, 10)
    got = []
    helper.create_subscription(Obs, OUT, got.append, 10)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    ex.add_node(helper)

    def run(seconds, until):
        end = time.monotonic() + seconds
        next_send = 0.0
        while time.monotonic() < end:
            if got and until(got[-1]):
                return True
            if time.monotonic() >= next_send:
                msg = Image()
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.header.frame_id = 'cam_optical'
                msg.width, msg.height, msg.encoding = 8, 6, 'rgb8'
                msg.step = 24
                msg.data = bytes(24 * 6)
                pub.publish(msg)
                next_send = time.monotonic() + 1 / 30
            ex.spin_once(timeout_sec=0.005)
        return False

    def track(state, confirmed=None):
        def check(m):
            return any(o.track_state == state and (
                confirmed is None or o.helmet.confirmed_state == confirmed)
                for o in m.observations)
        return check

    try:
        # 사람이 보이면 TRACKED, 0.5초 뒤 미착용 확정
        assert run(3.0, track(TargetObservation.TRACK_TRACKED))
        o = got[-1].observations[0]
        assert (o.track_id, o.helmet.state) == (1, PpeState.NOT_WORN)
        assert o.vest.reason == 'not_in_scope'
        assert (o.bbox.x_offset, o.bbox.width) == (1, 4)
        assert not o.position_valid
        assert got[-1].header.stamp == o.last_seen
        assert run(3.0, track(TargetObservation.TRACK_TRACKED,
                              PpeState.NOT_WORN))

        # 사라지면 같은 ID로 TEMPORARILY_LOST → EXPIRED → 빈 목록
        fake.present = False
        assert run(3.0, track(TargetObservation.TRACK_TEMPORARILY_LOST))
        lost = got[-1].observations[0]
        assert lost.track_id == 1 and lost.helmet.reason == 'track_lost'
        assert lost.helmet.confirmed_state == PpeState.UNKNOWN
        assert lost.bbox.width == 0
        assert run(3.0, track(TargetObservation.TRACK_EXPIRED))
        assert run(3.0, lambda m: m.observations == [])

        # 같은 프레임으로 두 번 발행하지 않음 (프레임 수 ≥ 인식 횟수)
        ids = [o.observation_id for m in got for o in m.observations]
        assert len(ids) == len(set(ids))
        assert all(m.source_status == Obs.SOURCE_CAMERA_OK for m in got)
    finally:
        ex.shutdown()
        node.destroy_node()
        helper.destroy_node()
