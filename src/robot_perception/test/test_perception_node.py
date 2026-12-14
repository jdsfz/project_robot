"""perception_node 연동 시험: 영상 발행을 멈췄다 다시 보내며 상태 전이 확인."""

import time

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
