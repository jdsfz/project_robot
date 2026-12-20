"""가짜 관측 노드의 session_id 형식 (C-B2 #8)."""

import pytest
import rclpy

from robot_perception.fake_observation_publisher import FakeObservationPublisher


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def _session_id():
    node = FakeObservationPublisher()
    try:
        return node.session_id(0)
    finally:
        node.destroy_node()


def test_session_id_differs_after_restart(ros):
    first, second = _session_id(), _session_id()
    assert first != second
    assert first.startswith('fake_cctv_0-') and first.endswith('-s0')


def test_session_tag_can_be_fixed():
    rclpy.init(args=['--ros-args', '-p', 'session_tag:=test'])
    try:
        assert _session_id() == 'fake_cctv_0-test-s0'
    finally:
        rclpy.shutdown()
