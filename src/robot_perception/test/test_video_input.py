"""video_input 변환 시험 (ROS 메시지 타입만 사용, 노드 실행 없음)."""

import cv2
import numpy as np
import pytest
from rclpy.qos import ReliabilityPolicy
from robot_perception.video_input import (
    compressed_msg_to_array, Frame, image_msg_to_array, image_qos,
    stamp_to_sec)
from sensor_msgs.msg import CompressedImage, Image


def make_image(encoding='rgb8', w=4, h=3, pad=0):
    ch = {'rgb8': 3, 'bgr8': 3, 'mono8': 1, 'rgba8': 4}[encoding]
    msg = Image()
    msg.width, msg.height, msg.encoding = w, h, encoding
    msg.step = w * ch + pad
    rows = np.arange(h * w * ch, dtype=np.uint8).reshape(h, w * ch)
    rows = np.hstack([rows, np.full((h, pad), 255, np.uint8)])
    msg.data = rows.tobytes()
    return msg


@pytest.mark.parametrize('enc, shape', [
    ('rgb8', (3, 4, 3)), ('bgr8', (3, 4, 3)),
    ('mono8', (3, 4)), ('rgba8', (3, 4, 4)),
])
def test_image_shapes(enc, shape):
    assert image_msg_to_array(make_image(enc)).shape == shape


def test_row_padding_is_dropped():
    padded = image_msg_to_array(make_image('rgb8', pad=4))
    plain = image_msg_to_array(make_image('rgb8'))
    assert np.array_equal(padded, plain)


def test_unsupported_or_broken_image_is_none():
    assert image_msg_to_array(make_image('rgb8')) is not None
    bad = make_image('rgb8')
    bad.encoding = '16UC1'
    assert image_msg_to_array(bad) is None
    short = make_image('rgb8')
    short.data = short.data[:-1]
    assert image_msg_to_array(short) is None


def test_rgb_frame_to_bgr_swaps_channels():
    img = np.zeros((2, 2, 3), np.uint8)
    img[..., 0] = 200            # R
    f = Frame('cam', 'f', 1.0, 1.0, 2, 2, 'rgb8', img, 1)
    assert f.to_bgr()[0, 0].tolist() == [0, 0, 200]


def test_compressed_roundtrip():
    img = np.zeros((48, 64, 3), np.uint8)
    img[:, :32] = (255, 0, 0)
    ok, jpg = cv2.imencode('.jpg', img)
    assert ok
    msg = CompressedImage()
    msg.format = 'jpeg'
    msg.data = jpg.tobytes()
    out = compressed_msg_to_array(msg)
    assert out.shape == (48, 64, 3)


def test_broken_compressed_is_none():
    msg = CompressedImage()
    assert compressed_msg_to_array(msg) is None
    msg.data = b'not a jpeg'
    assert compressed_msg_to_array(msg) is None


def test_empty_frame():
    f = Frame('cam', 'f', 1.0, 1.0, 0, 0, 'bgr8', None, 1)
    assert f.empty and f.to_bgr() is None


def test_stamp_to_sec():
    msg = Image()
    msg.header.stamp.sec = 12
    msg.header.stamp.nanosec = 500_000_000
    assert stamp_to_sec(msg.header.stamp) == pytest.approx(12.5)


def test_image_qos():
    best, reliable = image_qos('best_effort'), image_qos('reliable')
    assert best.reliability == ReliabilityPolicy.BEST_EFFORT
    assert reliable.reliability == ReliabilityPolicy.RELIABLE
    assert reliable.depth == best.depth
    with pytest.raises(ValueError):
        image_qos('fast')
