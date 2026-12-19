"""
압축 카메라 영상 순수 함수 시험 (ROS 불필요).

기대값 출처: _workspace/08_instruction_compressed_camera.md R1·R3·R4·R7.
"""
import cv2
import numpy as np
import pytest

from robot_console.camera_image import (
    check_transport, compressed_to_jpeg, compressed_value, is_jpeg_format, raw_value)


def encode(ext, shape=(24, 32, 3)):
    img = np.zeros(shape, np.uint8)
    img[:, :16] = (10, 200, 30)
    ok, buf = cv2.imencode(ext, img)
    assert ok
    return buf.tobytes()


@pytest.mark.parametrize('fmt', ['jpeg', 'jpg', 'JPEG', 'rgb8; jpeg compressed bgr8',
                                 'bgr8; jpeg compressed bgr8', 'mono8; jpeg compressed '])
def test_jpeg_format_variants(fmt):
    assert is_jpeg_format(fmt)


@pytest.mark.parametrize('fmt', ['png', 'rgb8; png compressed ', '', None])
def test_non_jpeg_format(fmt):
    assert not is_jpeg_format(fmt)


def test_jpeg_passes_through_unchanged():
    data = encode('.jpg')
    out, reason = compressed_to_jpeg('rgb8; jpeg compressed bgr8', data)
    assert out == data and reason is None


def test_png_is_converted_to_jpeg():
    out, reason = compressed_to_jpeg('png', encode('.png'))
    assert reason is None
    assert out.startswith(b'\xff\xd8')
    assert cv2.imdecode(np.frombuffer(out, np.uint8), cv2.IMREAD_COLOR).shape == (24, 32, 3)


def test_empty_data_is_none_with_reason():
    out, reason = compressed_to_jpeg('jpeg', b'')
    assert out is None and reason


@pytest.mark.parametrize('fmt', ['jpeg', 'png'])
def test_broken_data_is_none_with_reason(fmt):
    out, reason = compressed_to_jpeg(fmt, b'not an image at all')
    assert out is None and fmt in reason


def test_jpeg_format_but_png_bytes_is_decoded_not_passed_through():
    out, reason = compressed_to_jpeg('jpeg', encode('.png'))
    assert reason is None and out.startswith(b'\xff\xd8')


def test_accepts_array_like_bytes():
    data = encode('.jpg')
    assert compressed_to_jpeg('jpeg', list(data))[0] == data


def test_compressed_value_has_no_invented_resolution():
    v = compressed_value('jpeg', 1234, 5.0)
    assert v['transport'] == 'compressed' and v['bytes'] == 1234 and v['format'] == 'jpeg'
    assert v['width'] is None and v['height'] is None and v['stamp'] == 5.0


def test_raw_value_keeps_existing_keys():
    v = raw_value(640, 480, 'rgb8', 1.0)
    assert {'width', 'height', 'encoding', 'stamp'} <= set(v) and v['transport'] == 'raw'


@pytest.mark.parametrize('ok', ['raw', 'compressed'])
def test_transport_accepts_known_values(ok):
    assert check_transport(ok) == ok


@pytest.mark.parametrize('bad', ['Raw', 'jpeg', '', None, 'compressed '])
def test_transport_rejects_unknown_values(bad):
    with pytest.raises(ValueError, match='camera_transport'):
        check_transport(bad)
