"""telemetry_image.JpegEncoder 시험: 그리기 없이 원본 영상만 JPEG으로 바꾸는지."""
import array
import threading
from types import SimpleNamespace as NS

import cv2
import numpy as np
import pytest

from robot_mission import telemetry_image as ti

W, H = 64, 48


def img(enc='rgb8', pixel=(10, 200, 30), pad=0, w=W, h=H, data=None):
    ch = ti.CHANNELS.get(enc, 3)
    step = w * ch + pad
    if data is None:
        row = bytes(pixel[:ch]) * w + b'\x77' * pad          # 여백은 눈에 띄는 값
        data = row * h
    return NS(encoding=enc, width=w, height=h, step=step, data=data)


def decode(jpeg):
    return cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_UNCHANGED)


@pytest.fixture
def enc():
    return ti.JpegEncoder()


def test_default_quality_and_bad_quality():
    assert ti.JpegEncoder().jpeg_quality == 80
    for bad in (0, 101, 80.0, True, '80', None):
        with pytest.raises(ValueError):
            ti.JpegEncoder(bad)


@pytest.mark.parametrize('pad', [0, 5])
@pytest.mark.parametrize('encoding,pixel,want_bgr', [
    ('rgb8', (10, 200, 30), (30, 200, 10)),
    ('bgr8', (30, 200, 10), (30, 200, 10)),
])
def test_color_encodings_and_padded_step(enc, encoding, pixel, want_bgr, pad):
    out = decode(enc.encode(img(encoding, pixel, pad)))
    assert out.shape == (H, W, 3)
    assert np.abs(out.reshape(-1, 3).mean(0) - want_bgr).max() < 4   # 색 순서, 여백 없음


@pytest.mark.parametrize('pad', [0, 3])
def test_mono_stays_gray(enc, pad):
    out = decode(enc.encode(img('mono8', (123,), pad)))
    assert out.shape == (H, W) and abs(float(out.mean()) - 123) < 3


def test_plain_image_no_drawing(enc):
    """균일한 영상은 균일한 JPEG으로: 박스·글자 같은 그림이 더해지지 않음."""
    out = decode(enc.encode(img('bgr8', (40, 40, 40))))
    assert int(out.max()) - int(out.min()) <= 3


def test_same_as_plain_cv2_imencode(enc):
    rng = np.random.default_rng(1)
    bgr = rng.integers(0, 256, (H, W, 3), dtype=np.uint8)
    msg = NS(encoding='bgr8', width=W, height=H, step=W * 3, data=bgr.tobytes())
    _, ref = cv2.imencode('.jpg', bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
    assert enc.encode(msg) == ref.tobytes()


@pytest.mark.parametrize('kind', ['bytes', 'bytearray', 'array', 'memoryview', 'list'])
def test_data_types(enc, kind):
    raw = img('bgr8').data
    data = {'bytes': raw, 'bytearray': bytearray(raw), 'array': array.array('B', raw),
            'memoryview': memoryview(raw), 'list': list(raw)}[kind]
    assert enc.encode(img('bgr8', data=data))[:2] == b'\xff\xd8'


def test_real_ros_image_message(enc):
    from sensor_msgs.msg import Image
    m = Image(encoding='rgb8', width=W, height=H, step=W * 3)
    m.data = bytes(W * H * 3)
    m.header.stamp.sec = 7
    assert enc.encode(m)[:2] == b'\xff\xd8'


@pytest.mark.parametrize('change', [
    {'encoding': 'rgba8'}, {'encoding': '16UC1'}, {'encoding': None}, {'encoding': b'rgb8'},
    {'width': 0}, {'height': 0}, {'width': -1}, {'step': W * 3 - 1}, {'step': None},
    {'data': b''}, {'data': bytes(W * 3 * H - 1)}, {'data': None}, {'data': [300]},
])
def test_bad_image_raises_value_error(enc, change):
    m = img('rgb8')
    for k, v in change.items():
        setattr(m, k, v)
    with pytest.raises(ValueError):
        enc.encode(m)


def test_input_not_mutated(enc):
    raw = bytearray(img('rgb8', pad=4).data)
    before = bytes(raw)
    enc.encode(img('rgb8', pad=4, data=raw))
    assert bytes(raw) == before


def test_encoder_has_no_observation_api():
    """C가 더한 관측 저장·그리기 API가 없어야 함 (12-21 제거)."""
    e = ti.JpegEncoder()
    for name in ('observe', 'render', 'annotate', 'clear'):
        assert not hasattr(e, name)


def test_concurrent_encode(enc):
    errors, outs = [], []

    def run():
        try:
            for _ in range(20):
                outs.append(enc.encode(img('rgb8', pad=2)))
        except Exception as exc:  # noqa: B902
            errors.append(exc)
    ts = [threading.Thread(target=run) for _ in range(4)]
    for t in ts:
        t.start()
    for t in ts:
        t.join()
    assert not errors and len(outs) == 80 and len(set(outs)) == 1
