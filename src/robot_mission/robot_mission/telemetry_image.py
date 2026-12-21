"""
C 텔레메트리용 영상 → JPEG 인코더 (그리기 없음).

C 임의, 다른 파트 미합의 — telemetry_server가 카메라 영상을 D로 넘길 때 크기를 줄이려고
JPEG으로만 바꾼다. 사람 박스·라벨 같은 그림은 그리지 않고, B 관측도 담아 두지 않는다
(12-21 main 지시: C가 더한 그리기·관측 저장 제거).

영상 형식: sensor_msgs/Image의 rgb8, bgr8, mono8. step에 줄 끝 여백이 있어도 되고
(step >= width*채널), data는 step*height 이상이어야 한다. 그 밖이면 ValueError.
원본 버퍼는 고치지 않는다. mono8은 흑백 JPEG 그대로, bgr8은 변환 없이, rgb8만 색 순서를 바꾼다.
"""

import cv2
import numpy as np

CHANNELS = {'rgb8': 3, 'bgr8': 3, 'mono8': 1}
DEFAULT_JPEG_QUALITY = 80    # C 임의


def image_pixels(image_msg):
    """
    sensor_msgs/Image 모양 → (ndarray, encoding). 여백을 뺀 보기(view)이며 복사하지 않을 수 있다.

    rgb8·bgr8은 (h, w, 3), mono8은 (h, w). 형식·크기가 맞지 않으면 ValueError.
    """
    enc = getattr(image_msg, 'encoding', None)
    ch = CHANNELS.get(enc) if isinstance(enc, str) else None
    if ch is None:
        raise ValueError(f'지원하지 않는 encoding {enc!r}')
    try:
        h, w, step = (int(image_msg.height), int(image_msg.width), int(image_msg.step))
    except (AttributeError, TypeError, ValueError) as exc:
        raise ValueError(f'잘못된 크기 필드: {exc}') from None
    if h <= 0 or w <= 0 or step < w * ch:
        raise ValueError(f'잘못된 크기 {w}x{h} step={step}')
    data = image_msg.data
    try:
        buf = np.frombuffer(data, dtype=np.uint8)   # bytes·bytearray·array.array·memoryview
    except TypeError:
        try:
            buf = np.frombuffer(bytes(data), dtype=np.uint8)   # list 등: 0~255 밖이면 ValueError
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError(f'잘못된 data: {exc}') from None
    if buf.size < step * h:
        raise ValueError(f'data {buf.size} < step*height {step * h}')
    rows = buf[:step * h].reshape(h, step)[:, :w * ch]
    return (rows if ch == 1 else rows.reshape(h, w, 3)), enc


class JpegEncoder:
    """영상 메시지를 JPEG 바이트로만 바꾼다. 상태가 없어 여러 스레드에서 같이 써도 된다."""

    def __init__(self, jpeg_quality=DEFAULT_JPEG_QUALITY):
        if type(jpeg_quality) is not int or not 1 <= jpeg_quality <= 100:
            raise ValueError(f'jpeg_quality는 1~100 정수여야 함: {jpeg_quality!r}')
        self.jpeg_quality = jpeg_quality
        self._params = [int(cv2.IMWRITE_JPEG_QUALITY), jpeg_quality]

    def encode(self, image_msg):
        """sensor_msgs/Image → JPEG bytes. 형식 오류나 인코딩 실패는 ValueError."""
        pixels, enc = image_pixels(image_msg)
        if enc == 'rgb8':
            pixels = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)   # 새 배열, 원본 그대로
        elif not pixels.flags['C_CONTIGUOUS']:
            pixels = np.ascontiguousarray(pixels)             # 줄 끝 여백이 있을 때만 복사
        ok, out = cv2.imencode('.jpg', pixels, self._params)
        if not ok:
            raise ValueError('JPEG 인코딩 실패')
        return out.tobytes()
