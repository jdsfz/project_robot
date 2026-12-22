"""
카메라 영상 수신 방식 선택과 압축 영상 변환 (ROS 불필요, 순수 함수).

D는 한 번에 한 방식만 구독한다 (docs D-B1 B 추가 의견 2026-12-18).
  raw         {접두어}/camera/image_raw             sensor_msgs/Image
  compressed  {접두어}/camera/image_raw/compressed  sensor_msgs/CompressedImage
압축 메시지에는 해상도가 없으므로 디코드하지 않는 한 만들어 내지 않는다 (P7).
"""
import cv2
import numpy as np

TRANSPORTS = ('raw', 'compressed')
RELIABILITIES = ('auto', 'reliable', 'best_effort')
JPEG_MAGIC = b'\xff\xd8'


def check_transport(value, name='camera_transport'):
    """camera_transport(또는 name) 값을 검사한다. 모르는 값이면 ValueError (조용히 raw로 바꾸지 않는다)."""
    if value not in TRANSPORTS:
        raise ValueError(
            f"{name}={value!r}: 'raw' 또는 'compressed'만 지원한다")
    return value


def check_reliability(value):
    """camera_reliability 값을 검사한다. 모르는 값이면 ValueError (조용히 바꾸지 않는다)."""
    if value not in RELIABILITIES:
        raise ValueError(
            f"camera_reliability={value!r}: 'auto', 'reliable', 'best_effort'만 지원한다")
    return value


def check_camera_wait(wait_sec, body_read_timeout):
    """
    camera_wait_sec를 검사한다 (작업 15 R4). 0 이하이거나 http_body_read_timeout 이상이면 ValueError.

    기다림이 소켓 읽기 기한보다 길면 기다리는 동안 연결이 끊기기 때문이다.
    """
    if not 0 < wait_sec < body_read_timeout:
        raise ValueError(
            f'camera_wait_sec={wait_sec!r}: 0보다 크고 http_body_read_timeout'
            f'({body_read_timeout!r})보다 작아야 한다')
    return wait_sec


def is_jpeg_format(fmt):
    """CompressedImage.format이 JPEG인지. 'jpeg', 'rgb8; jpeg compressed bgr8' 모두 해당."""
    low = (fmt or '').lower()
    return 'jpeg' in low or 'jpg' in low


def compressed_value(fmt, data_len, stamp):
    """압축 영상 수신 기록 값. 해상도는 메시지에 없으므로 None이다."""
    return {'transport': 'compressed', 'format': fmt, 'bytes': int(data_len),
            'width': None, 'height': None, 'encoding': None, 'stamp': stamp}


def raw_value(width, height, encoding, stamp):
    """비압축 영상 수신 기록 값 (기존 키는 그대로, transport만 추가)."""
    return {'transport': 'raw', 'width': width, 'height': height,
            'encoding': encoding, 'stamp': stamp}


def compressed_to_jpeg(fmt, data, quality=70):
    """
    압축 영상 바이트를 JPEG로 낸다. (바이트 또는 None, 실패 이유 또는 None).

    JPEG면 받은 바이트를 그대로 돌려준다(다시 인코딩하지 않음). 그 밖의 형식은 디코드한 뒤
    JPEG로 바꾼다. 빈 데이터·디코드 실패는 (None, 이유).
    JPEG는 시작 표지(FF D8)만 확인하고 내용이 온전한지는 검사하지 않는다.
    """
    data = bytes(data)
    if not data:
        return None, '빈 데이터'
    if is_jpeg_format(fmt) and data.startswith(JPEG_MAGIC):
        return data, None
    arr = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    if arr is None:
        return None, f'디코드 실패 (format={fmt!r}, {len(data)}바이트)'
    ok, buf = cv2.imencode('.jpg', arr, [cv2.IMWRITE_JPEG_QUALITY, int(quality)])
    if not ok:
        return None, 'JPEG 인코딩 실패'
    return buf.tobytes(), None
