"""
영상 입력 어댑터 (상세설계서 5장, 9장 video_input).

ROS Image, 압축 영상(CompressedImage), 저장 영상 파일을 같은 Frame으로
바꿔 콜백에 넘긴다. 프레임마다 camera_id와 촬영 시각(stamp)을 붙인다.

  image       sensor_msgs/Image        stamp = 메시지 header.stamp
  compressed  sensor_msgs/CompressedImage (예: /camera/image_raw/compressed)
                                       stamp = 메시지 header.stamp
  file        저장 영상 파일 (OpenCV로 읽음)
                                       stamp = 읽은 시각(노드 시계).
                                       원본 재생 위치는 Frame.source에 남김

frame_id는 메시지 값을 쓰고, 비어 있으면 파라미터 기본값을 쓴다.
"""

from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image

INPUT_TYPES = ('image', 'compressed', 'file')

# encoding → (채널 수, BGR로 바꾸는 OpenCV 코드 또는 None)
_ENCODINGS = {
    'bgr8': (3, None),
    'rgb8': (3, cv2.COLOR_RGB2BGR),
    'mono8': (1, cv2.COLOR_GRAY2BGR),
    'bgra8': (4, cv2.COLOR_BGRA2BGR),
    'rgba8': (4, cv2.COLOR_RGBA2BGR),
}


@dataclass
class Frame:
    """입력원과 상관없는 프레임 한 장."""

    camera_id: str
    frame_id: str
    stamp: float            # 촬영 시각 (초). 0이면 없음
    received: float         # 수신 시각 (초, steady 시계)
    width: int
    height: int
    encoding: str
    image: Optional[np.ndarray]   # 원래 encoding 그대로. 해석 못 하면 None
    seq: int
    source: str = ''        # 파일 입력이면 '경로#프레임번호'
    # 아래 셋은 진단 로그 전용, 노드가 채운다 (received_ros는 노드 시계, 나머지는 steady)
    received_ros: float = 0.0
    infer_start: float = 0.0
    infer_end: float = 0.0

    @property
    def empty(self):
        return self.image is None or self.image.size == 0

    def to_bgr(self):
        """인식 모듈용 BGR 영상. 해석할 수 없으면 None."""
        if self.empty:
            return None
        conv = _ENCODINGS.get(self.encoding, (None, None))[1]
        return self.image if conv is None else cv2.cvtColor(self.image, conv)


def stamp_to_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def image_msg_to_array(msg):
    """sensor_msgs/Image → numpy (H, W[, C]). 지원하지 않거나 깨진 영상이면 None."""
    spec = _ENCODINGS.get(msg.encoding)
    if spec is None or msg.width == 0 or msg.height == 0:
        return None
    ch = spec[0]
    row = msg.width * ch
    if msg.step < row or len(msg.data) < msg.step * msg.height:
        return None
    buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    arr = buf[:msg.step * msg.height].reshape(msg.height, msg.step)[:, :row]
    shape = (msg.height, msg.width) if ch == 1 else (msg.height, msg.width, ch)
    return arr.reshape(shape)


def compressed_msg_to_array(msg):
    """sensor_msgs/CompressedImage → BGR numpy. 해석 실패면 None."""
    if not msg.data:
        return None
    buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    return cv2.imdecode(buf, cv2.IMREAD_COLOR)


class _Source:

    def __init__(self, node, camera_id, frame_id, callback):
        self.node = node
        self.camera_id = camera_id
        self.default_frame_id = frame_id
        self.callback = callback
        self.seq = 0
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)

    def now(self):
        """노드 시계 (use_sim_time이면 시뮬레이션 시각)."""
        return self.node.get_clock().now().nanoseconds * 1e-9

    def emit(self, stamp, frame_id, width, height, encoding, image, source=''):
        self.seq += 1
        self.callback(Frame(
            camera_id=self.camera_id,
            frame_id=frame_id or self.default_frame_id,
            stamp=stamp,
            received=self.steady.now().nanoseconds * 1e-9,
            width=width,
            height=height,
            encoding=encoding,
            image=image,
            seq=self.seq,
            source=source,
        ))

    def describe(self):
        raise NotImplementedError


class RosImageSource(_Source):

    def __init__(self, node, camera_id, frame_id, callback, topic,
                 qos=qos_profile_sensor_data):
        super().__init__(node, camera_id, frame_id, callback)
        self.topic = topic
        node.create_subscription(
            Image, topic, self._on_msg, qos)

    def _on_msg(self, msg):
        self.emit(stamp_to_sec(msg.header.stamp), msg.header.frame_id,
                  msg.width, msg.height, msg.encoding,
                  image_msg_to_array(msg))

    def describe(self):
        return f'image topic {self.topic}'


class RosCompressedSource(_Source):

    def __init__(self, node, camera_id, frame_id, callback, topic,
                 qos=qos_profile_sensor_data):
        super().__init__(node, camera_id, frame_id, callback)
        self.topic = topic
        node.create_subscription(
            CompressedImage, topic, self._on_msg, qos)

    def _on_msg(self, msg):
        img = compressed_msg_to_array(msg)
        h, w = img.shape[:2] if img is not None else (0, 0)
        self.emit(stamp_to_sec(msg.header.stamp), msg.header.frame_id,
                  w, h, 'bgr8', img)

    def describe(self):
        return f'compressed topic {self.topic}'


class FileSource(_Source):
    """저장 영상 파일을 원본 프레임률(또는 지정 주기)로 재생한다."""

    def __init__(self, node, camera_id, frame_id, callback, path,
                 rate_hz=0.0, loop=False):
        super().__init__(node, camera_id, frame_id, callback)
        self.path = path
        self.loop = loop
        self.cap = cv2.VideoCapture(path)
        if not self.cap.isOpened():
            raise ValueError(f'cannot open video file {path!r}')
        fps = self.cap.get(cv2.CAP_PROP_FPS) or 0.0
        self.rate_hz = rate_hz if rate_hz > 0 else (fps if fps > 0 else 15.0)
        self.index = 0
        self.finished = False
        self.timer = node.create_timer(1.0 / self.rate_hz, self._on_timer)

    def _on_timer(self):
        ok, img = self.cap.read()
        if not ok and self.loop:
            self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            self.index = 0
            ok, img = self.cap.read()
        if not ok:
            # 파일 끝: 더 내보내지 않으면 frame_health가 DISCONNECTED로 본다
            if not self.finished:
                self.node.get_logger().info(f'video file ended: {self.path}')
                self.finished = True
            self.timer.cancel()
            return
        h, w = img.shape[:2]
        self.emit(self.now(), '', w, h, 'bgr8', img,
                  source=f'{self.path}#{self.index}')
        self.index += 1

    def describe(self):
        return f'file {self.path} @ {self.rate_hz:.1f}Hz loop={self.loop}'


def image_qos(reliability):
    """
    영상 구독 QoS. 'best_effort'(센서 기본) 또는 'reliable'.

    reliable은 발행자도 RELIABLE이어야 연결된다.
    """
    if reliability == 'best_effort':
        return qos_profile_sensor_data
    if reliability == 'reliable':
        return QoSProfile(depth=qos_profile_sensor_data.depth,
                          reliability=ReliabilityPolicy.RELIABLE)
    raise ValueError(f'unknown image reliability {reliability!r}; '
                     "choose 'best_effort' or 'reliable'")


def make_source(node, input_type, camera_id, frame_id, callback,
                topic='', file_path='', file_rate_hz=0.0, file_loop=False,
                reliability='best_effort'):
    """input_type에 맞는 입력원을 만든다."""
    if input_type == 'image':
        return RosImageSource(node, camera_id, frame_id, callback, topic,
                              image_qos(reliability))
    if input_type == 'compressed':
        return RosCompressedSource(node, camera_id, frame_id, callback, topic,
                                   image_qos(reliability))
    if input_type == 'file':
        return FileSource(node, camera_id, frame_id, callback, file_path,
                          file_rate_hz, file_loop)
    raise ValueError(
        f'unknown input_type {input_type!r}; choose from {INPUT_TYPES}')
