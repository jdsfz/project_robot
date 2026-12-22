"""
사람 박스 → 지면 위치 (탑재 카메라, 평평한 바닥 가정). 상세설계서 7.2절.

사람 박스 아래쪽 가운데(발밑)를 카메라 광선으로 바꾸고, 촬영 시각의
카메라 자세(map → 카메라 광학 좌표계)로 바닥면(z = ground_z)과 만나는 점을
구한다. ROS를 쓰지 않으므로 단위시험에서 그대로 부를 수 있다.

카메라가 바닥에서 약 0.11 m로 낮아, 발밑 몇 픽셀 오차가 먼 거리에서 큰 위치
오차가 된다(3 px → 3 m에서 약 0.5 m, C-1 #9). 그래서 발밑을 pixel_error_px만큼
위·아래로 옮겼을 때의 위치 변화를 '예상 오차'로 계산하고, 거리별 허용 오차를
넘으면 위치를 무효로 한다. 내보내는 위치는 대상 확인용 근사 위치다.

위치를 못 쓰는 사유 (position_valid=false):
- no_calibration: 보정 정보(CameraInfo)가 없거나 영상 크기와 다름
- no_tf: 촬영 시각의 map → 카메라 변환을 구하지 못함
- not_tracked: TRACKED가 아닌 트랙 (끊긴 트랙의 마지막 위치를 반복하지 않음)
- feet_out_of_view: 박스 아래쪽이 화면 아래 끝에 닿아 발밑이 화면 밖일 수 있음
- side_out_of_view: 박스 왼쪽·오른쪽이 화면 옆 끝에 닿아 박스가 잘림 (side_margin_px > 0일 때만, 12-23)
- no_ground_hit: 발밑 광선이 바닥과 만나지 않음 (지평선 위)
- out_of_range: 거리가 max_distance_m 초과
- uncertain: 예상 오차가 그 거리의 허용 오차 초과
- outside_area: 계산한 위치가 area_m(방) 밖

발 가림 보정(높은 고정 카메라용, min_implied_height_m > 0일 때만): 발밑 위치에서
박스 위 끝의 높이를 거꾸로 계산해 그 값보다 낮으면 발이 가려진 것으로 보고,
박스 위 끝(머리)을 키 assumed_height_m로 가정해 투영한다 (12-21). 앉거나
숙인 사람은 키 가정이 틀려 위치가 카메라 쪽으로 당겨진다.
"""

from dataclasses import dataclass, field
import math
from typing import Optional

import numpy as np

NO_CALIBRATION = 'no_calibration'
NO_TF = 'no_tf'
NOT_TRACKED = 'not_tracked'
FEET_OUT_OF_VIEW = 'feet_out_of_view'
SIDE_OUT_OF_VIEW = 'side_out_of_view'
NO_GROUND_HIT = 'no_ground_hit'
OUT_OF_RANGE = 'out_of_range'
UNCERTAIN = 'uncertain'
OUTSIDE_AREA = 'outside_area'


@dataclass
class PositionConfig:
    """위치 산출 값. YAML position 절에서 받는다 (B 제안, OPEN-08 2번 미합의)."""

    ground_z: float = 0.0              # map 좌표계 바닥 높이 (m)
    bottom_margin_px: float = 2.0      # 박스 아래쪽이 화면 아래 끝에서 이 안이면 발밑 잘림
    pixel_error_px: float = 2.0        # 예상 오차 계산에 쓰는 발밑 픽셀 오차
    # 박스 왼쪽·오른쪽이 화면 옆 끝에서 이 안이면 박스가 잘려 아래 끝이 발이 아닐 수 있어 무효 (0이면 끔)
    side_margin_px: float = 0.0
    # 거리별 허용 오차: distance ≤ limit_distances_m[i] 이면 limit_errors_m[i]
    limit_distances_m: list = field(default_factory=lambda: [3.0, 5.0])
    limit_errors_m: list = field(default_factory=lambda: [0.5, 1.0])
    tf_tolerance_sec: float = 0.1      # 촬영 시각 TF가 아직 없을 때 가장 최근 TF를 쓸 수 있는 시각 차

    # 발 가림 보정. 0이면 끔 (낮은 탑재 카메라는 끔)
    min_implied_height_m: float = 0.0  # 발밑 기준으로 계산한 키가 이보다 작으면 머리 기준 사용
    assumed_height_m: float = 1.7      # 머리 기준 투영에 쓰는 키 (안전모 포함)
    # 유효 위치 범위 [x_min, x_max, y_min, y_max] (map). x_min >= x_max면 검사 안 함
    area_m: list = field(default_factory=lambda: [0.0, 0.0, 0.0, 0.0])

    def __post_init__(self):
        self.area_m = [float(v) for v in self.area_m]
        if len(self.area_m) != 4:
            raise ValueError('area_m must be [x_min, x_max, y_min, y_max]')
        self.limit_distances_m = [float(v) for v in self.limit_distances_m]
        self.limit_errors_m = [float(v) for v in self.limit_errors_m]
        if (not self.limit_distances_m
                or len(self.limit_distances_m) != len(self.limit_errors_m)):
            raise ValueError('limit_distances_m and limit_errors_m '
                             'must have the same non-zero length')
        if self.limit_distances_m != sorted(self.limit_distances_m):
            raise ValueError('limit_distances_m must be increasing')

    @property
    def max_distance_m(self):
        return self.limit_distances_m[-1]

    def allowed_error(self, distance):
        """그 거리의 허용 오차. 최대 거리를 넘으면 None."""
        for d, e in zip(self.limit_distances_m, self.limit_errors_m):
            if distance <= d:
                return e
        return None


@dataclass
class CameraModel:
    """핀홀 카메라 (sensor_msgs/CameraInfo의 K·D·크기)."""

    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    dist: tuple = ()                   # 왜곡 계수 (plumb_bob). 모두 0이면 무시

    @classmethod
    def from_camera_info(cls, msg):
        k = msg.k
        if k[0] <= 0 or k[4] <= 0:
            return None
        return cls(int(msg.width), int(msg.height), float(k[0]), float(k[4]),
                   float(k[2]), float(k[5]), tuple(float(d) for d in msg.d))

    def ray(self, u, v):
        """픽셀 → 광학 좌표계 광선 방향 (z 앞, x 오른쪽, y 아래)."""
        if any(self.dist):
            import cv2
            pts = cv2.undistortPoints(
                np.array([[[u, v]]], np.float64),
                np.array([[self.fx, 0, self.cx], [0, self.fy, self.cy],
                          [0, 0, 1]], np.float64),
                np.array(self.dist, np.float64))
            x, y = pts[0, 0]
        else:
            x, y = (u - self.cx) / self.fx, (v - self.cy) / self.fy
        return np.array([x, y, 1.0])


@dataclass
class PositionResult:
    valid: bool
    reason: str = ''
    x: float = 0.0
    y: float = 0.0
    distance: float = 0.0              # 카메라 바로 아래에서 발밑까지 수평 거리 (m)
    expected_error: float = 0.0        # 발밑 pixel_error_px 오차일 때 위치 변화 (m)
    foot_px: tuple = ()                # 사용한 픽셀 (u, v). source='head'면 박스 위 끝
    source: str = 'foot'               # 'foot' 또는 'head' (발 가림 보정)


def transform_matrix(translation, quaternion):
    """(x, y, z), (qx, qy, qz, qw) → 4×4 동차 변환."""
    x, y, z, w = quaternion
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    m = np.eye(4)
    m[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
    m[:3, 3] = translation
    return m


def ground_point(camera, t_map_cam, u, v, ground_z=0.0):
    """픽셀 (u, v)의 광선이 바닥면과 만나는 map 좌표 (x, y). 안 만나면 None."""
    d = t_map_cam[:3, :3] @ camera.ray(u, v)
    o = t_map_cam[:3, 3]
    if d[2] >= -1e-9:
        return None
    s = (ground_z - o[2]) / d[2]
    if s <= 0:
        return None
    p = o + s * d
    return p[0], p[1]


def implied_height(camera, t_map_cam, u, v_top, foot_xy):
    """발이 foot_xy에 있을 때 픽셀 (u, v_top) 광선의 높이 (map z)."""
    d = t_map_cam[:3, :3] @ camera.ray(u, v_top)
    o = t_map_cam[:3, 3]
    run = math.hypot(d[0], d[1])
    if run < 1e-9:
        return math.inf
    return o[2] + math.hypot(foot_xy[0] - o[0], foot_xy[1] - o[1]) / run * d[2]


def estimate(box, camera: Optional[CameraModel], t_map_cam,
             cfg: PositionConfig, frame_size=None):
    """
    사람 박스 (x1, y1, x2, y2) → PositionResult.

    camera가 None이거나 frame_size(가로, 세로)와 다르면 no_calibration,
    t_map_cam(4×4, map ← 카메라 광학)이 None이면 no_tf.
    """
    if camera is None or (frame_size is not None and tuple(frame_size) != (
            camera.width, camera.height)):
        return PositionResult(False, NO_CALIBRATION)
    if t_map_cam is None:
        return PositionResult(False, NO_TF)
    if box is None:
        return PositionResult(False, NOT_TRACKED)
    if cfg.side_margin_px > 0 and (
            box[0] <= cfg.side_margin_px
            or box[2] >= camera.width - cfg.side_margin_px):
        return PositionResult(False, SIDE_OUT_OF_VIEW)
    u = (box[0] + box[2]) / 2.0
    v = float(box[3])
    o = t_map_cam[:3, 3]
    plane, source = cfg.ground_z, 'foot'
    clipped = v >= camera.height - cfg.bottom_margin_px
    head_plane = cfg.ground_z + cfg.assumed_height_m
    if (cfg.min_implied_height_m > 0 and box[1] > cfg.bottom_margin_px
            and o[2] > head_plane):
        foot = ground_point(camera, t_map_cam, u, v, cfg.ground_z)
        if clipped or foot is None or implied_height(
                camera, t_map_cam, u, box[1], foot
        ) - cfg.ground_z < cfg.min_implied_height_m:
            v, plane, source = float(box[1]), head_plane, 'head'
    if source == 'foot' and clipped:
        return PositionResult(False, FEET_OUT_OF_VIEW, foot_px=(u, v))
    p = ground_point(camera, t_map_cam, u, v, plane)
    if p is None:
        return PositionResult(False, NO_GROUND_HIT, foot_px=(u, v))
    distance = math.hypot(p[0] - o[0], p[1] - o[1])
    result = PositionResult(False, '', p[0], p[1], distance, 0.0, (u, v),
                            source)
    limit = cfg.allowed_error(distance)
    if limit is None:
        result.reason = OUT_OF_RANGE
        return result
    x1, x2, y1, y2 = cfg.area_m
    if x1 < x2 and not (x1 <= p[0] <= x2 and y1 <= p[1] <= y2):
        result.reason = OUTSIDE_AREA
        return result
    # 쓴 픽셀을 위·아래로 옮겼을 때 더 큰 위치 변화
    err = 0.0
    for dv in (-cfg.pixel_error_px, cfg.pixel_error_px):
        q = ground_point(camera, t_map_cam, u, v + dv, plane)
        if q is None:
            err = math.inf
            break
        err = max(err, math.hypot(q[0] - p[0], q[1] - p[1]))
    result.expected_error = err
    if err > limit:
        result.reason = UNCERTAIN
        return result
    result.valid = True
    return result
