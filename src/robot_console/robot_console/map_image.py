"""
지도(nav_msgs/OccupancyGrid) 화면용 변환 (ROS 불필요, 작업 17).

서버는 `/api/state`에는 메타(상태·번호·크기·해상도·원점)만 싣고, 그림은 `/api/map.png?seq=`로 따로 준다.
값 매핑(받은 값 그대로, 보간·추정 없음):
  -1(미지)              중간 회색
  0 ~ 64(점유 확률 낮음)  밝게 (빈 곳)
  65 이상 100(점유)       어둡게 (장애물)   기준 65는 Nav2 occupied_thresh 기본값 0.65와 같다
  그 밖의 값(-1이 아닌 음수, 100 초과)은 미지로 그린다
행 순서: OccupancyGrid.data는 원점(왼쪽 아래)에서 시작해 x가 먼저, y가 위쪽으로 커진다.
PNG는 위쪽 행이 큰 y가 되도록 위아래를 뒤집어 만든다.
"""
import math

import cv2
import numpy as np

OCCUPIED_THRESHOLD = 65
MAX_SIDE = 4096              # 한 변 상한(셀). 넘으면 거부한다
COLOR_FREE = (238, 242, 242)      # BGR: 밝은 회백색 (빈 곳)
COLOR_OCCUPIED = (59, 52, 47)     # 어두운 청회색 (장애물)
COLOR_UNKNOWN = (201, 195, 191)   # 중간 회색 (미지)


def yaw_of_quaternion(x, y, z, w):
    """쿼터니언의 yaw(rad)."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def grid_problem(width, height, resolution, data_len):
    """지도를 그릴 수 없는 이유 문구를 돌려준다. 그릴 수 있으면 None."""
    if not (isinstance(width, int) and isinstance(height, int)) or width <= 0 or height <= 0:
        return f'지도 크기가 올바르지 않음 ({width}×{height})'
    if width > MAX_SIDE or height > MAX_SIDE:
        return f'지도가 너무 큼 ({width}×{height}, 한 변 {MAX_SIDE} 이하만 지원)'
    ok_res = isinstance(resolution, (int, float)) and math.isfinite(resolution)
    if not ok_res or resolution <= 0:
        return f'해상도가 올바르지 않음 ({resolution})'
    if data_len != width * height:
        return f'지도 데이터 길이가 크기와 맞지 않음 (data {data_len} ≠ {width}×{height})'
    return None


def grid_meta(seq, frame_id, width, height, resolution, origin_x, origin_y, origin_yaw,
              data_len, stamp):
    """`/api/state`에 싣는 지도 메타. error가 있으면 그림이 없다."""
    error = grid_problem(width, height, resolution, data_len)
    return {
        'seq': seq,
        'frame_id': frame_id,
        'width': width, 'height': height,
        'resolution': resolution,
        'origin': {'x': origin_x, 'y': origin_y, 'yaw': origin_yaw},
        'stamp': stamp,
        'occupied_threshold': OCCUPIED_THRESHOLD,
        'valid': error is None,
        'error': error,
    }


def grid_png(width, height, data):
    """지도 data를 PNG 바이트로 바꾼다. 크기가 맞지 않으면 ValueError."""
    problem = grid_problem(width, height, 1.0, len(data))
    if problem:
        raise ValueError(problem)
    arr = np.asarray(data, dtype=np.int16).reshape(height, width)
    img = np.empty((height, width, 3), np.uint8)
    img[:] = COLOR_UNKNOWN
    img[(arr >= 0) & (arr < OCCUPIED_THRESHOLD)] = COLOR_FREE
    img[(arr >= OCCUPIED_THRESHOLD) & (arr <= 100)] = COLOR_OCCUPIED
    img = np.ascontiguousarray(img[::-1])         # 위쪽 행 = 큰 y
    ok, buf = cv2.imencode('.png', img)
    if not ok:
        raise ValueError('PNG 인코딩 실패')
    return buf.tobytes()
