"""
C 텔레메트리: 카메라 영상에 B 관측(헬멧 판정)을 그려 JPEG로 만든다 (rclpy 의존 없음).

telemetry_server(C)가 쓴다:
    overlay = Overlay()
    overlay.observe(target_observation_array)        # B /perception/observations 콜백
    jpeg, drawn = overlay.render(image_msg)          # A /camera/image_raw 콜백

메시지는 ROS 메시지와 같은 속성 모양(duck typing)이면 된다. 받은 메시지는 고치지 않고,
필요한 값만 복사해 보관한다(메시지 객체를 붙잡아 두지 않음).

그리는 것: 관측마다 bbox(영상 안으로 자른 것), 라벨 '#<track_id> <헬멧 확정 판정> [신뢰도]'.
색은 판정별로 WORN 초록, NOT_WORN 빨강, UNKNOWN 노랑. 판정은 helmet.confirmed_state
(B가 확정한 값)이다. helmet.confidence는 이번 프레임 판정(helmet.state)의 값이라, state가
confirmed_state와 같고 UNKNOWN이 아니며 0..1 유한값일 때만 숫자로 붙인다.

그리지 않는 것 (C 임의, 다른 파트 미합의):
  - 마지막 B 프레임이 CAMERA_OK가 아님(STALE·DISCONNECTED·INVALID·UNKNOWN): 저장분을 비운다
  - camera_id가 expected_camera_id와 다름: 그 프레임은 무시한다(저장분 유지)
  - session_id가 바뀜: 이전 세션 저장분을 버리고 새 프레임으로 바꾼다
  - 관측 track_state가 TRACKED가 아님(TEMPORARILY_LOST·EXPIRED·그 밖)
  - bbox 폭이나 높이가 0이거나, 영상 안으로 자르면 비는 경우
  - 형식이 잘못된 관측(필드 없음·숫자 아님): 그 관측만 버린다
  - 시각: 영상 stamp 기준으로 B 프레임이 ttl_ns(기본 1.0 s, B 5 Hz면 5프레임)보다 오래됐거나
    영상보다 새것(stamp가 영상보다 뒤)이면 그리지 않는다. future_ns(기본 0.5 s)를 넘게 앞서면
    sim 시계가 되돌아간 것(재시작)으로 보고 저장분을 비운다. 관측의 valid_until이 0보다 크고 영상 stamp가
    그 시각을 지났으면 그 관측만 그리지 않는다.
  - max_boxes(기본 32)보다 많으면 앞의 max_boxes개만 그린다.

영상 형식: rgb8, bgr8, mono8 (step에 줄 끝 여백이 있어도 됨). 그 밖의 형식이나 크기가 맞지
않으면 ValueError를 던진다. 잠금은 저장·복사하는 동안만 잡고, 그리기와 JPEG 인코딩은 잠금
밖에서 한다.
"""

import threading

import cv2

import numpy as np

NS_PER_SEC = 1_000_000_000

SOURCE_CAMERA_OK = 1
TRACK_TRACKED, TRACK_TEMPORARILY_LOST, TRACK_EXPIRED = 1, 2, 3
PPE_UNKNOWN, PPE_WORN, PPE_NOT_WORN = 0, 1, 2
PPE_NAMES = {PPE_UNKNOWN: 'UNKNOWN', PPE_WORN: 'WORN', PPE_NOT_WORN: 'NOT_WORN'}
# BGR. C 임의, 다른 파트 미합의
PPE_COLORS = {PPE_WORN: (0, 200, 0), PPE_NOT_WORN: (0, 0, 255), PPE_UNKNOWN: (0, 215, 255)}

DEFAULT_CAMERA_ID = 'raspbot_cam_0'
DEFAULT_TTL_NS = NS_PER_SEC            # C 임의, 다른 파트 미합의
DEFAULT_FUTURE_NS = NS_PER_SEC // 2    # C 임의, 다른 파트 미합의
DEFAULT_MAX_BOXES = 32                 # C 임의, 다른 파트 미합의
DEFAULT_JPEG_QUALITY = 80              # C 임의, 다른 파트 미합의
HEAD_FRAC = 0.25        # bbox 위쪽 이 비율을 머리(헬멧) 영역으로 보고 라벨이 덮지 않게 함. C 임의
LABEL_PAD = 2           # 라벨 배경 안쪽 여백(px). C 임의
LABEL_GAP = 3           # 상자 테두리와 라벨 사이 간격(px, 테두리 두께에 더함). C 임의

_CHANNELS = {'rgb8': 3, 'bgr8': 3, 'mono8': 1}


def stamp_ns(stamp):
    """builtin_interfaces/Time 모양 → ns. 형식이 잘못되면 ValueError."""
    sec, nsec = stamp.sec, stamp.nanosec
    for v in (sec, nsec):
        if not isinstance(v, int) or isinstance(v, bool):
            raise ValueError(f'잘못된 시각 sec={sec!r} nanosec={nsec!r}')
    if sec < 0 or not 0 <= nsec < NS_PER_SEC:
        raise ValueError(f'잘못된 시각 sec={sec!r} nanosec={nsec!r}')
    return sec * NS_PER_SEC + nsec


def _box(obs):
    """관측 하나 → 그릴 값 튜플, 그리지 않을 관측이면 None."""
    try:
        if obs.track_state != TRACK_TRACKED:
            return None
        roi = obs.bbox
        x, y, w, h = (int(roi.x_offset), int(roi.y_offset), int(roi.width), int(roi.height))
        if w <= 0 or h <= 0 or x < 0 or y < 0:
            return None
        state = int(obs.helmet.confirmed_state)
        if state not in PPE_NAMES:
            state = PPE_UNKNOWN
        # confidence는 이번 프레임(state)의 값이다. 확정 판정과 같고 UNKNOWN이 아니며
        # 0..1 유한값일 때만 숫자를 보인다. 그 밖에는 None(라벨에 숫자 없음).
        conf = None
        raw = float(obs.helmet.confidence)
        if state != PPE_UNKNOWN and int(obs.helmet.state) == state and 0.0 <= raw <= 1.0:
            conf = raw
        valid_until = stamp_ns(obs.valid_until)
        return (int(obs.track_id), state, conf, x, y, w, h, valid_until)
    except (AttributeError, TypeError, ValueError, OverflowError):
        return None


def head_rect(box, thick=1):
    """머리 영역: bbox (x0, y0, x1, y1) 포함 좌표 → (x0, y0, x1, y_head) 포함 좌표."""
    x0, y0, x1, y1 = box
    return (x0, y0, x1, min(y1, y0 + max(1, round((y1 - y0 + 1) * HEAD_FRAC)) - 1 + thick))


def _overlaps(a, b):
    return not (a[2] < b[0] or b[2] < a[0] or a[3] < b[1] or b[3] < a[1])


def place_label(box, size, img_size, thick=1):
    """
    라벨 배경 사각형 (lx0, ly0, lx1, ly1, 포함 좌표)을 정한다. 머리 영역을 덮지 않는 자리 우선.

    box = 영상 안으로 자른 bbox (x0, y0, x1, y1), size = 라벨 배경 (폭, 높이: 글자 높이 + baseline
    + 여백), img_size = (w, h). 순서: ① 상자 위(테두리 + 간격) ② 상자 왼쪽 바깥 ③ 오른쪽 바깥
    ④ 상자 아래 ⑤ 상자 안 아래쪽(머리 영역 아래일 때) ⑥ 영상 아래 가장자리(머리와 겹치면
    영상 위 가장자리). 영상보다 넓은 라벨은 왼쪽에 붙인다.
    """
    x0, y0, x1, y1 = box
    lw, lh = size
    w, h = img_size
    off = thick + LABEL_GAP
    head = head_rect(box, thick)

    def clamp_x(x):
        return max(0, min(x, w - lw))

    def clamp_y(y):
        return max(0, min(y, h - lh))

    cands = [
        (clamp_x(x0), y0 - off - lh) if y0 - off - lh >= 0 else None,          # ① 위
        (x0 - off - lw, clamp_y(y0)) if x0 - off - lw >= 0 else None,          # ② 왼쪽
        (x1 + off, clamp_y(y0)) if x1 + off + lw <= w else None,               # ③ 오른쪽
        (clamp_x(x0), y1 + off) if y1 + off + lh <= h else None,               # ④ 아래
        (clamp_x(x0 + off), y1 - off - lh + 1) if lw <= w else None,           # ⑤ 상자 안 아래
        (clamp_x(x0), h - lh),                                                  # ⑥ 영상 아래
        (clamp_x(x0), 0),                                                       # ⑦ 영상 위
    ]
    first = None
    for c in cands:
        if c is None or c[1] < 0:
            continue
        r = (c[0], c[1], c[0] + lw - 1, c[1] + lh - 1)
        first = first or r
        if not _overlaps(r, head):
            return r
    return first


def draw_scale(width):
    """영상 폭 → (글자 크기, 상자 테두리 두께)."""
    return max(0.4, min(1.0, width / 800.0)), (2 if width >= 400 else 1)


def label_size(label, scale):
    """라벨 배경 (폭, 높이) = 글자 + baseline + 여백(위아래·좌우)."""
    (tw, th), base = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, scale, 1)
    return tw + 2 * LABEL_PAD, th + base + 2 * LABEL_PAD


def image_to_bgr(image_msg):
    """sensor_msgs/Image 모양 → 새 BGR ndarray (원본 버퍼는 고치지 않음)."""
    enc = image_msg.encoding
    ch = _CHANNELS.get(enc)
    if ch is None:
        raise ValueError(f'지원하지 않는 encoding {enc!r}')
    h, w, step = int(image_msg.height), int(image_msg.width), int(image_msg.step)
    if h <= 0 or w <= 0 or step < w * ch:
        raise ValueError(f'잘못된 크기 {w}x{h} step={step}')
    try:
        buf = np.frombuffer(image_msg.data, dtype=np.uint8)   # bytes·array.array·memoryview
    except TypeError:
        buf = np.asarray(image_msg.data, dtype=np.uint8).ravel()   # list 등
    if buf.size < step * h:
        raise ValueError(f'data {buf.size} < step*height {step * h}')
    rows = buf[:step * h].reshape(h, step)[:, :w * ch]
    if ch == 1:
        return cv2.cvtColor(np.ascontiguousarray(rows), cv2.COLOR_GRAY2BGR)
    img = rows.reshape(h, w, 3)
    if enc == 'rgb8':
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    return img.copy()


class Overlay:
    """B 관측을 보관했다가 영상에 그린다. 여러 스레드에서 observe·render를 불러도 된다."""

    def __init__(self, expected_camera_id=DEFAULT_CAMERA_ID, ttl_ns=DEFAULT_TTL_NS,
                 future_ns=DEFAULT_FUTURE_NS, max_boxes=DEFAULT_MAX_BOXES,
                 jpeg_quality=DEFAULT_JPEG_QUALITY):
        """기본값은 모두 C 임의, 다른 파트 미합의."""
        self.expected_camera_id = expected_camera_id
        self.ttl_ns = int(ttl_ns)
        self.future_ns = int(future_ns)
        self.max_boxes = int(max_boxes)
        self.jpeg_quality = int(jpeg_quality)
        self._lock = threading.Lock()
        self._latest = None      # (stamp_ns, session_id, tuple(boxes)) 또는 None
        self.dropped = {}        # 이유별 무시 횟수 (진단용)

    def _drop(self, why):
        self.dropped[why] = self.dropped.get(why, 0) + 1

    def clear(self):
        """보관한 관측을 버린다."""
        with self._lock:
            self._latest = None

    def observe(self, msg):
        """B TargetObservationArray 하나를 반영한다. 보관했으면 True."""
        try:
            camera_id = msg.camera_id
            session = msg.session_id
            status = msg.source_status
            t = stamp_ns(msg.header.stamp)
            observations = list(msg.observations)
        except (AttributeError, TypeError, ValueError):
            self._drop('bad_frame')
            return False
        if self.expected_camera_id and camera_id != self.expected_camera_id:
            self._drop('camera_mismatch')
            return False
        if status != SOURCE_CAMERA_OK:
            self._drop('source_not_ok')
            self.clear()
            return False
        boxes = []
        for obs in observations:
            b = _box(obs)
            if b is None:
                self._drop('bad_or_untracked_obs')
            else:
                boxes.append(b)
        with self._lock:
            # 세션이 바뀌거나 시각이 되돌아가도(sim 재시작) 새 프레임이 이긴다: 항상 최신 수신으로 교체
            self._latest = (t, session, tuple(boxes))
        return True

    def _snapshot(self):
        with self._lock:
            return self._latest

    def render(self, image_msg):
        """영상에 유효한 최근 B 관측을 그린다 → (jpeg_bytes, 그린 상자 수)."""
        img = image_to_bgr(image_msg)
        try:
            img_t = stamp_ns(image_msg.header.stamp)
        except (AttributeError, TypeError, ValueError):
            img_t = None
        drawn = self.annotate(img, img_t)
        ok, enc = cv2.imencode('.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality])
        if not ok:
            raise ValueError('JPEG 인코딩 실패')
        return enc.tobytes(), drawn

    def annotate(self, img, img_t):
        """BGR ndarray img(영상 stamp img_t ns, 모르면 None)에 제자리로 그린다 → 그린 수."""
        latest = self._snapshot()
        if latest is None or img_t is None:
            return 0
        obs_t, _session, boxes = latest
        if obs_t > img_t:
            # 영상보다 새 관측은 이 영상에 그리지 않는다. 많이 앞서면 시계가 되돌아간 것
            # (sim 재시작)으로 보고 옛 관측을 버린다.
            if obs_t - img_t > self.future_ns:
                self._drop('clock_reset')
                with self._lock:
                    if self._latest is latest:
                        self._latest = None
            else:
                self._drop('newer_than_image')
            return 0
        if img_t - obs_t > self.ttl_ns:
            self._drop('stale')
            return 0
        return self._draw(img, boxes, img_t)

    def _draw(self, img, boxes, img_t):
        h, w = img.shape[:2]
        scale, thick = draw_scale(w)
        drawn = 0
        for track_id, state, conf, x, y, bw, bh, valid_until in boxes:
            if drawn >= self.max_boxes:
                break
            if valid_until > 0 and img_t > valid_until:
                continue
            x0, y0 = min(x, w), min(y, h)
            x1, y1 = min(x + bw, w) - 1, min(y + bh, h) - 1
            if x1 <= x0 or y1 <= y0:
                continue
            color = PPE_COLORS[state]
            cv2.rectangle(img, (x0, y0), (x1, y1), color, thick)
            label = f'#{track_id} {PPE_NAMES[state]}' + ('' if conf is None else f' {conf:.2f}')
            size = label_size(label, scale)
            lx0, ly0, lx1, ly1 = place_label((x0, y0, x1, y1), size, (w, h), thick)
            cv2.rectangle(img, (lx0, ly0), (lx1, ly1), color, cv2.FILLED)
            text_color = (255, 255, 255) if state == PPE_NOT_WORN else (0, 0, 0)
            (_tw, th), _base = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, scale, 1)
            cv2.putText(img, label, (lx0 + LABEL_PAD, ly0 + LABEL_PAD + th),
                        cv2.FONT_HERSHEY_SIMPLEX, scale, text_color, 1, cv2.LINE_AA)
            drawn += 1
        return drawn
