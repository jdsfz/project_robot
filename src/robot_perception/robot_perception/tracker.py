"""
사람 임시 추적과 연속 관측 확정 (ROS·모델 불필요).

입력은 처리한 프레임의 촬영 시각과 association의 사람별 판정 결과
(PersonResult 목록)이다. 사람 박스를 프레임 사이에 이어 붙여 세션 안에서만
유효한 임시 track_id를 주고, 트랙 상태와 품목별 확정 상태를 만든다
(상세설계서 6.3절, VIS-03·04·06, C-1 #5·#7).

트랙 상태
  (후보)            새로 나타난 사람. min_hits 프레임 연속 검출되면 TRACKED가
                    되며 그때 track_id를 받는다. 그 전에 놓치면 버린다
                    (한두 프레임짜리 거짓 검출을 내보내지 않음). 발행 안 함
  TRACKED           이번 프레임에 검출됨
  TEMPORARILY_LOST  이번 프레임에 못 찾음. 다시 찾으면 같은 ID로 TRACKED
  EXPIRED           놓친 지 expire_after_sec 초과. 다시 이어 붙이지 않고
                    expired_report_sec 동안 EXPIRED로 알린 뒤 지운다

연결
  살아 있는 트랙(후보·TRACKED·TEMPORARILY_LOST)의 예상 박스와 이번 사람
  박스의 IoU가 큰 쌍부터 하나씩 짝짓는다 (iou_match 이상만). 짝이 없는
  사람은 새 후보가 된다. 오래 가려진 뒤 다른 곳에서 나타난 사람은 새 ID를
  받을 수 있다. 같은 사람인지 다시 확인하는 일은 C가 한다 (C-1 #6).
  예상 박스는 마지막 박스를 박스 위 가운데의 이동 속도만큼 옮긴 것이다
  (12-21, 교차·빠른 이동 대비). 발밑은 가구에 가려 흔들려 쓰지 않는다.

겹침 (12-21)
  두 트랙의 겹친 넓이가 작은 박스의 overlap_ratio 이상이면 ID가 바뀌었을 수
  있다고 본다. 겹치기 시작할 때와 떨어질 때 확정 이력을 비워, 다른 사람의
  판정으로 확정되지 않게 한다. 계속 겹쳐 서 있으면 다시 시간 창을 채운 뒤
  확정한다.

출력 규칙
  TRACKED           이번 프레임 판정, bbox, last_seen = 촬영 시각,
                    valid_until = 촬영 시각 + validity_sec (C-1 #7)
  TEMPORARILY_LOST  끊긴 트랙의 마지막 PPE 상태·위치를 현재 값처럼 반복하지
  / EXPIRED         않는다: helmet은 UNKNOWN(track_lost), bbox 없음,
                    확정 상태 UNKNOWN, valid_until = last_seen (이미 만료)

연속 관측 확정 (C-1 #5, C v0.5대로 B가 확정한다고 가정, 12-15)
  TRACKED 트랙만 확정한다. 최근 confirm_window_sec 동안 이 트랙이 검출된
  프레임의 판정(UNKNOWN 포함) 중 같은 상태가 confirm_ratio 이상이면 그 상태로
  확정한다. 트랙이 생긴 지 confirm_window_sec가 지나지 않았거나 시간 창 안의
  판정이 confirm_min_samples보다 적으면 확정하지 않는다(UNKNOWN). 확정은
  프레임마다 다시 계산하므로 판정이 바뀌면 확정도 풀린다.
  TEMPORARILY_LOST에서 다시 찾으면 이력을 비우고 그때부터 시간 창을 다시
  채운다. 끊기기 전 판정으로 바로 확정하지 않고, 창이 덜 찬 상태에서 확정이
  켜졌다 꺼졌다 하지 않게 하기 위함이다 (12-15 클립 시험에서 확인).

시각은 촬영 시각(초, float)이다. 이전보다 늦지 않은 촬영 시각의 프레임은
무시한다(None을 돌려줌). 세션이 바뀌면 reset()으로 ID를 1부터 다시 준다.
"""

from collections import deque
from dataclasses import dataclass, field

from robot_perception.association import (
    NOT_WORN, PpeResult, UNKNOWN, WORN)

# TargetObservation.track_state와 같은 값
TRACKED = 1
TEMPORARILY_LOST = 2
EXPIRED = 3
TRACK_STATE_NAMES = {TRACKED: 'TRACKED',
                     TEMPORARILY_LOST: 'TEMPORARILY_LOST',
                     EXPIRED: 'EXPIRED'}

TENTATIVE = 0                         # 내부 전용 (발행 안 함)
TRACK_LOST = 'track_lost'             # 끊긴 트랙의 판정 불가 사유
_EPS = 1e-6                           # 시각 비교 허용 오차 (부동소수 오차)


@dataclass
class TrackerConfig:
    """추적·확정 시간값. 값은 YAML에서 받는다 (코드 상수 금지, 6.3절)."""

    iou_match: float = 0.3            # 이전 박스와 IoU가 이 이상이어야 같은 트랙
    min_hits: int = 2                 # 연속 검출 수가 이 이상이면 TRACKED
    expire_after_sec: float = 3.0     # 놓친 지 이 시간 초과면 EXPIRED
    expired_report_sec: float = 1.0   # EXPIRED를 알리는 시간
    validity_sec: float = 1.0         # valid_until = 촬영 시각 + 이 값 (C-1 #7)
    confirm_window_sec: float = 2.0   # 확정 시간 창
    confirm_ratio: float = 0.7        # 시간 창 안 같은 상태 비율
    confirm_min_samples: int = 6      # 시간 창 안 최소 판정 수
    velocity_gain: float = 0.5        # 새 이동량을 속도에 반영하는 비율. 0이면 예측 안 함
    predict_max_sec: float = 1.0      # 놓친 트랙을 이 시간까지만 앞으로 옮김
    overlap_ratio: float = 0.2        # 겹침으로 보는 비율. 0이면 검사 안 함

    def __post_init__(self):
        if not 0.5 < self.confirm_ratio <= 1.0:
            # 0.5 이하면 WORN·NOT_WORN이 동시에 확정될 수 있다
            raise ValueError('confirm_ratio must be in (0.5, 1.0]')
        if self.min_hits < 1 or self.confirm_min_samples < 1:
            raise ValueError('min_hits, confirm_min_samples must be >= 1')


@dataclass
class TrackOutput:
    """발행할 트랙 하나. TargetObservation 한 개에 대응."""

    track_id: int
    track_state: int
    helmet: PpeResult
    helmet_confirmed: int             # 확정 상태 (UNKNOWN/WORN/NOT_WORN)
    box: tuple                        # (x1, y1, x2, y2). 끊긴 트랙은 None
    first_seen: float
    last_seen: float
    valid_until: float


@dataclass
class _Track:
    box: tuple
    first_seen: float
    last_seen: float
    result: object                    # 마지막 PersonResult
    confirm_since: float = 0.0        # 확정 시간 창을 채우기 시작한 시각
    state: int = TENTATIVE
    track_id: int = 0
    hits: int = 1
    expired_at: float = 0.0
    history: deque = field(default_factory=deque)   # (촬영 시각, 헬멧 상태)
    velocity: tuple = (0.0, 0.0)      # 박스 위 가운데 이동 속도 (px/s)
    crowded: bool = False             # 지난 프레임에 다른 트랙과 겹쳤는지


def iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = ((a[2] - a[0]) * (a[3] - a[1])
             + (b[2] - b[0]) * (b[3] - b[1]) - inter)
    return inter / union if union > 0 else 0.0


def overlap(a, b):
    """겹친 넓이 / 작은 박스 넓이 (앞사람이 먼 사람을 가리는 경우도 크게 나옴)."""
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    small = min((a[2] - a[0]) * (a[3] - a[1]), (b[2] - b[0]) * (b[3] - b[1]))
    return ix * iy / small if small > 0 else 0.0


class Tracker:
    """세션 하나의 사람 트랙 목록."""

    def __init__(self, cfg=None):
        self.cfg = cfg or TrackerConfig()
        self.reset()

    def reset(self):
        """새 세션: 트랙을 모두 지우고 ID를 1부터 다시 준다."""
        self.tracks = []
        self.next_id = 1
        self.last_stamp = None

    def update(self, stamp, people):
        """
        프레임 하나 반영. 발행할 TrackOutput 목록(ID 순)을 돌려준다.

        people은 association.FrameResult.people (PersonResult 목록).
        촬영 시각이 이전 프레임보다 늦지 않으면 아무것도 바꾸지 않고 None.
        """
        if self.last_stamp is not None and stamp <= self.last_stamp:
            return None
        self.last_stamp = stamp
        cfg = self.cfg

        live = [t for t in self.tracks if t.state != EXPIRED]
        pairs = sorted(
            ((iou(self._predict(t, stamp), p.person.box), ti, pi)
             for ti, t in enumerate(live) for pi, p in enumerate(people)),
            reverse=True)
        used_t, used_p = set(), set()
        for score, ti, pi in pairs:
            if score < cfg.iou_match:
                break
            if ti in used_t or pi in used_p:
                continue
            used_t.add(ti)
            used_p.add(pi)
            self._hit(live[ti], people[pi], stamp)

        for ti, t in enumerate(live):
            if ti not in used_t:
                self._miss(t, stamp)
        for pi, p in enumerate(people):
            if pi not in used_p:
                t = _Track(p.person.box, stamp, stamp, p, stamp)
                t.history.append((stamp, p.helmet.state))
                self._promote(t)
                self.tracks.append(t)

        keep = []
        for t in self.tracks:
            if t.state == TENTATIVE and t.last_seen < stamp:
                continue              # 후보인데 이번에 못 찾음 → 버림
            if t.state == EXPIRED and (
                    stamp - t.expired_at >= cfg.expired_report_sec):
                continue
            keep.append(t)
        self.tracks = keep
        self._check_overlap(stamp)

        return sorted((self._output(t, stamp) for t in self.tracks
                       if t.state != TENTATIVE),
                      key=lambda o: o.track_id)

    def _predict(self, t, stamp):
        dt = min(stamp - t.last_seen, self.cfg.predict_max_sec)
        dx, dy = t.velocity[0] * dt, t.velocity[1] * dt
        return (t.box[0] + dx, t.box[1] + dy, t.box[2] + dx, t.box[3] + dy)

    def _check_overlap(self, stamp):
        """겹치기 시작하거나 떨어진 트랙의 확정 이력을 비운다."""
        if self.cfg.overlap_ratio <= 0:
            return
        live = [t for t in self.tracks if t.state != EXPIRED]
        boxes = [t.box if t.last_seen == stamp else self._predict(t, stamp)
                 for t in live]
        for i, t in enumerate(live):
            crowded = any(
                overlap(boxes[i], b) >= self.cfg.overlap_ratio
                for j, b in enumerate(boxes) if j != i)
            if crowded != t.crowded:
                t.crowded = crowded
                t.confirm_since = stamp
                now = [h for h in t.history if h[0] == stamp]
                t.history.clear()
                t.history.extend(now)

    def _hit(self, t, person, stamp):
        box = person.person.box
        gain, dt = self.cfg.velocity_gain, stamp - t.last_seen
        step = ((box[0] + box[2] - t.box[0] - t.box[2]) / 2 / dt,
                (box[1] - t.box[1]) / dt)
        t.velocity = tuple(v + gain * (s - v)
                           for v, s in zip(t.velocity, step))
        t.box = box
        t.last_seen = stamp
        t.result = person
        t.history.append((stamp, person.helmet.state))
        if t.state == TEMPORARILY_LOST:
            t.state = TRACKED
            t.history.clear()
            t.confirm_since = stamp
        elif t.state == TENTATIVE:
            t.hits += 1
            self._promote(t)

    def _promote(self, t):
        if t.state == TENTATIVE and t.hits >= self.cfg.min_hits:
            t.state = TRACKED
            t.track_id = self.next_id
            self.next_id += 1

    def _miss(self, t, stamp):
        if t.state == TRACKED:
            t.state = TEMPORARILY_LOST
        if (t.state == TEMPORARILY_LOST
                and stamp - t.last_seen > self.cfg.expire_after_sec):
            t.state = EXPIRED
            t.expired_at = stamp

    def _confirmed(self, t, stamp):
        cfg = self.cfg
        h = t.history
        # 시간 창은 (stamp - confirm_window_sec, stamp]
        while h and h[0][0] <= stamp - cfg.confirm_window_sec + _EPS:
            h.popleft()
        if t.state != TRACKED or stamp - t.confirm_since < (
                cfg.confirm_window_sec - _EPS):
            return UNKNOWN
        n = len(h)
        if n < cfg.confirm_min_samples:
            return UNKNOWN
        for state in (NOT_WORN, WORN):
            if sum(1 for _, s in h if s == state) >= cfg.confirm_ratio * n:
                return state
        return UNKNOWN

    def _output(self, t, stamp):
        confirmed = self._confirmed(t, stamp)
        if t.state == TRACKED:
            return TrackOutput(
                t.track_id, TRACKED, t.result.helmet, confirmed,
                t.box, t.first_seen, t.last_seen,
                t.last_seen + self.cfg.validity_sec)
        return TrackOutput(
            t.track_id, t.state, PpeResult(UNKNOWN, 0.0, TRACK_LOST),
            UNKNOWN, None, t.first_seen, t.last_seen, t.last_seen)
