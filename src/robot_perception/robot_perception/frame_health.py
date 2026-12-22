"""
영상 입력 상태 판정 (ROS 불필요).

프레임이 들어올 때마다 on_frame()으로 알리고, 주기적으로 evaluate()를
불러 source_status를 얻는다. 시각은 모두 초 단위 float이며 두 시계를 쓴다.

  수신 간격·주기   steady 시계 (FrameCheck.received, evaluate의 now).
                   시뮬레이션이 /clock과 함께 끊기거나 시스템 시계가 튀어도
                   끊김을 판정할 수 있게 한다.
  촬영 지연        촬영 시각과 같은 시계 (stamp_now). Gazebo에서는 시뮬레이션
                   시각, 실물에서는 NTP로 맞춘 시스템 시각.

판정 순서 (앞의 조건이 우선)
  DISCONNECTED  마지막 프레임 수신 후 disconnect_after_sec 이상 지남
                (시작 후 한 번도 못 받았으면 시작 시각 기준)
  INVALID       마지막 프레임이 설정과 맞지 않음
                (해상도·인코딩 불일치, 빈 영상, 촬영 시각 없음, 미래 시각)
  STALE         촬영 시각 지연이 max_latency_sec 초과, 또는
                최근 rate_window_sec 동안 수신 주기가 min_rate_hz 미만
  CAMERA_OK     위 조건이 없고, 이상 상태 뒤에는 정상 프레임이
                recover_frames개 연속으로 들어옴

session_id는 시작 후 처음 CAMERA_OK가 될 때와 DISCONNECTED·INVALID에서
CAMERA_OK로 돌아올 때마다 바뀐다. 끊긴 뒤 STALE을 거쳐 회복해도 바뀐다.
STALE(지연)만 있었다가 회복할 때는 유지한다.

임계값은 config/perception.yaml에서 정한다 (코드 상수 금지, 상세설계서 6.3).
"""

from collections import deque
from dataclasses import dataclass
import math

# TargetObservationArray.SOURCE_* 와 같은 값
SOURCE_UNKNOWN = 0
SOURCE_CAMERA_OK = 1
SOURCE_STALE = 2
SOURCE_DISCONNECTED = 3
SOURCE_INVALID = 4

STATUS_NAMES = {
    SOURCE_UNKNOWN: 'UNKNOWN',
    SOURCE_CAMERA_OK: 'CAMERA_OK',
    SOURCE_STALE: 'STALE',
    SOURCE_DISCONNECTED: 'DISCONNECTED',
    SOURCE_INVALID: 'INVALID',
}

# 새 세션으로 시작해야 하는 이전 상태
_NEW_SESSION_AFTER = (SOURCE_UNKNOWN, SOURCE_DISCONNECTED, SOURCE_INVALID)


@dataclass
class HealthConfig:
    """입력 상태 판정 임계값. 값은 YAML에서 받는다."""

    max_latency_sec: float
    disconnect_after_sec: float
    min_rate_hz: float = 0.0          # 0이면 수신 주기 검사 안 함
    rate_window_sec: float = 2.0
    recover_frames: int = 3
    max_future_sec: float = 0.2       # C-1 #12 미래 시각 허용 오차 제안값
    expected_width: int = 0           # 0이면 검사 안 함
    expected_height: int = 0
    allowed_encodings: tuple = ()     # 비어 있으면 검사 안 함

    def __post_init__(self):
        if self.max_latency_sec <= 0 or self.disconnect_after_sec <= 0:
            raise ValueError('max_latency_sec, disconnect_after_sec must be > 0')
        if self.disconnect_after_sec < self.max_latency_sec:
            raise ValueError('disconnect_after_sec must be >= max_latency_sec')
        if self.recover_frames < 1:
            raise ValueError('recover_frames must be >= 1')
        self.allowed_encodings = tuple(self.allowed_encodings)


@dataclass
class FrameCheck:
    """프레임 한 장의 판정에 필요한 정보."""

    stamp: float          # 촬영 시각 (0이면 없음)
    received: float       # 수신 시각 (steady 시계)
    width: int
    height: int
    encoding: str
    empty: bool = False


@dataclass
class HealthState:
    status: int
    session_index: int
    reason: str = ''
    last_stamp: float = 0.0
    rate_hz: float = 0.0
    changed: bool = False
    new_session: bool = False


class FrameHealth:
    """입력 상태와 세션 번호를 관리한다."""

    def __init__(self, config, start_time):
        self.cfg = config
        self.start_time = start_time
        self.status = SOURCE_UNKNOWN
        self.session_index = 0
        # 마지막 CAMERA_OK 뒤에 DISCONNECTED·INVALID가 있었으면 다음 회복에서 새 세션
        self.need_new_session = True
        self.force_new_session = False   # 실행 설정이 바뀌면 정상 상태에서도 새 세션
        self.last_frame = None
        self.last_frame_problem = ''
        self.good_streak = 0
        self.recv_times = deque()
        self.reason = 'no_frame_yet'
        # 수신 주기를 볼 수 있게 된 시각: 시작 또는 마지막 새 세션 시작 시각
        self.window_start = start_time

    def request_new_session(self):
        """
        지도·보정 설정이 바뀌었을 때 새 세션을 시작한다.

        정상(CAMERA_OK)이면 다음 판정에서 바로, 아니면 회복 때 새 세션이 되게 한다.
        """
        if self.status == SOURCE_CAMERA_OK:
            self.force_new_session = True
        else:
            self.need_new_session = True

    # ---- 프레임 수신 ----
    def frame_problem(self, f, now):
        """프레임 자체의 설정 불일치. 문제 없으면 빈 문자열."""
        c = self.cfg
        if f.empty or f.width <= 0 or f.height <= 0:
            return 'empty_image'
        if c.expected_width and f.width != c.expected_width:
            return f'width {f.width} != {c.expected_width}'
        if c.expected_height and f.height != c.expected_height:
            return f'height {f.height} != {c.expected_height}'
        if c.allowed_encodings and f.encoding not in c.allowed_encodings:
            return f'encoding {f.encoding!r} not allowed'
        if not f.stamp or not math.isfinite(f.stamp):
            return 'no_stamp'
        if f.stamp - now > c.max_future_sec:
            return f'future_stamp {f.stamp - now:.3f}s'
        return ''

    def on_frame(self, f, stamp_now=None):
        """stamp_now: 촬영 시각과 같은 시계의 현재 시각 (생략하면 f.received)."""
        stamp_now = f.received if stamp_now is None else stamp_now
        self.last_frame = f
        self.last_frame_problem = self.frame_problem(f, stamp_now)
        self.recv_times.append(f.received)
        late = self._latency(f, stamp_now) > self.cfg.max_latency_sec
        if self.last_frame_problem or late:
            self.good_streak = 0
        else:
            self.good_streak += 1

    # ---- 판정 ----
    @staticmethod
    def _latency(f, now):
        return now - f.stamp

    def _rate(self, now):
        w = self.cfg.rate_window_sec
        while self.recv_times and self.recv_times[0] < now - w:
            self.recv_times.popleft()
        # 창이 다 차기 전(시작·재연결 직후)에는 경과 시간으로 나눈다
        span = min(w, max(now - self.window_start, 1e-6))
        return len(self.recv_times) / span

    def _raw_status(self, now, stamp_now):
        c = self.cfg
        f = self.last_frame
        last_rx = f.received if f is not None else self.start_time
        if now - last_rx > c.disconnect_after_sec:
            return SOURCE_DISCONNECTED, (
                'no_frame_yet' if f is None
                else f'no frame for {now - last_rx:.2f}s')
        if f is None:
            return SOURCE_UNKNOWN, 'no_frame_yet'
        if self.last_frame_problem:
            return SOURCE_INVALID, self.last_frame_problem
        latency = self._latency(f, stamp_now)
        if latency > c.max_latency_sec:
            return SOURCE_STALE, f'latency {latency:.2f}s'
        if c.min_rate_hz > 0:
            rate = self._rate(now)
            full_window = now - self.window_start >= c.rate_window_sec
            if full_window and rate < c.min_rate_hz:
                return SOURCE_STALE, f'rate {rate:.1f}Hz < {c.min_rate_hz}Hz'
        return SOURCE_CAMERA_OK, ''

    def evaluate(self, now, stamp_now=None):
        """now: steady 시계, stamp_now: 촬영 시각 시계 (생략하면 now)."""
        stamp_now = now if stamp_now is None else stamp_now
        raw, reason = self._raw_status(now, stamp_now)
        prev = self.status
        status = raw
        new_session = False

        if raw == SOURCE_DISCONNECTED:
            self.recv_times.clear()
            self.good_streak = 0
        if raw == SOURCE_CAMERA_OK and prev != SOURCE_CAMERA_OK:
            # 이상 상태 뒤에는 정상 프레임이 연속으로 들어와야 회복
            recovering = self.good_streak < self.cfg.recover_frames
            if prev != SOURCE_UNKNOWN and recovering:
                status = prev
                reason = (f'recovering {self.good_streak}/'
                          f'{self.cfg.recover_frames}')
            elif self.need_new_session:
                self.session_index += 1
                self.need_new_session = False
                self.force_new_session = False
                new_session = True
        if (self.force_new_session and not new_session
                and raw == SOURCE_CAMERA_OK and prev == SOURCE_CAMERA_OK):
            self.session_index += 1
            self.force_new_session = False
            new_session = True
        if prev == SOURCE_CAMERA_OK and status != SOURCE_CAMERA_OK:
            # 정상에서 벗어나면 회복에 새 프레임이 recover_frames장 필요
            self.good_streak = 0
        if raw in (SOURCE_DISCONNECTED, SOURCE_UNKNOWN) or new_session:
            self.window_start = now

        if status in _NEW_SESSION_AFTER:
            self.need_new_session = True
        self.status = status
        self.reason = reason
        return HealthState(
            status=status,
            session_index=self.session_index,
            reason=reason,
            last_stamp=self.last_frame.stamp if self.last_frame else 0.0,
            rate_hz=self._rate(now) if self.last_frame else 0.0,
            changed=status != prev,
            new_session=new_session,
        )
