"""
B 관측(TargetObservationArray) 읽기 전용 분류 (ROS 의존 없음).

C 2일차 범위: 관측 한 프레임을 받아 관측별 기계 판독용 결정 문자열을
돌려준다. 임무 판단·캐시·명령은 하지 않는다. 메시지 계약은 B 초안 v0.1,
시간 제한값은 OPEN-07 합의 전 잠정값이다.

classify_frame()은 ROS 메시지와 같은 속성 모양(duck typing)의 객체를 받는다.

잠정 항목 (C provisional, not agreed with B — C-B1 #4)
  C가 시험을 위해 임의로 정한 값·해석이며 B와 합의된 것이 아니다.
  - max_future_ns 기본 0.2 s (DEFAULT_MAX_FUTURE_NS)
  - 관측 시각(header.stamp·last_seen·valid_until)을 C의 ROS 시계와 같은 기준으로
    비교하는 해석, valid_until 이 지나면 만료 (C-B1 #1·#2)
  - track_state TEMPORARILY_LOST 를 거부(temporarily_lost)로 보는 해석
  메시지 형식(TargetObservationArray 필드·상수)은 B의 현재 구현(B 초안 v0.1)을
  따른 것이며 아직 합의되지 않았다 (follows B's current implementation, not yet
  agreed).

반환 규칙
  - 영상 입력원 상태가 CAMERA_OK가 아니거나, CAMERA_OK인데 관측이 비었거나,
    프레임 머리(header·ID·좌표계·시각)가 잘못되면 결정 1개짜리 튜플
  - 그 밖에는 message.observations 순서대로 관측마다 결정 1개

'valid'는 관측 내용이 형식·시각·위치 면에서 쓸 수 있다는 뜻일 뿐이다.
PPE 판정 결과(UNKNOWN 포함)는 'valid' 여부를 바꾸지 않으며, UNKNOWN을
NOT_WORN으로 바꾸지 않는다. 출동 여부 같은 임무 결정은 여기서 하지 않는다.

시간 가정(시연용, OPEN-07 전 잠정)
  - header.stamp·last_seen·valid_until과 now_ns는 같은 ROS 시계다
    (둘 다 시스템 시각이거나 둘 다 use_sim_time의 /clock).
  - now_ns >= valid_until 이면 만료.
  - header.stamp·last_seen이 now_ns보다 max_future_ns(기본 0.2 s)를 넘게
    앞서면 시각 이상으로 거부한다.
  - 시각 0은 정상 값이다(B .msg가 0을 예약하지 않았고 시뮬레이션은 0에서
    시작할 수 있다). 형식 오류(필드 없음·음수·nanosec 범위 밖)만 거부한다.
    수신 측 시계가 아직 시작되지 않은 경우(now_ns <= 0)는 어댑터가 막는다.
  - 시계 역행·순서 바뀐 프레임 처리는 이후 임무 단계 작업이다.
"""

import math

NS_PER_SEC = 1_000_000_000

# TargetObservationArray.source_status
SOURCE_UNKNOWN = 0
SOURCE_CAMERA_OK = 1
SOURCE_STALE = 2
SOURCE_DISCONNECTED = 3
SOURCE_INVALID = 4

# TargetObservation.track_state
TRACK_TRACKED = 1
TRACK_TEMPORARILY_LOST = 2
TRACK_EXPIRED = 3

# PpeState.state
PPE_UNKNOWN = 0
PPE_WORN = 1
PPE_NOT_WORN = 2
PPE_NAMES = {PPE_UNKNOWN: 'UNKNOWN', PPE_WORN: 'WORN',
             PPE_NOT_WORN: 'NOT_WORN'}
PPE_ITEMS = ('helmet', 'vest', 'gloves')

MAP_FRAME = 'map'
DEFAULT_MAX_FUTURE_NS = NS_PER_SEC // 5  # C provisional, not agreed with B (C-B1 #4)

# 결정 문자열 ---------------------------------------------------------------
# 관측 단위
VALID = 'valid'
EXPIRED = 'expired'
TEMPORARILY_LOST = 'temporarily_lost'
INVALID_POSITION = 'invalid_position'
INVALID_ID = 'invalid_id'
INVALID_TRACK_STATE = 'invalid_track_state'
INVALID_TIME = 'invalid_time'
INVALID_PPE = 'invalid_ppe'
MALFORMED_OBSERVATION = 'malformed_observation'
# 프레임 단위 (결정 1개)
NO_TARGET = 'no_target'
STALE = 'stale'
DISCONNECTED = 'disconnected'
SOURCE_INVALID_STATUS = 'source_invalid'
SOURCE_UNKNOWN_STATUS = 'source_unknown'
INVALID_SOURCE_ID = 'invalid_source_id'
INVALID_STAMP = 'invalid_stamp'
FUTURE_STAMP = 'future_stamp'
WRONG_FRAME = 'wrong_frame'
UNEXPECTED_OBSERVATIONS = 'unexpected_observations'
MALFORMED_FRAME = 'malformed_frame'

_NON_OK_SOURCE = {
    SOURCE_STALE: STALE,
    SOURCE_DISCONNECTED: DISCONNECTED,
    SOURCE_INVALID: SOURCE_INVALID_STATUS,
    SOURCE_UNKNOWN: SOURCE_UNKNOWN_STATUS,
}


def time_to_ns(t):
    """builtin_interfaces/Time 모양 → ns. 형식이 틀리면 None."""
    sec = getattr(t, 'sec', None)
    nanosec = getattr(t, 'nanosec', None)
    if type(sec) is not int or type(nanosec) is not int:
        return None
    if sec < 0 or not 0 <= nanosec < NS_PER_SEC:
        return None
    return sec * NS_PER_SEC + nanosec


def _nonempty_str(value):
    return isinstance(value, str) and value.strip() != ''


def _ppe_ok(ppe):
    state = getattr(ppe, 'state', None)
    conf = getattr(ppe, 'confidence', None)
    if type(state) is not int or state not in PPE_NAMES:
        return False
    if isinstance(conf, bool) or not isinstance(conf, (int, float)):
        return False
    if not math.isfinite(conf) or not 0.0 <= conf <= 1.0:
        return False
    # 메시지 정의: UNKNOWN이면 confidence 0.0
    if state == PPE_UNKNOWN and conf != 0.0:
        return False
    return isinstance(getattr(ppe, 'reason', None), str)


def _classify_observation(ob, stamp_ns, now_ns, max_future_ns):
    if not _nonempty_str(getattr(ob, 'observation_id', None)):
        return INVALID_ID
    track_id = getattr(ob, 'track_id', None)
    if type(track_id) is not int or track_id < 0:
        return INVALID_ID

    track_state = getattr(ob, 'track_state', None)
    if type(track_state) is not int or track_state not in (
            TRACK_TRACKED, TRACK_TEMPORARILY_LOST, TRACK_EXPIRED):
        return INVALID_TRACK_STATE

    last_seen = time_to_ns(getattr(ob, 'last_seen', None))
    valid_until = time_to_ns(getattr(ob, 'valid_until', None))
    if last_seen is None or valid_until is None:
        return INVALID_TIME
    # 마지막 관측은 이 프레임 촬영 시각보다 늦을 수 없고, 미래일 수 없다.
    # 만료 시각은 마지막 관측보다 앞설 수 없다.
    if (last_seen > stamp_ns or last_seen > now_ns + max_future_ns
            or valid_until < last_seen):
        return INVALID_TIME

    if not all(_ppe_ok(getattr(ob, item, None)) for item in PPE_ITEMS):
        return INVALID_PPE

    if track_state == TRACK_EXPIRED:
        return EXPIRED
    if track_state == TRACK_TEMPORARILY_LOST:
        return TEMPORARILY_LOST
    if now_ns >= valid_until:
        return EXPIRED

    if getattr(ob, 'position_valid', None) is not True:
        return INVALID_POSITION
    pos = getattr(ob, 'position', None)
    xyz = [getattr(pos, a, None) for a in ('x', 'y', 'z')]
    if not all(isinstance(v, (int, float)) and not isinstance(v, bool)
               and math.isfinite(v) for v in xyz):
        return INVALID_POSITION
    return VALID


def classify_frame(frame, *, now_ns, max_future_ns=DEFAULT_MAX_FUTURE_NS):
    """
    관측 프레임 하나를 분류해 결정 문자열 튜플을 돌려준다.

    now_ns는 수신 측 ROS 시계(header.stamp와 같은 기준)의 현재 시각 ns.
    잘못된 입력은 예외 없이 거부 결정으로 돌려준다.
    """
    try:
        return _classify_frame(frame, int(now_ns), int(max_future_ns))
    except Exception:  # noqa: B902 - 어떤 형식 오류도 안전하게 거부
        return (MALFORMED_FRAME,)


def _classify_frame(frame, now_ns, max_future_ns):
    if not (_nonempty_str(getattr(frame, 'camera_id', None))
            and _nonempty_str(getattr(frame, 'session_id', None))):
        return (INVALID_SOURCE_ID,)

    header = getattr(frame, 'header', None)
    stamp_ns = time_to_ns(getattr(header, 'stamp', None))
    if stamp_ns is None:
        return (INVALID_STAMP,)
    if stamp_ns > now_ns + max_future_ns:
        return (FUTURE_STAMP,)

    status = getattr(frame, 'source_status', None)
    observations = getattr(frame, 'observations', None)
    if observations is None or isinstance(observations, (str, bytes)):
        return (MALFORMED_FRAME,)
    observations = list(observations)

    if type(status) is not int or status not in (
            SOURCE_CAMERA_OK, *_NON_OK_SOURCE):
        return (SOURCE_UNKNOWN_STATUS,)
    if status != SOURCE_CAMERA_OK:
        # 계약: CAMERA_OK가 아니면 관측 목록은 비어 있어야 한다.
        if observations:
            return (UNEXPECTED_OBSERVATIONS,)
        return (_NON_OK_SOURCE[status],)

    if not observations:
        return (NO_TARGET,)
    if getattr(header, 'frame_id', None) != MAP_FRAME:
        return (WRONG_FRAME,)

    out = []
    for ob in observations:
        try:
            out.append(_classify_observation(
                ob, stamp_ns, now_ns, max_future_ns))
        except Exception:  # noqa: B902
            out.append(MALFORMED_OBSERVATION)
    return tuple(out)


def target_key(frame, ob):
    """로그용 대상 키 camera_id/session_id/track_id (실제 신원 아님)."""
    return (f'{getattr(frame, "camera_id", "?")}/'
            f'{getattr(frame, "session_id", "?")}/'
            f't{getattr(ob, "track_id", "?")}')


def ppe_summary(ob):
    """PPE 품목별 상태와 안전모 확정 상태를 그대로 적는다. UNKNOWN은 UNKNOWN으로 남긴다."""
    parts = []
    for item in PPE_ITEMS:
        state = getattr(getattr(ob, item, None), 'state', None)
        parts.append(f'{item}={PPE_NAMES.get(state, f"INVALID({state})")}')
    confirmed = getattr(getattr(ob, 'helmet', None), 'confirmed_state', None)
    name = ('MISSING' if confirmed is None
            else PPE_NAMES.get(confirmed, f'INVALID({confirmed})'))
    parts.append(f'helmet_confirmed={name}')
    return ' '.join(parts)


class SilenceMonitor:
    """
    입력원별 무수신(침묵) 감시. 단조 수신 시계(ns)만 쓴다.

    B가 보낸 명시적 DISCONNECTED와 구분해, 메시지 자체가 timeout_ns 이상
    오지 않은 상태를 'source_silent'로 보고한다. 상태가 바뀔 때만 사건을 낸다.
    """

    SILENT = 'source_silent'
    RESUMED = 'source_resumed'

    def __init__(self, timeout_ns):
        if timeout_ns <= 0:
            raise ValueError('timeout_ns must be positive')
        self.timeout_ns = int(timeout_ns)
        self._last_rx = {}
        self._silent = set()

    def on_receive(self, source, mono_ns):
        """수신 기록. 침묵 중이던 입력원이면 (source, RESUMED)를 돌려준다."""
        self._last_rx[source] = mono_ns
        if source in self._silent:
            self._silent.discard(source)
            return (source, self.RESUMED)
        return None

    def check(self, mono_ns):
        """새로 침묵에 들어간 입력원 목록 [(source, SILENT, 경과 ns)]."""
        events = []
        for source, last in sorted(self._last_rx.items()):
            gap = mono_ns - last
            if gap >= self.timeout_ns and source not in self._silent:
                self._silent.add(source)
                events.append((source, self.SILENT, gap))
        return events
