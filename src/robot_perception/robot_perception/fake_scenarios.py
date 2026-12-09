"""
가짜 대상 관측 시나리오 (ROS 의존 없음).

C 파트가 B의 실제 인식 없이 임무 로직을 개발할 수 있도록 시간에 따른
관측 결과를 만든다. 정상 추적뿐 아니라 판정 불가, 추적 단절·만료,
ID 변경, 위험구역 진입, 영상 지연·단절, 세션 재시작을 포함한다.

시각은 시나리오 시작 기준 초(float)로 다루고, ROS 시각 변환은 노드가 한다.
좌표는 classroom 월드의 map 좌표(m)를 가정한다.
"""

from dataclasses import dataclass, field
import math

# PpeState
UNKNOWN, WORN, NOT_WORN = 0, 1, 2
# TargetObservation.track_state
TRACKED, TEMPORARILY_LOST, EXPIRED = 1, 2, 3
# TargetObservation.zone_event
ZONE_NONE, ZONE_ENTERED, ZONE_INSIDE, ZONE_EXITED = 0, 1, 2, 3
# TargetObservationArray.source_status
SOURCE_CAMERA_OK, SOURCE_STALE, SOURCE_DISCONNECTED = 1, 2, 3

# classroom.sdf의 danger_zone: 중심 (-3.025, 2.875), 크기 2.4 x 2.0 m
DANGER_ZONE_ID = 'danger_zone'
DANGER_ZONE = (-3.025 - 1.2, -3.025 + 1.2, 2.875 - 1.0, 2.875 + 1.0)

DEMO_PERIOD = 60.0
LOST_REASON = 'track_lost'


@dataclass
class Ppe:
    state: int = UNKNOWN
    confidence: float = 0.0
    reason: str = ''


@dataclass
class Obs:
    track_id: int
    track_state: int
    helmet: Ppe
    vest: Ppe
    gloves: Ppe
    position: tuple = (0.0, 0.0, 0.0)
    position_valid: bool = False
    last_seen: float = 0.0
    valid_until: float = 0.0
    zone_event: int = ZONE_NONE
    zone_id: str = ''


@dataclass
class Frame:
    stamp: float
    session_index: int
    source_status: int
    observations: list = field(default_factory=list)


def in_danger_zone(x, y):
    x0, x1, y0, y1 = DANGER_ZONE
    return x0 <= x <= x1 and y0 <= y <= y1


def _lerp_path(points, s):
    """0~1 진행률 s에 대해 꺾은선 경로 위의 점을 돌려준다."""
    s = min(max(s, 0.0), 1.0)
    seg = [math.dist(a, b) for a, b in zip(points, points[1:])]
    d = s * sum(seg)
    for (a, b), length in zip(zip(points, points[1:]), seg):
        if d <= length or length == 0.0:
            r = d / length if length else 0.0
            return (a[0] + (b[0] - a[0]) * r, a[1] + (b[1] - a[1]) * r)
        d -= length
    return points[-1]


def _zone_event(prev_xy, xy):
    was, now = in_danger_zone(*prev_xy), in_danger_zone(*xy)
    if now and not was:
        return ZONE_ENTERED
    if now:
        return ZONE_INSIDE
    if was:
        return ZONE_EXITED
    return ZONE_NONE


def _tracked(track_id, xy, ppe, t, validity, prev_xy=None):
    event = _zone_event(prev_xy, xy) if prev_xy else ZONE_NONE
    return Obs(
        track_id=track_id, track_state=TRACKED,
        helmet=Ppe(*ppe[0]), vest=Ppe(*ppe[1]), gloves=Ppe(*ppe[2]),
        position=(xy[0], xy[1], 0.0), position_valid=True,
        last_seen=t, valid_until=t + validity,
        zone_event=event, zone_id=DANGER_ZONE_ID if event else '')


def _lost(track_id, state, last_seen):
    # 단절된 트랙은 마지막 PPE 상태·위치를 현재 값처럼 반복하지 않는다.
    unknown = Ppe(UNKNOWN, 0.0, LOST_REASON)
    return Obs(
        track_id=track_id, track_state=state,
        helmet=unknown, vest=unknown, gloves=Ppe(UNKNOWN, 0.0, LOST_REASON),
        position_valid=False, last_seen=last_seen, valid_until=last_seen)


# 고정 대상: 안전모 미착용, 조끼 착용, 장갑 판정 불가(저해상도)
STATIC_XY = (2.5, -2.5)
STATIC_PPE = ((NOT_WORN, 0.91, ''), (WORN, 0.88, ''),
              (UNKNOWN, 0.0, 'low_resolution'))
# 이동 대상: 안전모 착용, 조끼 미착용. 출입문 쪽 통로를 따라 이동
MOVER_PATH = [(3.4, -3.2), (3.4, 0.0), (3.4, 3.0), (1.0, 3.2)]
MOVER_PPE = ((WORN, 0.86, ''), (NOT_WORN, 0.83, ''), (WORN, 0.72, ''))
# 위험구역 통과자: 모두 착용
ZONE_PATH = [(-1.0, 0.5), (-3.0, 3.0), (-1.0, 0.5)]
ZONE_PPE = ((WORN, 0.93, ''), (WORN, 0.9, ''), (WORN, 0.75, ''))


def demo_frame(t, dt, validity):
    """
    60초 주기 데모 시나리오의 t초 시점 관측.

    0~18   대상1 고정(안전모 미착용), 대상2 이동(조끼 미착용), 대상4 위험구역 통과
    18~24  대상2 가려짐(TEMPORARILY_LOST, 위치 무효)
    24~26  대상2 만료(EXPIRED)
    26~38  같은 사람이 새 ID 3으로 다시 검출 (C는 대상 재확인 필요)
    38~40  영상 지연(STALE): 관측 목록 비움
    40~46  영상 단절(DISCONNECTED): 관측 목록 비움
    46~56  재연결: 새 session_id, 트랙 ID가 1부터 다시 시작
    56~60  정상 영상이지만 대상 없음(빈 목록)
    """
    cycle = int(t // DEMO_PERIOD)
    tc = t - cycle * DEMO_PERIOD
    base = cycle * DEMO_PERIOD
    session = cycle * 2 + (1 if tc >= 46.0 else 0)

    if 38.0 <= tc < 40.0:
        return Frame(t, session, SOURCE_STALE)
    if 40.0 <= tc < 46.0:
        return Frame(t, session, SOURCE_DISCONNECTED)
    if tc >= 56.0:
        return Frame(t, session, SOURCE_CAMERA_OK)
    if tc >= 46.0:
        return Frame(t, session, SOURCE_CAMERA_OK,
                     [_tracked(1, STATIC_XY, STATIC_PPE, t, validity)])

    obs = [_tracked(1, STATIC_XY, STATIC_PPE, t, validity)]

    # 이동 대상: 0~18 경로 0~45%, 가림 후 26~38에 경로 60~100%
    if tc < 18.0:
        obs.append(_tracked(2, _lerp_path(MOVER_PATH, tc / 40.0),
                            MOVER_PPE, t, validity))
    elif tc < 24.0:
        obs.append(_lost(2, TEMPORARILY_LOST, base + 18.0 - dt))
    elif tc < 26.0:
        obs.append(_lost(2, EXPIRED, base + 18.0 - dt))
    else:
        s = 0.6 + 0.4 * (tc - 26.0) / 12.0
        obs.append(_tracked(3, _lerp_path(MOVER_PATH, s),
                            MOVER_PPE, t, validity))

    # 위험구역 통과자: 5~35초
    if 5.0 <= tc < 35.0:
        s = (tc - 5.0) / 30.0
        prev = _lerp_path(ZONE_PATH, max(s - dt / 30.0, 0.0))
        obs.append(_tracked(4, _lerp_path(ZONE_PATH, s), ZONE_PPE,
                            t, validity, prev_xy=prev))

    return Frame(t, session, SOURCE_CAMERA_OK, obs)


def static_frame(t, dt, validity):
    """고정 대상 한 명만 계속 관측 (C 기본 연동용)."""
    return Frame(t, 0, SOURCE_CAMERA_OK,
                 [_tracked(1, STATIC_XY, STATIC_PPE, t, validity)])


SCENARIOS = {'demo': demo_frame, 'static': static_frame}
