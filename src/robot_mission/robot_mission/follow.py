"""
이동 대상 추종(DEL-09)의 전달 목표 계산과 갱신 판단 (순수 로직, ROS 의존 없음).

상태 저장, 명령 발행, 목표 취소·교체 순서는 Controller의 일이며 여기에 없다.
좌표는 map 기준 m, yaw는 rad, 시간은 관측과 같은 ROS 시계의 정수 ns다.

안전 대기 거리·갱신 임계·최소 간격은 팀 미결정 값이라 기본값을 두지 않는다.
일시 상실 허용 시간은 합의 전이므로 0이다(수신 즉시 중단).
PPE 상태는 여기서 판단하지 않는다.

잠정 항목 (C provisional, not agreed with B — C-B1 #4): 일시 상실 허용 0(상실 즉시
중단), 프레임·대상 결정을 중단 사유로 옮기는 표(_FRAME_STOP, _TARGET_STOP)는 C의
해석이며 B와 합의된 것이 아니다.
"""

from dataclasses import dataclass
import math
from typing import Optional, Tuple

from . import observation_intake as intake

# 판단
KEEP = 'keep'
UPDATE = 'update'
STOP = 'stop'

# 유지 사유
BELOW_THRESHOLD = 'below_threshold'
MIN_INTERVAL = 'min_interval'
OTHER_CAMERA = 'other_camera'
# 유지 사유이자 plan_goal의 거부 사유
NO_DIRECTION = 'no_direction'
IN_HAZARD_ZONE = 'in_hazard_zone'
OUTSIDE_DRIVABLE = 'outside_drivable'
INVALID_AREA = 'invalid_area'
# 갱신 사유
GOAL_MOVED = 'goal_moved'
# 중단 사유
TARGET_CHANGED = 'target_changed'
TARGET_LOST = 'target_lost'
TARGET_EXPIRED = 'target_expired'
INPUT_LOST = 'input_lost'
INPUT_INVALID = 'input_invalid'
POSITION_INVALID = 'position_invalid'

# 이보다 가까우면 방향이 수치 잡음이므로 겹친 것으로 본다 (운용 설정값 아님).
_OVERLAP_M = 1e-6
# 경계 위 판정의 부동소수 오차 허용.
_EDGE_M = 1e-9

# 프레임 전체에 대한 결정. NO_TARGET은 세션을 먼저 봐야 해서 따로 처리한다.
# C provisional, not agreed with B (C-B1 #4).
_FRAME_STOP = {
    intake.STALE: INPUT_LOST,
    intake.DISCONNECTED: INPUT_LOST,
    intake.SOURCE_INVALID_STATUS: INPUT_LOST,
    intake.SOURCE_UNKNOWN_STATUS: INPUT_LOST,
    intake.WRONG_FRAME: POSITION_INVALID,
    intake.INVALID_SOURCE_ID: INPUT_INVALID,
    intake.INVALID_STAMP: INPUT_INVALID,
    intake.FUTURE_STAMP: INPUT_INVALID,
    intake.UNEXPECTED_OBSERVATIONS: INPUT_INVALID,
    intake.MALFORMED_FRAME: INPUT_INVALID,
}
# 대상 관측에 대한 결정. 여기 없는 거부 결정은 INPUT_INVALID다.
# Temporary loss stops at once (no grace time): C provisional, not agreed with B (C-B1 #4).
_TARGET_STOP = {
    intake.TEMPORARILY_LOST: TARGET_LOST,
    intake.EXPIRED: TARGET_EXPIRED,
    intake.INVALID_POSITION: POSITION_INVALID,
}


def _finite(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:  # float로 바꿀 수 없을 만큼 큰 정수
        return False


@dataclass(frozen=True)
class FollowConfig:
    """추종 설정. 모두 필수이며 유한한 양수여야 한다."""

    standoff_m: float
    update_threshold_m: float
    min_interval_ns: int

    def __post_init__(self):
        for name in ('standoff_m', 'update_threshold_m'):
            value = getattr(self, name)
            if not _finite(value) or value <= 0:
                raise ValueError(f'{name} must be a finite positive number')
        if type(self.min_interval_ns) is not int or self.min_interval_ns <= 0:
            raise ValueError('min_interval_ns must be a positive int')


@dataclass(frozen=True)
class GoalPose:
    """map 좌표의 목표 자세."""

    x: float
    y: float
    yaw: float

    def __post_init__(self):
        if not all(_finite(v) for v in (self.x, self.y, self.yaw)):
            raise ValueError('goal pose must be finite')


@dataclass(frozen=True)
class TargetCheck:
    """
    관측 프레임에서 대상을 확인한 결과.

    action은 쓸 수 있으면 None, 아니면 KEEP(다른 카메라) 또는 STOP이다.
    detail은 observation_intake의 결정 등 원래 원인이다.
    """

    action: Optional[str]
    reason: str
    detail: str
    position: Optional[Tuple[float, float]] = None
    valid_until_ns: Optional[int] = None


@dataclass(frozen=True)
class FollowDecision:
    """action은 KEEP·UPDATE·STOP. goal은 UPDATE일 때만 있다."""

    action: str
    reason: str
    detail: str = ''
    goal: Optional[GoalPose] = None
    valid_until_ns: Optional[int] = None


def check_target(frame, target, *, now_ns):
    """
    프레임에서 target=(camera_id, session_id, track_id)을 확인한다.

    frame=None은 B 출력 두절(수신 시간 초과)을 뜻한다.
    """
    if frame is None:
        return TargetCheck(STOP, INPUT_LOST, 'no_frame')
    camera, session, track = target
    frame_camera = getattr(frame, 'camera_id', None)
    if (isinstance(frame_camera, str) and frame_camera.strip()
            and frame_camera != camera):
        # 다른 카메라는 이 대상의 유효·상실 어느 쪽의 근거도 아니다.
        return TargetCheck(KEEP, OTHER_CAMERA, frame_camera)

    codes = intake.classify_frame(frame, now_ns=now_ns)
    if codes[0] in _FRAME_STOP:
        return TargetCheck(STOP, _FRAME_STOP[codes[0]], codes[0])
    if frame.session_id != session:
        return TargetCheck(STOP, TARGET_CHANGED, 'session_changed')
    if codes[0] == intake.NO_TARGET:
        return TargetCheck(STOP, TARGET_LOST, intake.NO_TARGET)

    matches = [(ob, code) for ob, code in zip(frame.observations, codes)
               if getattr(ob, 'track_id', None) == track]
    if not matches:
        return TargetCheck(STOP, TARGET_CHANGED, 'track_missing')
    if len(matches) > 1:
        return TargetCheck(STOP, TARGET_CHANGED, 'duplicate_track')
    ob, code = matches[0]
    if code != intake.VALID:
        return TargetCheck(STOP, _TARGET_STOP.get(code, INPUT_INVALID), code)
    return TargetCheck(None, intake.VALID, code,
                       (float(ob.position.x), float(ob.position.y)),
                       intake.time_to_ns(ob.valid_until))


def standoff_goal(target_xy, reference_xy, standoff_m):
    """
    대상에서 기준 위치 쪽으로 standoff_m 떨어져 대상을 보는 자세.

    기준 위치는 첫 목표면 발행 시점의 로봇 위치다. 재평가 때는 evaluate 설명을
    따른다.

    기준이 대기 거리보다 가까우면 뒤로 물러난 자세가 된다.
    두 위치가 겹치거나 유한하지 않아 방향을 정할 수 없으면 None.
    """
    if not all(_finite(v) for v in (*target_xy, *reference_xy)):
        return None
    dx = target_xy[0] - reference_xy[0]
    dy = target_xy[1] - reference_xy[1]
    distance = math.hypot(dx, dy)
    if not math.isfinite(distance) or distance <= _OVERLAP_M:
        return None
    return GoalPose(target_xy[0] - standoff_m * (dx / distance),
                    target_xy[1] - standoff_m * (dy / distance),
                    math.atan2(dy, dx))


def _side(a, b, c):
    """직선 ab에 대한 c의 방향 (1 왼쪽, -1 오른쪽, 0 직선 위)."""
    cross = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    return (cross > 0) - (cross < 0)


def _segments_meet(a, b, c, d):
    """선분 ab와 cd가 교차하거나 닿는지."""
    sides = _side(a, b, c), _side(a, b, d), _side(c, d, a), _side(c, d, b)
    if not any(sides):  # 한 직선 위: 축별 범위가 겹치는지 본다
        return all(max(min(a[i], b[i]), min(c[i], d[i]))
                   <= min(max(a[i], b[i]), max(c[i], d[i])) for i in (0, 1))
    return sides[0] != sides[1] and sides[2] != sides[3]


def _is_simple(points):
    """
    이웃하지 않은 변이 서로 만나지 않는지.

    이웃한 변이 되돌아 겹치면 그다음(또는 앞) 변의 끝점이 닿으므로 함께 걸린다.
    """
    n = len(points)
    for i in range(n):
        for j in range(i + 2, n):
            if (j + 1) % n != i and _segments_meet(
                    points[i], points[(i + 1) % n], points[j], points[(j + 1) % n]):
                return False
    return True


def _polygon(zone):
    """
    {zone_id, points[, frame_id]} → 꼭짓점 목록.

    frame_id가 없으면 map으로 본다. 형식이 틀리거나, map이 아니거나, 면적이
    없거나, 자기교차(변끼리 닿는 경우 포함)하면 ValueError.
    """
    zone_id, points = zone['zone_id'], [tuple(p) for p in zone['points']]
    if not isinstance(zone_id, str) or not zone_id.strip():
        raise ValueError('zone_id')
    if 'frame_id' in zone and zone['frame_id'] != intake.MAP_FRAME:
        raise ValueError('frame_id')
    if len(points) < 3 or not all(
            len(p) == 2 and _finite(p[0]) and _finite(p[1]) for p in points):
        raise ValueError('points')
    # 큰 정수 연산이 넘치지 않게 float로 통일하고, 연속 중복점(닫는 점)은 뺀다.
    points = [(float(x), float(y)) for x, y in points]
    points = [p for i, p in enumerate(points) if p != points[i - 1]]
    if len(points) < 3:
        raise ValueError('points')
    ox, oy = points[0]
    area = sum((x1 - ox) * (y2 - oy) - (x2 - ox) * (y1 - oy)
               for (x1, y1), (x2, y2) in zip(points, points[1:]))
    if not math.isfinite(area) or area == 0:
        raise ValueError('area')
    if not _is_simple(points):
        raise ValueError('self-intersecting')
    return points


def _contains(points, x, y):
    """점이 단순 다각형 안이나 경계 위에 있는지."""
    inside = False
    for (x1, y1), (x2, y2) in zip(points, points[1:] + points[:1]):
        ex, ey = x2 - x1, y2 - y1
        length2 = ex * ex + ey * ey
        t = 0.0
        if length2:
            t = min(1.0, max(0.0, ((x - x1) * ex + (y - y1) * ey) / length2))
        if math.hypot(x - (x1 + t * ex), y - (y1 + t * ey)) <= _EDGE_M:
            return True
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * ex / ey:
            inside = not inside
    return inside


def plan_goal(target_xy, reference_xy, config, *, hazard_zones, drivable_areas):
    """
    후보 자세를 계산하고 구역을 검사해 (GoalPose, '') 또는 (None, 거부 사유)를 준다.

    두 구역 인자는 [{'zone_id': str, 'points': [[x, y], ...]}, ...] 목록이다.
    hazard_zones는 경계까지 위험구역이고, 빈 목록은 위험구역이 없다는 뜻이다.
    drivable_areas는 하나에라도 들어가야(경계 포함) 하며 빈 목록이면 모두 거부한다.
    None은 영역이 제공되지 않아 이 검사를 A에 맡긴다는 명시다.
    구역 형식이 틀리면 안전을 확인할 수 없으므로 거부한다.

    후보 점 하나만 검사한다. 벽·작업자와의 간격, 차체 크기, 경로의 구역 침범은
    A가 판정한다.
    """
    goal = standoff_goal(target_xy, reference_xy, config.standoff_m)
    if goal is None:
        return None, NO_DIRECTION
    try:
        hazards = [_polygon(z) for z in hazard_zones]
        drivable = (None if drivable_areas is None
                    else [_polygon(z) for z in drivable_areas])
    except (TypeError, KeyError, ValueError):
        return None, INVALID_AREA
    if any(_contains(p, goal.x, goal.y) for p in hazards):
        return None, IN_HAZARD_ZONE
    if drivable is not None and not any(
            _contains(p, goal.x, goal.y) for p in drivable):
        return None, OUTSIDE_DRIVABLE
    return goal, ''


def update_reason(current, new, config, *, now_ns, last_replace_ns):
    """
    갱신할 때면 GOAL_MOVED, 아니면 BELOW_THRESHOLD 또는 MIN_INTERVAL.

    차이는 위치 거리만 본다(yaw 제외). 임계·간격 모두 같은 값이면 충족이다.
    last_replace_ns=None은 아직 교체한 적이 없다는 뜻이다.
    """
    if math.hypot(new.x - current.x, new.y - current.y) < config.update_threshold_m:
        return BELOW_THRESHOLD
    if (last_replace_ns is not None
            and now_ns - last_replace_ns < config.min_interval_ns):
        return MIN_INTERVAL
    return GOAL_MOVED


def evaluate(frame, target, reference_xy, current_goal, config, *, now_ns,
             last_replace_ns, hazard_zones, drivable_areas):
    """
    관측 하나로 현재 목표를 유지·갱신·중단할지 판단한다.

    reference_xy는 현재 로봇 위치가 아니라, 현재 목표를 발행할 때 쓴 기준 위치를
    고정해 넘긴 값이다. 매번 로봇 위치를 넘기면 대상이 멈춰 있어도 로봇 이동만으로
    후보가 대상 둘레를 돌아 갱신될 수 있다.

    구역은 후보 점 하나만 검사한다. 간격, 차체 크기, 경로 침범은 A가 판정한다.
    """
    seen = check_target(frame, target, now_ns=now_ns)
    if seen.action is not None:
        return FollowDecision(seen.action, seen.reason, seen.detail)
    goal, rejected = plan_goal(seen.position, reference_xy, config,
                               hazard_zones=hazard_zones,
                               drivable_areas=drivable_areas)
    if goal is None:
        return FollowDecision(KEEP, rejected, valid_until_ns=seen.valid_until_ns)
    reason = update_reason(current_goal, goal, config, now_ns=now_ns,
                           last_replace_ns=last_replace_ns)
    if reason != GOAL_MOVED:
        return FollowDecision(KEEP, reason, valid_until_ns=seen.valid_until_ns)
    return FollowDecision(UPDATE, reason, goal=goal,
                          valid_until_ns=seen.valid_until_ns)
