"""
위험구역 경계 이벤트 (VIS-08, T-B-08).

A가 `map` 좌표 꼭짓점 YAML 한 파일로 주는 구역(C-1 #17, C 동의 12-15·17)을 읽어
유효한 사람 위치가 구역 안인지 판정하고, 트랙마다 ENTERED·INSIDE·EXITED를 낸다.

파일 형식 (C-1 #17의 항목 이름. 최상위 `zones` 목록은 B가 정한 모양이며 A 확인 전):

    map_version: classroom-1
    zones:
      - zone_id: danger_zone
        frame_id: map
        points: [[x, y], [x, y], ...]     # 자기교차 없는 단순 다각형, 3점 이상

판정 규칙 (상세설계서 7.3절·10장 "위험구역 경계 오차"):
- 경계 위는 구역 안으로 본다.
- 경계에서 `margin` m 안쪽까지 구역 안으로 본다(보수적). margin은 호출하는 쪽이 그
  거리의 위치 허용 오차로 넘긴다.
- 이미 안에 있던 트랙은 `margin + hysteresis` 안쪽까지 계속 안으로 본다(들어올 때는
  `margin`). 경계 근처에서 위치가 흔들릴 때 ENTERED·EXITED가 번갈아 나는 것을 줄인다
  (12-22 Gazebo 시험에서 0.14초 간격 EXITED→ENTERED가 났다).
- 위치가 무효이거나 트랙이 TRACKED가 아니면 갱신하지 않는다. 이전 상태를 그대로 두고
  이벤트는 NONE이다(안 보이는 것을 "나갔다"로 보지 않는다).
- 처음 보인 트랙이 이미 구역 안이면 ENTERED로 시작한다(구역 안에서 처음 발견).
- 여러 구역이 겹치면 ENTERED > EXITED > INSIDE > NONE 순으로 하나만 내보낸다
  (메시지에 `zone_event`·`zone_id`가 하나뿐이다). 같은 순위는 파일 순서.
"""

from dataclasses import dataclass
import math

import yaml

ZONE_NONE = 0
ZONE_ENTERED = 1
ZONE_INSIDE = 2
ZONE_EXITED = 3

# 같은 프레임에서 여러 구역 이벤트가 겹칠 때 우선순위 (큰 값이 먼저)
_PRIORITY = {ZONE_ENTERED: 3, ZONE_EXITED: 2, ZONE_INSIDE: 1, ZONE_NONE: 0}


@dataclass(frozen=True)
class Zone:
    zone_id: str
    points: tuple  # ((x, y), ...)


def _cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def _on_segment(p, a, b, eps=1e-9):
    if abs(_cross(a, b, p)) > eps:
        return False
    return (min(a[0], b[0]) - eps <= p[0] <= max(a[0], b[0]) + eps
            and min(a[1], b[1]) - eps <= p[1] <= max(a[1], b[1]) + eps)


def _segments_intersect(a, b, c, d):
    d1, d2 = _cross(c, d, a), _cross(c, d, b)
    d3, d4 = _cross(a, b, c), _cross(a, b, d)
    if ((d1 > 0) != (d2 > 0)) and ((d3 > 0) != (d4 > 0)) \
            and d1 != 0 and d2 != 0 and d3 != 0 and d4 != 0:
        return True
    return (_on_segment(a, c, d) or _on_segment(b, c, d)
            or _on_segment(c, a, b) or _on_segment(d, a, b))


def is_simple(points):
    """이웃하지 않는 변끼리 만나지 않는 단순 다각형인지."""
    n = len(points)
    for i in range(n):
        a, b = points[i], points[(i + 1) % n]
        for j in range(i + 1, n):
            if j == i or (j + 1) % n == i or (i + 1) % n == j:
                continue
            c, d = points[j], points[(j + 1) % n]
            if _segments_intersect(a, b, c, d):
                return False
    return True


def distance_to_boundary(point, points):
    """점에서 다각형 변까지 가장 짧은 거리 (m)."""
    best = math.inf
    n = len(points)
    for i in range(n):
        a, b = points[i], points[(i + 1) % n]
        ax, ay = a
        dx, dy = b[0] - ax, b[1] - ay
        length2 = dx * dx + dy * dy
        t = 0.0 if length2 == 0 else max(
            0.0, min(1.0, ((point[0] - ax) * dx + (point[1] - ay) * dy)
                     / length2))
        best = min(best, math.hypot(point[0] - (ax + t * dx),
                                    point[1] - (ay + t * dy)))
    return best


def point_in_polygon(point, points):
    """경계 위를 포함해 점이 다각형 안인지 (ray casting)."""
    x, y = point
    n = len(points)
    for i in range(n):
        if _on_segment(point, points[i], points[(i + 1) % n]):
            return True
    inside = False
    for i in range(n):
        x1, y1 = points[i]
        x2, y2 = points[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            if x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
                inside = not inside
    return inside


def is_inside(zone, point, margin=0.0):
    """경계 여유 margin(m)을 두고 구역 안인지. 안쪽 판정은 경계 위를 포함."""
    if point_in_polygon(point, zone.points):
        return True
    return margin > 0.0 and distance_to_boundary(point, zone.points) <= margin


def parse_zones(data, expected_frame='map'):
    """YAML에서 읽은 dict를 Zone 목록으로. 틀리면 ValueError."""
    if not isinstance(data, dict) or not isinstance(data.get('zones'), list):
        raise ValueError("zones file needs a top-level 'zones' list")
    zones, seen = [], set()
    for i, z in enumerate(data['zones']):
        if not isinstance(z, dict):
            raise ValueError(f'zones[{i}] must be a mapping')
        zid = z.get('zone_id')
        if not isinstance(zid, str) or not zid:
            raise ValueError(f'zones[{i}] needs a non-empty zone_id')
        if zid in seen:
            raise ValueError(f'duplicate zone_id {zid!r}')
        seen.add(zid)
        frame = z.get('frame_id', expected_frame)
        if frame != expected_frame:
            raise ValueError(
                f'zone {zid!r} frame_id {frame!r}, expected {expected_frame!r}')
        raw = z.get('points')
        if not isinstance(raw, list) or len(raw) < 3:
            raise ValueError(f'zone {zid!r} needs at least 3 points')
        try:
            pts = tuple((float(p[0]), float(p[1])) for p in raw)
        except (TypeError, ValueError, IndexError):
            raise ValueError(f'zone {zid!r} points must be [x, y] numbers')
        if not all(math.isfinite(v) for p in pts for v in p):
            raise ValueError(f'zone {zid!r} has a non-finite point')
        if not is_simple(pts):
            raise ValueError(f'zone {zid!r} polygon crosses itself')
        zones.append(Zone(zid, pts))
    return zones


def load_zones(path, expected_frame='map'):
    """파일에서 (map_version, Zone 목록)을 읽는다."""
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f)
    return str((data or {}).get('map_version', '')), parse_zones(
        data, expected_frame)


class ZoneTracker:
    """트랙마다 구역 안 여부를 기억해 ENTERED·INSIDE·EXITED를 만든다."""

    def __init__(self, zones):
        self.zones = list(zones)
        self._inside = {}   # track_id → {zone_id: bool}

    def reset(self):
        self._inside = {}

    def forget(self, live_track_ids):
        """사라진 트랙의 상태를 지운다."""
        for tid in list(self._inside):
            if tid not in live_track_ids:
                del self._inside[tid]

    def update(self, track_id, point, margin=0.0, hysteresis=0.0):
        """
        위치가 유효한 트랙 하나를 갱신해 (zone_event, zone_id)를 돌려준다.

        point가 None이면(위치 무효·트랙 미추적) 상태를 바꾸지 않고 NONE.
        """
        if point is None or not self.zones:
            return ZONE_NONE, ''
        prev = self._inside.setdefault(track_id, {})
        best, best_id = ZONE_NONE, ''
        for zone in self.zones:
            was = prev.get(zone.zone_id, False)
            now = is_inside(zone, point, margin + (hysteresis if was else 0.0))
            if now and not was:
                event = ZONE_ENTERED
            elif now:
                event = ZONE_INSIDE
            elif was:
                event = ZONE_EXITED
            else:
                event = ZONE_NONE
            prev[zone.zone_id] = now
            if _PRIORITY[event] > _PRIORITY[best]:
                best, best_id = event, zone.zone_id
        return best, best_id
