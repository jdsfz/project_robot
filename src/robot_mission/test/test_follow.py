"""추종 목표 계산과 갱신 판단 시험 (T-C-11, T-C-18, T-C-19의 계산부)."""

import math
from types import SimpleNamespace as NS

import pytest

from robot_mission import follow, observation_intake as intake

SEC = 1_000_000_000
NOW = 100 * SEC
TARGET = ('cam', 's1', 7)
# 시험용 고정값이며 팀 결정값이 아니다.
CONFIG = follow.FollowConfig(standoff_m=1.0, update_threshold_m=0.5,
                             min_interval_ns=2 * SEC)
SQUARE = {'zone_id': 'z', 'points': [[2, -1], [4, -1], [4, 1], [2, 1]]}


def stamp(ns):
    return NS(sec=ns // SEC, nanosec=ns % SEC)


def obs(track=7, x=4.0, y=0.0, **changes):
    ppe = NS(state=intake.PPE_NOT_WORN, confidence=0.9, reason='',
             confirmed_state=intake.PPE_NOT_WORN)
    values = {
        'observation_id': f'o{track}', 'track_id': track,
        'track_state': intake.TRACK_TRACKED, 'last_seen': stamp(NOW),
        'valid_until': stamp(NOW + SEC), 'position_valid': True,
        'position': NS(x=x, y=y, z=0.0), 'helmet': ppe, 'vest': ppe, 'gloves': ppe}
    return NS(**{**values, **changes})


def frame(*observations, **changes):
    values = {
        'camera_id': 'cam', 'session_id': 's1',
        'header': NS(stamp=stamp(NOW), frame_id='map'),
        'source_status': intake.SOURCE_CAMERA_OK, 'observations': list(observations)}
    return NS(**{**values, **changes})


def evaluate(fr, *, current=follow.GoalPose(0.0, 0.0, 0.0), now=NOW, last=None,
             hazards=(), drivable=None, ref=(0.0, 0.0)):
    return follow.evaluate(fr, TARGET, ref, current, CONFIG, now_ns=now,
                           last_replace_ns=last, hazard_zones=hazards,
                           drivable_areas=drivable)


def plan(target, hazards=(), drivable=None):
    return follow.plan_goal(target, (0.0, 0.0), CONFIG, hazard_zones=hazards,
                            drivable_areas=drivable)


@pytest.mark.parametrize('target, ref, expected', [
    ((4, 0), (0, 0), (3, 0, 0)),
    ((0, 4), (0, 0), (0, 3, math.pi / 2)),
    ((0, 0), (3, 4), (0.6, 0.8, math.atan2(-4, -3))),
    ((0.5, 0), (0, 0), (-0.5, 0, 0)),  # 대기 거리보다 가까우면 물러난다
])
def test_standoff_pose_faces_target(target, ref, expected):
    goal = follow.standoff_goal(target, ref, 1.0)
    assert (goal.x, goal.y, goal.yaw) == pytest.approx(expected)
    assert math.dist((goal.x, goal.y), target) == pytest.approx(1.0)


@pytest.mark.parametrize('target, ref', [
    ((1, 2), (1, 2)), ((1, 2), (1 + 1e-9, 2)),
    ((math.nan, 0), (0, 0)), ((1, 0), (math.inf, 0)), ((1e308, 0), (-1e308, 0)),
])
def test_no_direction_gives_no_goal(target, ref):
    assert follow.standoff_goal(target, ref, 1.0) is None
    assert follow.plan_goal(target, ref, CONFIG, hazard_zones=[],
                            drivable_areas=None) == (None, follow.NO_DIRECTION)


@pytest.mark.parametrize('target_x, inside', [
    (2.999, False), (3.0, True), (3.5, True), (5.0, True), (5.001, False)])
def test_zone_edges(target_x, inside):
    # 후보 x = target_x - 1, 구역은 x 2~4
    goal, reason = plan((target_x, 0.0), hazards=[SQUARE])
    assert (goal is None) == inside
    assert reason == (follow.IN_HAZARD_ZONE if inside else '')
    goal, reason = plan((target_x, 0.0), drivable=[SQUARE])
    assert (goal is not None) == inside
    assert reason == ('' if inside else follow.OUTSIDE_DRIVABLE)


def test_zone_vertex_concave_and_later_zone():
    # 후보 (3, 0)이 꼭짓점 위
    corner = {'zone_id': 'c', 'points': [[3, 0], [5, 0], [5, 2]]}
    far = {'zone_id': 'f', 'points': [[8, 8], [9, 8], [9, 9]]}
    assert plan((4, 0), hazards=[far, corner])[1] == follow.IN_HAZARD_ZONE
    # ㄷ자 구역의 파인 곳은 밖이다
    notch = {'zone_id': 'n', 'points': [
        [2, -2], [4, -2], [4, 2], [2, 2], [2, 1], [3.5, 1], [3.5, -1], [2, -1]]}
    assert plan((4, 0), hazards=[notch])[0] is not None


def test_target_in_hazard_but_goal_outside_is_allowed():
    zone = {'zone_id': 'z', 'points': [[3.5, -1], [5, -1], [5, 1], [3.5, 1]]}
    result = evaluate(frame(obs()), hazards=[zone])
    assert result.action == follow.UPDATE
    assert (result.goal.x, result.goal.y) == (3.0, 0.0)


@pytest.mark.parametrize('zones', [
    None, [{}], ['z'], [{'zone_id': '', 'points': SQUARE['points']}],
    [{'zone_id': 'z', 'points': [[0, 0], [1, 1]]}],
    [{'zone_id': 'z', 'points': [[0, 0], [1, 1], [2, 2]]}],
    [{'zone_id': 'z', 'points': [[0, 0], [1, math.nan], [2, 0]]}],
    [{'zone_id': 'z', 'points': [[0, 0], [1, 1], [1, 1], [0, 0]]}],
    # float로 못 바꾸는 정수, 바꿀 수는 있지만 곱이 넘치는 정수
    [{'zone_id': 'z', 'points': [[0, 0], [10**400, 0], [0, 1]]}],
    [{'zone_id': 'z', 'points': [[0, 0], [10**300, 0], [0, 10**300]]}],
])
def test_malformed_zone_is_rejected(zones):
    assert plan((4, 0), hazards=zones) == (None, follow.INVALID_AREA)


@pytest.mark.parametrize('points', [
    [[10, 0], [14, 4], [14, 0], [10, 2]],  # 나비 모양, 면적 합은 0이 아님
    [[10, 0], [14, 0], [14, 4], [12, 0], [10, 4]],  # 꼭짓점이 다른 변에 닿음
    [[10, 0], [14, 0], [12, 0], [12, 4]],  # 변이 되돌아 겹침
])
def test_self_intersecting_zone_is_rejected(points):
    for ring in (points, points[::-1], points + points[:1]):
        zone = {'zone_id': 'z', 'points': ring}
        assert plan((4, 0), hazards=[zone]) == (None, follow.INVALID_AREA)
        assert plan((4, 0), drivable=[zone]) == (None, follow.INVALID_AREA)


def test_closed_ring_and_collinear_vertex_are_valid():
    ring = [[2, -1], [3, -1], [4, -1], [4, 1], [2, 1], [2, -1]]
    zone = {'zone_id': 'z', 'points': ring}
    assert plan((4, 0), hazards=[zone])[1] == follow.IN_HAZARD_ZONE
    assert plan((6, 0), hazards=[zone])[0] is not None


@pytest.mark.parametrize('frame_id', ['odom', '', None])
def test_zone_in_other_frame_is_rejected(frame_id):
    zone = {**SQUARE, 'frame_id': frame_id}
    assert plan((9, 0), hazards=[zone]) == (None, follow.INVALID_AREA)
    assert plan((4, 0), drivable=[zone]) == (None, follow.INVALID_AREA)


def test_zone_in_map_frame_is_used():
    zone = {**SQUARE, 'frame_id': 'map'}
    assert plan((9, 0), hazards=[zone])[0] is not None
    assert plan((4, 0), hazards=[zone])[1] == follow.IN_HAZARD_ZONE


def test_empty_drivable_rejects_everything():
    assert plan((4, 0), drivable=[]) == (None, follow.OUTSIDE_DRIVABLE)


@pytest.mark.parametrize('current_x, action, reason', [
    (math.nextafter(2.5, 3), follow.KEEP, follow.BELOW_THRESHOLD),
    (2.5, follow.UPDATE, follow.GOAL_MOVED),
    (math.nextafter(2.5, 2), follow.UPDATE, follow.GOAL_MOVED),
])
def test_update_threshold(current_x, action, reason):
    result = evaluate(frame(obs()), current=follow.GoalPose(current_x, 0.0, 0.0))
    assert (result.action, result.reason) == (action, reason)
    assert (result.goal is not None) == (action == follow.UPDATE)
    assert result.valid_until_ns == NOW + SEC


@pytest.mark.parametrize('dx, dy, action', [
    (0.0, 0.5, follow.UPDATE), (0.0, -0.5, follow.UPDATE),
    (0.0, 0.499, follow.KEEP),
    (0.4, 0.4, follow.UPDATE),  # 각 축은 임계 미만, 거리는 이상
    (0.3, -0.3, follow.KEEP),
])
def test_update_threshold_uses_both_axes(dx, dy, action):
    # 후보는 (3, 0)
    result = evaluate(frame(obs()), current=follow.GoalPose(3.0 - dx, -dy, 0.0))
    assert result.action == action


def test_evaluate_uses_reference_position():
    result = evaluate(frame(obs(x=4.0, y=5.0)), ref=(1.0, 1.0))
    assert result.action == follow.UPDATE
    assert (result.goal.x, result.goal.y, result.goal.yaw) == pytest.approx(
        (3.4, 4.2, math.atan2(4, 3)))


def test_fixed_reference_keeps_goal_while_target_is_still():
    ref = (1.0, 1.0)
    first = evaluate(frame(obs(x=4.0, y=5.0)), ref=ref).goal
    for track_y in (5.0, 5.1, 4.9):  # 정지와 임계 미만의 흔들림
        result = evaluate(frame(obs(x=4.0, y=track_y)), ref=ref, current=first)
        assert (result.action, result.reason) == (follow.KEEP, follow.BELOW_THRESHOLD)
    # 우회한 로봇의 현재 위치를 넘기면 대상이 멈춰 있어도 갱신된다 (쓰면 안 되는 방식)
    moved = evaluate(frame(obs(x=4.0, y=5.0)), ref=(7.0, 1.0), current=first)
    assert moved.action == follow.UPDATE


@pytest.mark.parametrize('elapsed, action', [
    (-1, follow.KEEP), (2 * SEC - 1, follow.KEEP),
    (2 * SEC, follow.UPDATE), (2 * SEC + 1, follow.UPDATE)])
def test_min_interval(elapsed, action):
    result = evaluate(frame(obs()), last=NOW - elapsed)
    assert result.action == action
    if action == follow.KEEP:
        assert result.reason == follow.MIN_INTERVAL


def test_rejected_candidate_keeps_without_goal():
    result = evaluate(frame(obs()), hazards=[SQUARE])
    assert (result.action, result.reason, result.goal) == (
        follow.KEEP, follow.IN_HAZARD_ZONE, None)


@pytest.mark.parametrize('others', [
    [obs(8, x=9.0)], [obs(8, track_state=intake.TRACK_TEMPORARILY_LOST)]])
def test_other_person_in_frame_is_not_a_change(others):
    for observations in ([obs(), *others], [*others, obs()]):
        result = evaluate(frame(*observations))
        assert result.action == follow.UPDATE
        assert result.goal.x == 3.0


LOST = {'track_state': intake.TRACK_TEMPORARILY_LOST}


@pytest.mark.parametrize('fr, reason, detail', [
    (frame(obs(8)), follow.TARGET_CHANGED, 'track_missing'),
    (frame(obs(), session_id='s2'), follow.TARGET_CHANGED, 'session_changed'),
    (frame(session_id='s2'), follow.TARGET_CHANGED, 'session_changed'),
    (frame(obs(), obs()), follow.TARGET_CHANGED, 'duplicate_track'),
    (frame(obs(**LOST)), follow.TARGET_LOST, intake.TEMPORARILY_LOST),
    (frame(obs(8), obs(**LOST)), follow.TARGET_LOST, intake.TEMPORARILY_LOST),
    (frame(), follow.TARGET_LOST, intake.NO_TARGET),
    (frame(obs(track_state=intake.TRACK_EXPIRED)),
     follow.TARGET_EXPIRED, intake.EXPIRED),
    (None, follow.INPUT_LOST, 'no_frame'),
    (frame(source_status=intake.SOURCE_STALE), follow.INPUT_LOST, intake.STALE),
    (frame(source_status=intake.SOURCE_DISCONNECTED),
     follow.INPUT_LOST, intake.DISCONNECTED),
    (frame(source_status=intake.SOURCE_INVALID),
     follow.INPUT_LOST, intake.SOURCE_INVALID_STATUS),
    (frame(source_status=intake.SOURCE_UNKNOWN),
     follow.INPUT_LOST, intake.SOURCE_UNKNOWN_STATUS),
    (frame(obs(position_valid=False)),
     follow.POSITION_INVALID, intake.INVALID_POSITION),
    (frame(obs(x=math.nan)), follow.POSITION_INVALID, intake.INVALID_POSITION),
    (frame(obs(), header=NS(stamp=stamp(NOW), frame_id='odom')),
     follow.POSITION_INVALID, intake.WRONG_FRAME),
    (frame(obs(valid_until=None)), follow.INPUT_INVALID, intake.INVALID_TIME),
    (frame(obs(), header=NS(stamp=stamp(NOW + SEC), frame_id='map')),
     follow.INPUT_INVALID, intake.FUTURE_STAMP),
    (frame(obs(), camera_id=''), follow.INPUT_INVALID, intake.INVALID_SOURCE_ID),
    (NS(), follow.INPUT_INVALID, intake.INVALID_SOURCE_ID),
    # 대상이 둘째여야 프레임 결정을 관측 결정으로 잘못 짝지은 경우도 드러난다
    (frame(obs(8), obs(), source_status=intake.SOURCE_STALE),
     follow.INPUT_INVALID, intake.UNEXPECTED_OBSERVATIONS),
    (frame(obs(8), obs(), header=NS(stamp=None, frame_id='map')),
     follow.INPUT_INVALID, intake.INVALID_STAMP),
    (frame(observations=None), follow.INPUT_INVALID, intake.MALFORMED_FRAME),
])
def test_stop_reasons(fr, reason, detail):
    result = evaluate(fr)
    assert (result.action, result.reason, result.detail, result.goal) == (
        follow.STOP, reason, detail, None)


def test_valid_until_boundary():
    fr = frame(obs())
    assert evaluate(fr, now=NOW + SEC - 1).action == follow.UPDATE
    result = evaluate(fr, now=NOW + SEC)
    assert (result.action, result.reason) == (follow.STOP, follow.TARGET_EXPIRED)


def test_other_camera_is_no_evidence():
    for fr in (frame(obs(), camera_id='cam2'),
               frame(camera_id='cam2', source_status=intake.SOURCE_DISCONNECTED)):
        result = evaluate(fr)
        assert (result.action, result.reason, result.valid_until_ns) == (
            follow.KEEP, follow.OTHER_CAMERA, None)


@pytest.mark.parametrize('name', ['standoff_m', 'update_threshold_m', 'min_interval_ns'])
@pytest.mark.parametrize('value', [math.nan, math.inf, -math.inf, 0, -1, None, True, '1'])
def test_bad_config(name, value):
    values = {'standoff_m': 1.0, 'update_threshold_m': 0.5, 'min_interval_ns': SEC}
    with pytest.raises(ValueError):
        follow.FollowConfig(**{**values, name: value})


def test_config_has_no_defaults_and_interval_is_int():
    with pytest.raises(TypeError):
        follow.FollowConfig()
    with pytest.raises(ValueError):
        follow.FollowConfig(1.0, 0.5, 1.5)


def test_goal_pose_must_be_finite():
    with pytest.raises(ValueError):
        follow.GoalPose(math.nan, 0.0, 0.0)
