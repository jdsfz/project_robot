"""위험구역 경계 판정과 이벤트 상태 (VIS-08, T-B-08)."""

from pathlib import Path

import pytest
from robot_perception import zones as z

CONFIG = Path(__file__).parents[1] / 'config'
SQUARE = z.Zone('sq', ((0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)))
# 오목 다각형 (L자)
L_SHAPE = z.Zone('l', ((0, 0), (4, 0), (4, 1), (1, 1), (1, 4), (0, 4)))


def test_point_in_polygon_inside_outside_boundary():
    assert z.point_in_polygon((1, 1), SQUARE.points)
    assert not z.point_in_polygon((3, 1), SQUARE.points)
    assert z.point_in_polygon((2, 1), SQUARE.points)      # 변 위
    assert z.point_in_polygon((0, 0), SQUARE.points)      # 꼭짓점


def test_concave_polygon():
    assert z.point_in_polygon((0.5, 3.0), L_SHAPE.points)
    assert z.point_in_polygon((3.0, 0.5), L_SHAPE.points)
    assert not z.point_in_polygon((3.0, 3.0), L_SHAPE.points)  # 오목한 곳


def test_margin_extends_zone_conservatively():
    assert not z.is_inside(SQUARE, (2.4, 1.0))
    assert z.is_inside(SQUARE, (2.4, 1.0), margin=0.5)
    assert not z.is_inside(SQUARE, (2.6, 1.0), margin=0.5)
    assert z.distance_to_boundary((2.4, 1.0), SQUARE.points) == pytest.approx(
        0.4)


def test_simple_polygon_check():
    assert z.is_simple(SQUARE.points)
    assert z.is_simple(L_SHAPE.points)
    bowtie = ((0, 0), (2, 2), (2, 0), (0, 2))
    assert not z.is_simple(bowtie)


def test_event_sequence_enter_inside_exit_once():
    t = z.ZoneTracker([SQUARE])
    seq = [t.update(1, p) for p in [(3, 1), (1, 1), (1.5, 1), (3, 1), (3.5, 1)]]
    assert seq == [(z.ZONE_NONE, ''), (z.ZONE_ENTERED, 'sq'),
                   (z.ZONE_INSIDE, 'sq'), (z.ZONE_EXITED, 'sq'),
                   (z.ZONE_NONE, '')]


def test_first_seen_inside_is_entered():
    t = z.ZoneTracker([SQUARE])
    assert t.update(7, (1, 1)) == (z.ZONE_ENTERED, 'sq')
    assert t.update(7, (1, 1)) == (z.ZONE_INSIDE, 'sq')


def test_invalid_position_keeps_state_without_exited():
    t = z.ZoneTracker([SQUARE])
    t.update(1, (1, 1))
    assert t.update(1, None) == (z.ZONE_NONE, '')       # 안 보임 ≠ 나감
    assert t.update(1, (1, 1)) == (z.ZONE_INSIDE, 'sq')  # 다시 보여도 안
    assert t.update(1, None) == (z.ZONE_NONE, '')
    assert t.update(1, (3, 1)) == (z.ZONE_EXITED, 'sq')


def test_tracks_are_independent_and_forget_new_id():
    t = z.ZoneTracker([SQUARE])
    t.update(1, (1, 1))
    assert t.update(2, (3, 1)) == (z.ZONE_NONE, '')
    t.forget({2})
    # 지워진 트랙 ID가 다시 나오면 새 트랙처럼 ENTERED
    assert t.update(1, (1, 1)) == (z.ZONE_ENTERED, 'sq')


def test_margin_makes_boundary_event_earlier():
    t = z.ZoneTracker([SQUARE])
    assert t.update(1, (2.4, 1), margin=0.5) == (z.ZONE_ENTERED, 'sq')
    assert t.update(1, (2.8, 1), margin=0.5) == (z.ZONE_EXITED, 'sq')


def test_hysteresis_keeps_inside_until_farther_out():
    t = z.ZoneTracker([SQUARE])
    assert t.update(1, (2.4, 1), 0.5, 0.3) == (z.ZONE_ENTERED, 'sq')
    # 들어올 때 경계는 0.5 m, 안에 있던 트랙은 0.8 m까지 유지
    assert t.update(1, (2.7, 1), 0.5, 0.3) == (z.ZONE_INSIDE, 'sq')
    assert t.update(1, (2.9, 1), 0.5, 0.3) == (z.ZONE_EXITED, 'sq')
    # 나간 뒤에는 다시 0.5 m 안으로 와야 들어온 것
    assert t.update(1, (2.7, 1), 0.5, 0.3) == (z.ZONE_NONE, '')
    assert t.update(1, (2.4, 1), 0.5, 0.3) == (z.ZONE_ENTERED, 'sq')


def test_overlapping_zones_pick_entered_first():
    near = z.Zone('near', ((1.0, 0.0), (3.0, 0.0), (3.0, 2.0), (1.0, 2.0)))
    t = z.ZoneTracker([SQUARE, near])
    t.update(1, (0.5, 1))                       # sq 안
    # near로 이동: sq에서는 INSIDE 유지(1.5 x), near는 ENTERED → ENTERED가 이김
    assert t.update(1, (1.5, 1)) == (z.ZONE_ENTERED, 'near')
    # sq를 벗어나 near 안: sq는 EXITED, near는 INSIDE → EXITED가 이김
    assert t.update(1, (2.5, 1)) == (z.ZONE_EXITED, 'sq')
    assert t.update(1, (2.5, 1)) == (z.ZONE_INSIDE, 'near')


def test_reset_clears_state():
    t = z.ZoneTracker([SQUARE])
    t.update(1, (1, 1))
    t.reset()
    assert t.update(1, (1, 1)) == (z.ZONE_ENTERED, 'sq')


def test_no_zones_gives_none():
    assert z.ZoneTracker([]).update(1, (1, 1)) == (z.ZONE_NONE, '')


@pytest.mark.parametrize('data,msg', [
    (None, 'zones'),
    ({'zones': 'x'}, 'zones'),
    ({'zones': [{'zone_id': '', 'points': [[0, 0], [1, 0], [1, 1]]}]},
     'zone_id'),
    ({'zones': [{'zone_id': 'a', 'points': [[0, 0], [1, 0]]}]}, '3 points'),
    ({'zones': [{'zone_id': 'a', 'frame_id': 'odom',
                 'points': [[0, 0], [1, 0], [1, 1]]}]}, 'frame_id'),
    ({'zones': [{'zone_id': 'a',
                 'points': [[0, 0], [2, 2], [2, 0], [0, 2]]}]}, 'crosses'),
    ({'zones': [{'zone_id': 'a', 'points': [[0, 0], [1, 0], [1, 1]]},
                {'zone_id': 'a', 'points': [[0, 0], [1, 0], [1, 1]]}]},
     'duplicate'),
    ({'zones': [{'zone_id': 'a', 'points': [[0, 0], ['x', 0], [1, 1]]}]},
     'numbers'),
])
def test_parse_rejects_bad_files(data, msg):
    with pytest.raises(ValueError, match=msg):
        z.parse_zones(data)


def test_classroom_zone_file_loads_and_matches_fake_zone():
    from robot_perception import fake_scenarios as fs
    version, zone_list = z.load_zones(CONFIG / 'zones_classroom.yaml')
    assert version
    assert {x.zone_id for x in zone_list} == {
        'danger_zone', 'pillar_front', 'pillar_back'}
    danger = next(x for x in zone_list if x.zone_id == 'danger_zone')
    # 가짜 시나리오의 위험구역 사각형과 같은 범위
    x0, x1, y0, y1 = fs.DANGER_ZONE
    xs = [p[0] for p in danger.points]
    ys = [p[1] for p in danger.points]
    assert (min(xs), max(xs), min(ys), max(ys)) == pytest.approx(
        (x0, x1, y0, y1))
