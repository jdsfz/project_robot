"""fleet_view 거리 계산 시험."""
from raspbot_bringup.fleet_view import closest


def test_closest_uses_live_robots_only():
    assert closest({}, 0.0) is None
    assert closest({'r1': (0.0, 0.0, 10.0)}, 10.0) is None
    poses = {'r1': (0.0, 0.0, 10.0), 'r2': (3.0, 4.0, 10.0), 'r3': (0.0, 1.0, 5.0)}
    assert closest(poses, 10.5) == 5.0      # r3 는 끊긴 지 5 초라 뺌
    assert closest(poses, 5.5) == 1.0
