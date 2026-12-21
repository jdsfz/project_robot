import math

from raspbot_bringup.sim_truth_localizer import map_to_odom, yaw_of


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]


def close(a, b):
    return all(math.isclose(x, y, abs_tol=1e-9) for x, y in zip(a, b))


def test_no_drift_gives_start_pose():
    """Odom 이 정확하면 보정값 = 시작 위치 (기존 static TF 와 같음)."""
    start = (-1.6, 2.9, 0.0)
    odom = (1.2, 0.1, 0.3)
    assert close(map_to_odom(compose(start, odom), odom), start)


def test_correction_puts_base_at_truth():
    """어떤 odom 오차든 map→odom · odom = 정답."""
    truth, odom = (-0.148, 2.765, 0.001), (1.704, -0.010, 0.082)  # 12-21 hl2 인계점 값
    assert close(compose(map_to_odom(truth, odom), odom), truth)
    truth, odom = (1.0, -2.0, 3.0), (-0.5, 0.7, -2.5)  # 각도가 ±π 를 넘는 경우
    m = map_to_odom(truth, odom)
    assert -math.pi <= m[2] <= math.pi
    x, y, th = compose(m, odom)
    assert math.isclose(x, 1.0) and math.isclose(y, -2.0)
    assert math.isclose(math.cos(th), math.cos(3.0)) and math.isclose(math.sin(th), math.sin(3.0))


def test_yaw_of():
    assert math.isclose(yaw_of(math.sin(0.6), math.cos(0.6)), 1.2)
