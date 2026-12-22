import math

import pytest
from raspbot_bringup.raspbot_driver import integrate, RaspbotDriver, to_power, wheel_speeds
from rclpy.parameter import Parameter

R, LX, LY = 0.03, 0.0586, 0.0679


def signs(w):
    return {k: (v > 0) - (v < 0) for k, v in w.items()}


def test_forward_all_wheels_same():
    w = wheel_speeds(0.2, 0, 0, R, LX, LY)
    assert signs(w) == {'fl': 1, 'fr': 1, 'rl': 1, 'rr': 1}
    assert math.isclose(w['fl'], 0.2 / R)


def test_turn_left_matches_flask_pattern():  # manual_jiy.py LEFT: 왼쪽 −, 오른쪽 +
    assert signs(wheel_speeds(0, 0, 1.0, R, LX, LY)) == {'fl': -1, 'rl': -1, 'fr': 1, 'rr': 1}


def test_strafe_left():
    assert signs(wheel_speeds(0, 0.2, 0, R, LX, LY)) == {'fl': -1, 'fr': 1, 'rl': 1, 'rr': -1}


def test_power_clamped():
    assert to_power(100.0, 8.0, 100) == 100
    assert to_power(-5.0, 8.0, 100) == -40


def test_integrate_forward_then_turned():
    x, y, th = integrate(0, 0, 0, 0.2, 0, 0, 1.0)
    assert (round(x, 3), round(y, 3)) == (0.2, 0.0)
    x, y, th = integrate(0, 0, math.pi / 2, 0.2, 0, 0, 1.0)
    assert (round(x, 3), round(y, 3)) == (0.0, 0.2)


def test_all_flask_patterns():  # manual_jiy.py MOVES (FL, RL, FR, RR) 와 같은 방향
    order = ('fl', 'rl', 'fr', 'rr')
    for (vx, wz), pattern in {(0.1, 0): (1, 1, 1, 1), (-0.1, 0): (-1, -1, -1, -1),
                              (0, 1.0): (-1, -1, 1, 1), (0, -1.0): (1, 1, -1, -1)}.items():
        s = signs(wheel_speeds(vx, 0, wz, R, LX, LY))
        assert tuple(s[k] for k in order) == pattern


def test_no_lib_fails_unless_mock():
    """C-A4 #9: Raspbot_Lib 가 없는 PC 에서 mock 을 안 켜면 조용히 모의로 돌지 않고 실패."""
    import rclpy
    rclpy.init()
    try:
        with pytest.raises(RuntimeError, match='mock:=true'):
            RaspbotDriver()
        node = RaspbotDriver(parameter_overrides=[Parameter('mock', value=True)])
        assert node.bot is None
        node.destroy_node()
    finally:
        rclpy.shutdown()


def test_driver_timers_use_steady_clock():
    """명령 만료(마지막 방어선)가 벽시계 건너뜀에 늦지 않게."""
    import rclpy
    from rclpy.clock import ClockType
    rclpy.init()
    try:
        node = RaspbotDriver(parameter_overrides=[Parameter('mock', value=True)])
        assert [t.clock.clock_type for t in node.timers] == [ClockType.STEADY_TIME] * 2  # tick·초음파
        node.destroy_node()
    finally:
        rclpy.shutdown()


def test_servo_faces_front_level_and_approaches_from_above(monkeypatch):
    """B 실측(12-21): pan 122 정면, tilt 25 수평(사용자 12-22), tilt 는 늘 위에서 내려와 맞춤."""
    import sys
    import types

    import rclpy
    calls = []

    class FakeBot:
        def Ctrl_Servo(self, sid, angle):  # noqa: N802  라이브러리 함수 이름 그대로
            calls.append((sid, angle))

        def Ctrl_Ulatist_Switch(self, state):  # noqa: N802
            pass

        def Ctrl_Muto(self, mid, speed):  # noqa: N802
            pass

        def read_data_array(self, reg, n):
            return [0] * n

    monkeypatch.setitem(sys.modules, 'Raspbot_Lib', types.SimpleNamespace(Raspbot=FakeBot))
    monkeypatch.setattr('raspbot_bringup.raspbot_driver.time.sleep', lambda s: None)
    rclpy.init()
    try:
        node = RaspbotDriver(parameter_overrides=[Parameter('ultrasonic', value=False)])
        node.destroy_node()
    finally:
        rclpy.shutdown()
    assert calls[0] == (1, 122)
    assert calls[1:] == [(2, 35), (2, 25)]
