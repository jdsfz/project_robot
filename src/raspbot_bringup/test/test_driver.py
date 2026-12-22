import math
import signal
import subprocess
import sys
import time
from types import SimpleNamespace

from geometry_msgs.msg import Twist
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


class FakeBot:
    """Raspbot_Lib 처럼 통신이 끊기면 예외 없이 None 을 돌려주는 가짜 보드."""

    def __init__(self, data=None):
        self.data = data
        self.writes = []

    def read_data_array(self, reg, length):
        return self.data

    def __getattr__(self, name):
        return lambda *args: self.writes.append((name, *args))


def use_fake_lib(monkeypatch, bot):
    monkeypatch.setitem(sys.modules, 'Raspbot_Lib', SimpleNamespace(Raspbot=lambda: bot))


def test_board_without_response_refuses_start(monkeypatch):
    """C-A4 #9: 라이브러리는 있어도 보드가 응답하지 않으면 시작 거부."""
    import rclpy
    bot = FakeBot(None)
    use_fake_lib(monkeypatch, bot)
    rclpy.init()
    try:
        with pytest.raises(RuntimeError, match='응답하지 않음.*mock:=true'):
            RaspbotDriver()
        assert bot.writes == []
    finally:
        rclpy.shutdown()


def test_ultrasonic_failure_publishes_nothing(monkeypatch):
    """읽기 실패를 inf(앞이 비었음)로 내지 않고, 콜백도 죽지 않는다."""
    import rclpy
    bot = FakeBot([1])
    use_fake_lib(monkeypatch, bot)
    rclpy.init()
    try:
        node = RaspbotDriver()
        sent = []
        monkeypatch.setattr(node.scan_pub, 'publish', sent.append)
        node.read_ultrasonic()
        assert math.isclose(sent[0].ranges[0], 0.257, abs_tol=1e-6)  # 0x0101 mm

        bot.data = None
        node.read_ultrasonic()

        def broken(reg, length):
            raise OSError('I2C')
        bot.read_data_array = broken
        node.read_ultrasonic()
        assert len(sent) == 1
        node.destroy_node()
    finally:
        rclpy.shutdown()


@pytest.mark.parametrize('sig', [signal.SIGTERM, signal.SIGINT])
def test_signal_stops_motors(sig, tmp_path, monkeypatch):
    """A-SAF-03: launch 가 SIGTERM 으로 꺼도 모터 0 을 내고 정상 종료."""
    import rclpy
    monkeypatch.setenv('ROS_DOMAIN_ID', '94')  # 다른 시뮬·실물에 명령이 새지 않게
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    log = tmp_path / 'driver.log'

    def motor_lines():
        return [x for x in log.read_text().splitlines() if '모터 {' in x]

    with log.open('w') as f:
        # cmd_timeout 을 길게: 마지막 0 이 명령 만료가 아니라 종료 정리에서 나온 것임을 보장
        proc = subprocess.Popen(
            [sys.executable, '-c',
             'import sys; from raspbot_bringup.raspbot_driver import main; sys.exit(main())',
             '--ros-args', '-p', 'mock:=true', '-p', 'cmd_timeout:=60.0'],
            stdout=f, stderr=subprocess.STDOUT)
    rclpy.init()
    try:
        node = rclpy.create_node('test_cmd')
        pub = node.create_publisher(Twist, 'cmd_vel_safe', 10)
        cmd = Twist()
        cmd.linear.x = 0.1
        deadline = time.monotonic() + 20
        while not any("'fl': 27" in x for x in motor_lines()):
            assert time.monotonic() < deadline, log.read_text()
            pub.publish(cmd)
            time.sleep(0.1)
        proc.send_signal(sig)
        assert proc.wait(timeout=5) == 0, log.read_text()
        assert "{'fl': 0, 'rl': 0, 'fr': 0, 'rr': 0}" in motor_lines()[-1]
        node.destroy_node()
    finally:
        proc.kill()
        proc.wait()
        rclpy.shutdown()


def test_servo_faces_front_up20_and_approaches_from_above(monkeypatch):
    """B 실측(12-21): pan 122 정면, tilt 49 = 위로 20°(DEC-008, 사용자 12-22), tilt 는 늘 위에서 내려와 맞춤."""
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
    assert calls[1:] == [(2, 59), (2, 49)]
