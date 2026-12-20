from raspbot_bringup.safety_monitor import (
    decide, REASON_CMD_TIMEOUT, REASON_ESTOP, REASON_NONE, REASON_OBSTACLE, REASON_SENSOR_LOST,
    still_held)

P = {'cmd_timeout': 0.5, 'sensor_timeout': 1.0, 'max_linear': 0.2, 'max_angular': 1.0,
     'stop_distance': 0.15}
FWD = (0.1, 0.0, 0.0)
CLEAR = (10.0, 2.0)  # 10초에 받은 전방 2 m


def test_nav_command_passes():
    assert decide(10.0, None, (10.0, FWD), False, CLEAR, P) == (FWD, REASON_NONE)


def test_command_timeout_stops():  # A-SAF-01
    assert decide(10.6, None, (10.0, FWD), False, CLEAR, P) == ((0, 0, 0), REASON_CMD_TIMEOUT)


def test_idle_is_not_timeout():
    assert decide(10.6, None, (10.0, (0, 0, 0)), False, CLEAR, P)[1] == REASON_NONE
    assert decide(10.0, None, None, False, CLEAR, P)[1] == REASON_NONE


def test_estop_wins():  # A-SAF-02
    assert decide(10.0, (10.0, FWD), (10.0, FWD), True, CLEAR, P) == ((0, 0, 0), REASON_ESTOP)


def test_teleop_beats_nav():  # A-SAF-04
    assert decide(10.0, (10.0, (-0.1, 0, 0)), (10.0, FWD), False, CLEAR, P)[0] == (-0.1, 0, 0)


def test_speed_limited():  # A-SAF-07
    assert decide(10.0, None, (10.0, (1.0, -1.0, 5.0)), False, CLEAR, P)[0] == (0.2, -0.2, 1.0)


def test_obstacle_blocks_only_forward():  # A-OBS-01
    near = (10.0, 0.10)
    result = decide(10.0, None, (10.0, (0.1, 0.05, 0.3)), False, near, P)
    assert result == ((0, 0.05, 0.3), REASON_OBSTACLE)
    assert decide(10.0, None, (10.0, (-0.1, 0, 0)), False, near, P)[1] == REASON_NONE


def test_sensor_lost_stops_auto_only():  # A-SAF-05
    stale = (8.0, 2.0)
    assert decide(10.0, None, (10.0, FWD), False, stale, P) == ((0, 0, 0), REASON_SENSOR_LOST)
    assert decide(10.0, (10.0, FWD), None, False, stale, P) == (FWD, REASON_NONE)


def test_estop_release_does_not_resume():  # 설계 7장: 자동 재개 금지
    both = {'teleop': None, 'nav': (10.0, FWD)}
    held = still_held(10.0, set(), True, both, 0.5)
    assert held == {'teleop', 'nav'}
    held = still_held(10.1, held, False, both, 0.5)  # 해제됐지만 Nav2가 계속 보냄
    assert held == {'nav'}
    assert still_held(10.7, held, False, both, 0.5) == set()  # 명령이 끊기면 풀림


def test_timer_and_ages_use_steady_clock():
    """벽시계가 뒤로 튀어도 정지 반영이 늦지 않게 (12-20 safe_gaps.log: 점프마다 ~2 s 멈춤)."""
    import rclpy
    from rclpy.clock import ClockType

    from raspbot_bringup.safety_monitor import SafetyMonitor
    rclpy.init()
    try:
        node = SafetyMonitor()
        assert [t.clock.clock_type for t in node.timers] == [ClockType.STEADY_TIME]
        assert node.steady.clock_type == ClockType.STEADY_TIME  # now() 이 쓰는 시계
        node.destroy_node()
    finally:
        rclpy.shutdown()


def test_nav_zero_does_not_release():  # C-A9: Nav2 회복 동작의 0 명령은 취소가 아님
    zero = {'teleop': None, 'nav': (10.2, (0, 0, 0))}
    assert still_held(10.2, {'nav'}, False, zero, 0.5) == {'nav'}
    moving = {'teleop': None, 'nav': (10.4, FWD)}  # 0 뒤에 다시 움직이는 명령
    assert still_held(10.4, {'nav'}, False, moving, 0.5) == {'nav'}


def test_teleop_zero_releases():  # 수동은 키를 떼면(0 명령) 풀림
    zero = {'teleop': (10.2, (0, 0, 0)), 'nav': None}
    assert still_held(10.2, {'teleop'}, False, zero, 0.5) == set()
    fwd = {'teleop': (10.2, FWD), 'nav': None}
    assert still_held(10.2, {'teleop'}, False, fwd, 0.5) == {'teleop'}


def test_cancel_done_survives_failed_call():  # 취소 호출이 실패해도 안전 노드가 죽지 않음
    from types import SimpleNamespace
    from rclpy.task import Future
    from raspbot_bringup.safety_monitor import SafetyMonitor
    logs = []
    me = SimpleNamespace(get_logger=lambda: SimpleNamespace(error=logs.append, warn=logs.append))
    f = Future()
    f.set_exception(RuntimeError('service gone'))
    SafetyMonitor.on_cancel_done(me, f)
    g = Future()
    g.cancel()
    SafetyMonitor.on_cancel_done(me, g)
    assert len(logs) == 2 and all('취소 실패' in m for m in logs)
