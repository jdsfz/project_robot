from raspbot_bringup.safety_monitor import (
    decide, REASON_CMD_TIMEOUT, REASON_ESTOP, REASON_NONE, REASON_OBSTACLE, REASON_SENSOR_LOST)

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
