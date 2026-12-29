"""p0_link 의 순수 시험. ROS·Gazebo·네트워크를 쓰지 않는다. 시각은 시험이 준다."""

from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))

import p0_link as p0  # noqa: E402,I100

GO, ZERO = (0.1, 0.0, 0.0), (0.0, 0.0, 0.0)
NAN = float('nan')


def cut(now=10.0):
    """움직이던 중에 끊긴 선."""
    link = p0.Link(0.0)
    assert link.nav(GO, now - 0.05)
    assert link.set_up(False, now) is True      # 바로 0 하나
    return link


def test_starts_connected_and_passes_commands():
    link = p0.Link(0.0)
    assert link.up and link.armed
    assert link.nav(GO, 0.0) and link.nav(ZERO, 0.1) and not link.take_zero()


def test_a_cut_blocks_at_once_and_the_zeros_end():
    link = cut()
    assert not link.up and not link.armed
    assert not link.nav(GO, 10.01) and not link.nav(ZERO, 10.02)
    # 첫 0 을 포함해 ZERO_BURST 번. 계속 내면 safety_monitor 의 비상 정지 해제가 막힌다
    assert [link.take_zero() for _ in range(5)] == [True] * (p0.ZERO_BURST - 1) + [False] * (
        6 - p0.ZERO_BURST)


def test_reconnecting_alone_never_passes_a_command():
    link = cut()
    assert link.set_up(True, 11.0) is False
    for i in range(100):
        assert not link.nav(GO, 11.0 + i)
    assert link.up and not link.armed


def test_rearm_after_reconnect_and_a_quiet_nav():
    link = cut()
    link.set_up(True, 11.0)
    assert link.rearm(True, 11.0 + p0.HOLD_SEC) == '' and link.armed
    assert link.nav(GO, 12.0) and not link.take_zero()


def test_rearm_is_refused_and_never_kept_for_later():
    link = cut()
    assert link.rearm(True, 10.9) == 'link_down'
    link.set_up(True, 11.0)
    assert link.rearm(True, 11.1) == 'link_just_up'
    assert link.rearm(False, 13.0) == 'not_true'
    assert not link.nav(GO, 13.0)
    assert link.rearm(True, 13.1) == 'nav_moving'
    assert not link.nav(ZERO, 13.2) and not link.nav(ZERO, 20.0) and not link.armed
    assert link.rearm(True, 20.0) == '' and link.rearm(True, 20.1) == 'already_armed'


def test_nav_sending_zero_counts_as_stopped_but_nan_does_not():
    link = cut()
    link.set_up(True, 11.0)
    link.nav((0.0, NAN, 0.0), 12.0)
    assert link.rearm(True, 12.1) == 'nav_moving'
    link.nav(ZERO, 12.6)
    assert link.rearm(True, 12.6) == ''


@pytest.mark.parametrize('bad', [NAN, float('inf')])
def test_a_non_finite_command_is_never_passed(bad):
    assert not p0.Link(0.0).nav((bad, 0.0, 0.0), 1.0)


def test_repeated_values_change_nothing():
    link = p0.Link(0.0)
    assert link.set_up(True, 5.0) is False and link.armed
    link = cut()
    while link.take_zero():
        pass
    assert link.set_up(False, 10.5) is False and not link.take_zero()
    link.set_up(True, 11.0)
    link.set_up(True, 11.4)                     # 이어진 시각은 처음 것이다
    assert link.rearm(True, 11.0 + p0.HOLD_SEC) == ''


def test_a_second_cut_needs_a_second_rearm():
    link = cut()
    link.set_up(True, 11.0)
    assert link.rearm(True, 12.0) == ''
    assert link.set_up(False, 13.0) is True
    link.set_up(True, 14.0)
    assert not link.armed and not link.nav(GO, 14.1)


def test_a_flicker_restarts_the_hold():
    link = cut()
    link.set_up(True, 11.0)
    link.set_up(False, 11.3)
    link.set_up(True, 11.4)
    assert link.rearm(True, 11.6) == 'link_just_up'


def test_directional_flags_start_connected():
    link = p0.Link(0.0)
    assert link.cmd_up and link.sensor_up and link.sensors()
    assert set(p0.FLAGS) == {'up', 'cmd_up', 'sensor_up'}
    assert {topic for topic, _, _ in p0.FLAGS.values()} == {
        '/p0/link_up', '/p0/cmd_up', '/p0/sensor_up'}
    with pytest.raises(ValueError):
        link.set('armed', False, 1.0)           # 값 이름이 아니면 받지 않는다


@pytest.mark.parametrize('name', ['cmd_up', 'sensor_up'])
def test_one_way_loss_disarms_at_once_and_zeros_end(name):
    link = p0.Link(0.0)
    assert link.nav(GO, 9.95)
    assert link.set(name, False, 10.0) is True          # 바로 0 하나
    assert link.up and not link.armed and not link.nav(GO, 10.01)
    assert [link.take_zero() for _ in range(5)] == [True] * (p0.ZERO_BURST - 1) + [False] * (
        6 - p0.ZERO_BURST)
    assert link.set(name, False, 10.5) is False and not link.take_zero()    # 되풀이는 무시


def test_command_loss_still_forwards_sensors_but_no_command():
    link = p0.Link(0.0)
    link.set('cmd_up', False, 10.0)
    assert link.sensors()                               # odom·초음파는 계속 간다
    assert not link.nav(ZERO, 10.1) and not link.nav(GO, 10.2)   # 0 도 넘기지 않는다
    assert link.rearm(True, 20.0) == 'cmd_down'


def test_sensor_loss_blocks_sensors_and_passes_only_zero_commands():
    link = p0.Link(0.0)
    link.set('sensor_up', False, 10.0)
    assert not link.sensors()
    assert link.nav(ZERO, 10.1) and link.nav((0.0, -0.0, 0.0), 10.2)
    assert not link.nav(GO, 10.3) and not link.nav((0.0, 0.0, 1e-3), 10.4)
    assert not link.nav((NAN, 0.0, 0.0), 10.5) and not link.nav((float('inf'), 0.0, 0.0), 10.6)
    assert not link.armed and link.rearm(True, 20.0) == 'sensor_down'


def test_sensor_loss_passes_no_zero_once_another_direction_is_down():
    link = p0.Link(0.0)
    link.set('sensor_up', False, 10.0)
    link.set('cmd_up', False, 10.1)
    assert not link.nav(ZERO, 10.2) and not link.sensors()
    link.set('cmd_up', True, 10.3)
    assert link.nav(ZERO, 10.4)                         # 다시 센서 방향만 끊긴 상태
    link.set_up(False, 10.5)
    assert not link.nav(ZERO, 10.6) and link.rearm(True, 20.0) == 'link_down'


@pytest.mark.parametrize('name', ['cmd_up', 'sensor_up'])
def test_one_way_restore_alone_never_passes_and_needs_rearm(name):
    link = p0.Link(0.0)
    link.set(name, False, 10.0)
    assert link.set(name, True, 11.0) is False
    assert link.sensors() and not link.armed
    for i in range(50):
        # 예전처럼 0 도 막는다
        assert not link.nav(GO, 11.0 + i) and not link.nav(ZERO, 11.2 + i)
    assert link.rearm(True, 60.2) == 'nav_moving'       # 마지막 0 이 아닌 명령은 60.0
    assert link.rearm(True, 60.0 + p0.HOLD_SEC) == '' and link.nav(GO, 63.0)


def test_rearm_needs_every_direction_and_the_hold_runs_from_the_last_restore():
    link = cut()
    link.set('cmd_up', False, 10.1)
    link.set('sensor_up', False, 10.2)
    link.set_up(True, 11.0)
    assert link.rearm(True, 12.0) == 'cmd_down'
    link.set('cmd_up', True, 12.0)
    assert link.rearm(True, 13.0) == 'sensor_down'
    link.set('sensor_up', True, 13.0)
    assert link.rearm(True, 13.0 + p0.HOLD_SEC - 0.01) == 'link_just_up'
    assert link.rearm(True, 13.0 + p0.HOLD_SEC) == '' and link.armed


def test_a_second_direction_dropping_while_disarmed_sends_zeros_again():
    link = p0.Link(0.0)
    assert link.set('sensor_up', False, 10.0) is True
    while link.take_zero():
        pass
    assert link.set('cmd_up', False, 11.0) is True      # 안전 쪽: 다시 0
    assert link.set_up(False, 12.0) is True


def test_link_up_alone_behaves_as_before_with_the_new_flags_untouched():
    link = cut()
    assert link.cmd_up and link.sensor_up and not link.sensors()
    assert not link.nav(ZERO, 10.1)                     # 양방향 단절: 0 도 넘기지 않는다
    link.set_up(True, 11.0)
    assert link.sensors() and not link.nav(ZERO, 11.1)
    assert link.rearm(True, 11.0 + p0.HOLD_SEC) == ''


def test_clock_must_move_forward_and_stay():
    clock = p0.ClockWatch()
    assert clock.lost(0.0) and not clock.running
    clock.on_clock(5, 1.0)
    clock.on_clock(5, 1.1)
    assert not clock.running                    # 멈춘 시계는 시뮬레이션이 도는 것이 아니다
    clock.on_clock(6, 1.2)
    assert clock.running and not clock.lost(1.2 + p0.CLOCK_LOST_SEC)
    assert clock.lost(1.3 + p0.CLOCK_LOST_SEC)


def test_real_driver_or_a_bypassing_publisher_is_a_problem():
    assert p0.graph_problem(['p0_link', 'safety_monitor'], 1) == ''
    assert 'raspbot_driver' in p0.graph_problem(['raspbot_driver'], 1)
    assert p0.CMD in p0.graph_problem([], 2)


@pytest.mark.parametrize('env', [
    {}, {'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SUBNET'},
    {'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST', 'ROS_STATIC_PEERS': '192.0.2.1'}])
def test_main_refuses_a_graph_open_to_other_machines(monkeypatch, capsys, env):
    for name in ('ROS_AUTOMATIC_DISCOVERY_RANGE', 'ROS_STATIC_PEERS'):
        monkeypatch.delenv(name, raising=False)
    for name, value in env.items():
        monkeypatch.setenv(name, value)
    monkeypatch.setitem(sys.modules, 'rclpy', None)     # ROS 를 부르면 ImportError 로 실패한다
    assert p0.main() == 2 and 'LOCALHOST' in capsys.readouterr().err


def test_remaps_match_nav_launch():
    """Nav2 의 마지막 출력은 velocity_smoother 의 cmd_vel_smoothed 다. cmd_vel 을 바꾸면 안 된다."""
    root = Path(__file__).resolve().parents[2]
    text = (root / 'src/raspbot_bringup/launch/nav.launch.py').read_text(encoding='utf-8')
    assert "('cmd_vel_smoothed', 'cmd_vel')" in text
    assert dict(p0.NAV_REMAPS) == {'cmd_vel_smoothed': p0.NAV_CMD, 'odom': p0.SENSORS['/odom'],
                                   '/ultrasonic': p0.SENSORS['/ultrasonic']}
