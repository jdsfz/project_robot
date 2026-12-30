"""The P0 observer cannot substitute its own telemetry for C's readiness."""
import pytest

pytest.importorskip('rclpy')
pytest.importorskip('project_robot_interfaces.msg')
pytest.importorskip('PyQt5')
from p0_trial import dispatch_ready


def test_first_heartbeat_and_ready_are_required():
    info = dict(decision=dict(at_base=True), session='one',
                mission=dict(phase='idle', estop='released', a_ready=False, a_session=''))
    assert not dispatch_ready(info)
    info['mission']['a_session'] = 'one'
    assert not dispatch_ready(info)
    info['mission']['a_ready'] = True
    assert dispatch_ready(info)
    for change in [dict(a_session='old'), dict(estop='active'), dict(estop='unknown'),
                   dict(phase='moving')]:
        assert not dispatch_ready(dict(info, mission={**info['mission'], **change}))
    assert not dispatch_ready(dict(info, decision=dict(at_base=False)))


@pytest.mark.parametrize('reset', ['other 8', 'one 7', 'one 0', 'bad', 'one -1'])
def test_dispatch_heartbeat_window(reset):
    from p0_trial import HeartbeatWindow
    window = HeartbeatWindow()
    assert not window.ready(0)
    for i in range(8):
        window.observe(f'one {i}', i / 5)
    assert window.ready(1.5)
    assert not window.ready(2.1)
    window.observe(reset, 1.6)
    assert not window.ready(1.6)


def test_heartbeat_gap_restarts_window():
    from p0_trial import HeartbeatWindow
    window = HeartbeatWindow()
    window.observe('one 1', 0)
    window.observe('one 10', 2)
    assert not window.ready(2)
    for i in range(1, 8):
        window.observe(f'one {10+i}', 2 + i / 5)
    assert window.ready(3.5)
