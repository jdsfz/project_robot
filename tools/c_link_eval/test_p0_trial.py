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
