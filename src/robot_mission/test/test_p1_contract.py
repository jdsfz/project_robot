"""P1 C→D additive diagnostics. Pass encoded bytes to D without opening sockets."""
from pathlib import Path
from types import SimpleNamespace

import pytest

from robot_mission import d_link
from robot_mission.mission_bridge import MissionBridge


@pytest.fixture
def bridge():
    instance = MissionBridge(':memory:', publish=lambda msg: pytest.fail('unexpected command'),
                             log=lambda *args: None, command_ready=lambda: True)
    yield instance
    instance.close()


def receive(monkeypatch, data):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[2] / 'robot_console'))
    from robot_console.mission_tcp import TcpMissionLink
    protocol = d_link.Protocol(env='gazebo', run_id='p1')
    raw = protocol.encode(protocol.state(d_link.d_state(data)))
    link = TcpMissionLink('127.0.0.1', 0)
    link._handle(raw.rstrip(b'\n'), 0)
    assert link.snapshot()
    return link.snapshot()


@pytest.mark.parametrize('hold,block,lost,display', [
    ('onboard_api_wait', '', '', []),
    ('', 'battery_unknown', '', ['battery_unknown']),
    ('', 'battery_charging', 'internet_lost', ['internet_lost', 'battery_charging']),
    ('', 'battery_return_only', 'battery_return_only', ['battery_return_only']),
    ('', '', 'cctv_lost', ['cctv_lost']),
    ('', '', '', []),
])
def test_idle_reasons_before_approval(monkeypatch, bridge, hold, block, lost, display):
    bridge.onboard = lambda mono: (hold, block, lost)
    snapshot = bridge.mission_state(1, 1)
    assert not snapshot['auto_on']
    remote = receive(monkeypatch, snapshot)
    assert remote['state'] == 'IDLE'
    assert remote['hold_reason'] == (display or [''])[0]
    assert remote['hold_reasons'] == display
    assert remote['onboard_reasons'] == display + ([hold] if hold else [])
    assert remote['onboard_hold'] == hold
    assert remote['onboard_block'] == block
    assert remote['onboard_return'] == lost
    assert remote['reason'] == '' and remote['auto_hold_reasons'] == []


def test_opinion_is_not_a_command(monkeypatch, bridge):
    pytest.importorskip('rclpy')
    from robot_mission.mission_node import MissionNode
    event = dict(mission_id='prev', phase='moving', action='proceed', api='proceed',
                 local='unavailable', internet_ok=True, cctv_ok=True)
    node = SimpleNamespace(bridge=bridge, env='gazebo', link=object(), d_link_status=lambda: None,
                           onboard=SimpleNamespace(event=dict(event, reason='private')),
                           p1_battery=SimpleNamespace(sample=lambda mono: ('charging', 0.9, True)))
    bridge.onboard = lambda mono: ('', 'battery_charging', '')
    data = MissionNode._state_data(node, 1, 1)
    remote = receive(monkeypatch, data)
    assert remote['onboard_decision'] == event
    assert remote['battery_mode'] == 'charging'
    assert remote['hold_reason'] == 'battery_charging' and remote['goal'] is None
    bridge.onboard = lambda mono: ('', '', 'onboard_stale')
    stale = MissionNode._state_data(node, 2, 2)
    assert d_link.change_key(data) != d_link.change_key(stale)
    assert receive(monkeypatch, stale)['onboard_decision'] is None


def test_legacy_snapshot_omits_optional_fields(monkeypatch):
    remote = receive(monkeypatch, dict(phase='idle'))
    assert not remote['hold_reason'] and not remote['hold_reasons']
    assert 'onboard_decision' not in remote and 'battery_mode' not in remote
