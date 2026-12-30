"""A battery conversion, C status relay and original D formatter, with no live devices."""
from types import SimpleNamespace

import pytest

pytest.importorskip('rclpy')
from rclpy.serialization import deserialize_message, serialize_message
from project_robot_interfaces.msg import RobotStatus
from sensor_msgs.msg import BatteryState
from robot_mission.a_link import ALink

a = pytest.importorskip('raspbot_bringup.robot_status')
d = pytest.importorskip('robot_console.robot_status')


@pytest.mark.parametrize('source', ['missing', 'expired', 'zero', 'valid'])
def test_battery_contract(source):
    receiver = SimpleNamespace(battery=None)
    if source != 'missing':
        msg = BatteryState(percentage=0. if source == 'zero' else .75,
                           power_supply_status=BatteryState.POWER_SUPPLY_STATUS_CHARGING)
        a.RobotStatusNode.on_battery(receiver, msg)
    now = (receiver.battery or (0,))[0] + (2 if source == 'expired' else 0)
    percent, charging = a.battery_report(receiver.battery, now, 1)
    status = RobotStatus(session='test', battery_percent=percent, charging=charging)
    link = ALink({}, log=lambda *_: None)
    link.on_status(status, 10**9, 10**9)
    received = deserialize_message(serialize_message(status), RobotStatus)
    display = d.status_value(received)['battery']
    expected = {'zero': 0., 'valid': 75.}.get(source)
    assert display['percent'] == expected
    assert display['unknown'] == (expected is None)
    assert display['charging'] == (expected is not None)
    assert link.readiness(10**9)['battery'] == (None if expected is None else expected / 100)
