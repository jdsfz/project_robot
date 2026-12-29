"""Battery gates on a real MissionBridge with simulated status and clock."""
import json
from types import SimpleNamespace as NS

import pytest
from test_onboard_control import onboard

from robot_mission.p1_battery_gazebo import BatteryAdapter, BUDGET, TTL
from robot_mission.p1_battery_policy import operating_mode


class Sim(BatteryAdapter):
    def connect(self, node):
        pass

    def publish(self, data):
        self.state = data


@pytest.fixture
def rig():
    r = onboard()
    link = NS(readiness=lambda mono: dict(battery=0.9, charging=False))
    node = NS(env='gazebo', p0=True, bridge=r.bridge, link=link, now=lambda: r.now,
              dock_state=lambda mono: [dict(arrival='arrived', charging='unconfirmed')],
              log=lambda *args: None)
    sim = Sim(node)
    sim.observe(r.bridge.frame)
    yield r, sim
    r.bridge.close()


@pytest.mark.parametrize('level,mode', [
    (0.43, 'ready'), (0.429, 'return_only'), (0.17, 'return_only'),
    (0.169, 'insufficient_return'), (None, 'unknown'), (True, 'unknown'),
    (float('nan'), 'unknown'), (1.1, 'unknown')])
def test_thresholds(level, mode):
    assert operating_mode(level, False, **BUDGET) == mode


@pytest.mark.parametrize('body,mode', [
    ('{"level":null}', 'unknown'), ('{"level":0.22}', 'return_only'),
    ('{"level":0.04}', 'insufficient_return'), ('{"charging":true}', 'charging')])
def test_dispatch_hold(rig, body, mode):
    r, sim = rig
    sim.inject(NS(data=body))
    assert sim.state['mode'] == mode
    assert sim.state['dock']['arrival'] == 'arrived'
    assert not r.approve()[0] and not r.moves()
    sim.inject(NS(data='{}'))
    assert r.approve()[0]


@pytest.mark.parametrize('restore', [True, False])
def test_approach_drop_cancels_before_one_return(rig, restore):
    r, sim = rig
    assert r.approve()[0]
    r.reply('accepted')
    sim.inject(NS(data='{"level":0.22}'))
    r.step()
    assert r.kinds() == ['move', 'cancel']
    if restore:
        sim.inject(NS(data='{}'))
    r.reply('canceled')
    assert r.moves() == ['handover']
    r.reply('stopped')
    r.step()
    assert r.moves() == ['handover', 'base']
    r.reply('accepted')
    r.step()
    assert r.kinds() == ['move', 'cancel', 'move']


@pytest.mark.parametrize('body', ['{"level":null}', '{"level":0.04}', '{"charging":true}'])
def test_insufficient_charge_does_not_send_return(rig, body):
    r, sim = rig
    assert r.approve()[0]
    r.reply('accepted')
    sim.inject(NS(data=body))
    assert r.kinds() == ['move', 'cancel']
    r.reply('canceled')
    r.reply('stopped')
    r.block[2] = 'internet_lost'
    r.step()
    assert r.moves() == ['handover']


def test_fifo_cancel_and_expiry(rig):
    r, sim = rig
    first = sim.queue.waiting[0]
    for _ in range(2):
        r.step(tracks=(2,))
        sim.observe(r.bridge.frame)
    assert len(sim.queue.waiting) == 2
    assert not r.approve()[0]
    sim.cancel_alert(NS(data=json.dumps(first)))
    assert r.approve()[0]
    r.reply('accepted')
    r.step(tracks=(1, 3))
    sim.observe(r.bridge.frame)
    assert sim.queue.active[-1] == 2
    assert [t[-1] for t in sim.queue.waiting] == [3]
    assert not r.approve()[0]
    sim.sync(r.now + TTL)
    assert not sim.queue.waiting and sim.queue.dropped[-1][1] == 'expired'


def test_no_real_injection():
    with pytest.raises(ValueError):
        Sim(NS(env='real', p0=True))


def test_critical_drop_while_returning_is_cancelled(rig):
    r, sim = rig
    assert r.approve()[0]
    r.reply('accepted')
    r.halted()
    r.step()
    r.reply('accepted')
    assert r.moves() == ['handover', 'base']
    sim.inject(NS(data='{"level":0.03}'))
    assert r.kinds() == ['move', 'cancel', 'move', 'cancel']
    r.reply('canceled')
    r.reply('stopped')
    r.step()
    assert r.moves() == ['handover', 'base']


def test_charging_cannot_mask_link_loss_as_ready(rig):
    r, sim = rig
    r.ready = False
    sim.inject(NS(data='{"level":1,"charging":false}'))
    assert not r.approve()[0]
    assert not r.moves()


@pytest.mark.parametrize('bad', ['true', '{}{}', '{"charging":0}', '{"level":true}',
                                 '{"level":NaN}', '{"level":2}', '{"extra":1}'])
def test_invalid_data_never_releases_a_hold(rig, bad):
    r, sim = rig
    sim.inject(NS(data='{"level":null}'))
    sim.inject(NS(data=bad))
    assert sim.sim == {'level': None} and not r.approve()[0]
