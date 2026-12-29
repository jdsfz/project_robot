"""P0-6 idle return and the receipt interlock (C 임의, 다른 파트 미합의): fake A and clock."""
import pytest
from test_onboard_control import approach, onboard


def idle(*, estop=False, moving=False, path=None):
    """A robot away from base with no mission and both opt-ins on."""
    r = onboard(estop)
    if path:                              # a restart needs a database on disk
        r.path = path
        r.restart()
        r.estop = estop
        r.step()
    r.moving = moving
    r.bridge.robot_moving = lambda mono: r.moving
    r.bridge.p0_idle_return = True
    r.bridge.p0_base_xy = (0.0, 0.0)
    return r


def lose(r, reason='internet_lost', steps=3):
    r.block[2] = reason
    for _ in range(steps):
        r.step()


@pytest.mark.parametrize('reason', ['internet_lost', 'cctv_lost'])
def test_returns_once_and_ends_as_unreceived(reason):
    r = idle()
    lose(r, reason)
    assert r.moves() == ['base'] and r.state.point == 'base' and r.state.unreceived
    r.reply('accepted')
    r.reply('success')
    r.reply('stopped')
    assert r.state.phase == 'unreceived'
    lose(r, reason)                       # still away by pose: no second goal
    assert r.moves() == ['base']
    lose(r, '')                           # the link came back, then is lost again
    lose(r, reason)
    assert r.moves() == ['base', 'base']


def test_needs_no_b_frame():
    r = idle()
    r.bridge.frame = None
    r.block[2] = 'cctv_lost'
    r.now += 100_000_000
    r.status('heartbeat')
    r.bridge.on_estop(False, r.now, r.mono)
    r.bridge.tick(r.now, r.mono)
    assert r.moves() == ['base']


def test_off_by_default():
    r = idle()
    r.bridge.p0_idle_return = False
    lose(r)
    assert r.moves() == [] and r.state is None


@pytest.mark.parametrize('change', [
    lambda r: setattr(r, 'xy', (0.1, 0.0)), lambda r: setattr(r, 'xy', None),
    lambda r: setattr(r, 'sensors', None), lambda r: setattr(r, 'moving', None),
    lambda r: setattr(r, 'moving', True), lambda r: setattr(r, 'ready', False),
    lambda r: setattr(r, 'estop', None),
    lambda r: setattr(r.bridge, 'p0_base_xy', None)])
def test_waits_without_opening_a_mission(change):
    r = idle()
    change(r)
    r.now += 10_000_000_000               # an earlier e-stop report is stale by now
    lose(r)
    assert r.moves() == [] and r.state is None


def test_emergency_stop_leaves_the_robot_to_the_operator():
    r = idle(estop=True)
    r.step()
    r.estop = False
    lose(r)
    assert r.moves() == [] and r.state is None


def test_does_not_override_an_operator_cancel():
    r = idle()
    assert r.approve()[0]
    r.reply('accepted')
    r.bridge.cancel(r.now, r.mono)
    r.reply('canceled')
    r.reply('stopped')
    assert r.state.phase == 'cancelled'
    lose(r)
    assert r.moves() == ['handover']


def test_restart_during_the_return_locks_and_sends_nothing_again(tmp_path):
    r = idle(path=str(tmp_path / 'm.db'))
    lose(r)
    r.restart()
    r.bridge.robot_moving = lambda mono: False
    r.bridge.p0_idle_return, r.bridge.p0_base_xy = True, (0.0, 0.0)
    lose(r)
    assert r.moves() == ['base'] and r.state.recovering


def test_open_mission_uses_the_existing_return_path():
    r = approach()
    r.bridge.p0_idle_return, r.bridge.p0_base_xy = True, (0.0, 0.0)
    r.bridge.robot_moving = lambda mono: False
    r.halted()
    r.step()
    assert r.moves() == ['handover', 'base'] and 'idle_return' not in r.state.basis


@pytest.mark.parametrize('answer', [False, None])
def test_receipt_interlock_refuses(answer):
    r = idle()
    r.bridge.p0_receipt_ok = lambda now, mono: answer
    assert r.bridge.receive(r.now, r.mono) == (False, 'refused: p0_receipt_interlock')


def test_receipt_interlock_passes_to_the_usual_checks():
    r = idle()
    r.bridge.p0_receipt_ok = lambda now, mono: True
    assert r.bridge.receive(r.now, r.mono) == (False, 'refused: no_open_mission')
