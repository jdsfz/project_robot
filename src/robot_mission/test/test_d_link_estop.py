"""C 비상 정지 판단(estop)을 D TCP state 전문에 싣는지 (D #75 5601a73이 state.estop을 읽음)."""
import time

import pytest

from robot_mission.d_link import Console, d_state, ESTOP_VALUES, Protocol, Server
from test_d_link import Client
from test_mission_node import Run

BASE = {'stamp_ns': 5 * 10**9, 'mission_id': '', 'phase': 'idle', 'env': 'mock'}


# ---------------------------------------------------------------- d_state only

def test_missing_estop_is_left_out():
    assert 'estop' not in d_state(BASE, sent_ms=1)


@pytest.mark.parametrize('value', ['active', 'released', 'unknown'])
def test_three_values_pass_through(value):
    assert d_state(BASE | {'estop': value}, sent_ms=1)['estop'] == value


@pytest.mark.parametrize('value', [None, True, False, 0, 1, '', 'Released', 'off',
                                   'released ', ['released'], {'v': 'released'}])
def test_invalid_value_is_unknown_never_released(value):
    assert d_state(BASE | {'estop': value}, sent_ms=1)['estop'] == 'unknown'


def test_values_match_bridge_estop_state():
    assert ESTOP_VALUES == ('active', 'released', 'unknown')


@pytest.mark.parametrize('value', ['active', 'released', 'unknown', 'bad'])
def test_other_fields_unchanged(value):
    c = BASE | {'mission_id': 'demo-1', 'phase': 'moving', 'goal': 'demo-1/handover',
                'auto_on': True, 'reason': 'estop'}
    without = d_state(c, sent_ms=1, offset_ms=0)
    with_estop = d_state(c | {'estop': value}, sent_ms=1, offset_ms=0)
    assert with_estop.pop('estop') in ESTOP_VALUES
    assert with_estop == without


# ------------------------------------------------- real bridge over real TCP

class Link:
    """mock-A MissionBridge (Run) -> Console -> Server -> socket Client, like mission_node."""

    def __init__(self):
        self.r = Run()
        self.proto = Protocol(env='mock', run_id='t')
        self.server = Server('127.0.0.1', 0, encode=self.proto.encode, error=self.proto.error)
        self.console = Console(
            self.r.bridge, self.proto, self.server.send,
            snapshot=lambda now, mono: self.r.bridge.mission_state(now, mono) | {
                'env': 'mock', 'stop_source': 'mock_a'},
            goal_pose=lambda point: (0.0, 2.8, 1.571, 'map'))
        self.client = Client(self.server.address)
        self.states = []

    def pump(self, seconds=0.3):
        """Handle server events (connect sends hello, state, holds), then one Console step."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.console.drain(self.server.inbox, self.r.now, self.r.mono,
                               live=self.server.live)
            time.sleep(0.01)
        self.console.step(self.r.now, self.r.mono)   # state goes out on a change

    def last_state(self):
        msgs = []
        while True:
            try:
                msgs.append(self.client.read(0.5))
            except (TimeoutError, OSError):
                break
        states = [m for m in msgs if m.get('type') == 'state']
        self.states += states
        assert states, [m.get('type') for m in msgs]
        return states[-1]

    def close(self):
        self.client.close()
        self.server.close()
        self.r.bridge.close()


@pytest.fixture
def link():
    k = Link()
    yield k
    k.close()


def test_tcp_state_carries_unknown_active_released_unknown(link):
    r = link.r
    link.pump()
    first = link.last_state()
    assert first['type'] == 'state' and first['estop'] == 'unknown'   # no A report yet

    r.bridge.on_estop(True, r.now, r.mono)
    link.pump()
    assert link.last_state()['estop'] == 'active'

    r.now += 100_000_000
    r.bridge.on_estop(False, r.now, r.mono)
    link.pump()
    assert link.last_state()['estop'] == 'released'

    r.now += 2 * 10**9                       # report older than heartbeat freshness (0.5 s)
    link.pump()
    assert link.last_state()['estop'] == 'unknown'

    # a non-bool report is ignored by the bridge: it stays unknown, never released
    r.bridge.on_estop('false', r.now, r.mono)
    link.pump()
    assert r.bridge.mission_state(r.now, r.mono)['estop'] == 'unknown'
    assert [s['estop'] for s in link.states] == ['unknown', 'active', 'released', 'unknown']


def test_tcp_state_omits_estop_when_bridge_gives_none(link, monkeypatch):
    real = link.r.bridge.mission_state

    def no_estop(now, mono):
        data = real(now, mono)
        data.pop('estop', None)               # e.g. the storage failure snapshot
        return data
    monkeypatch.setattr(link.r.bridge, 'mission_state', no_estop)
    link.pump()
    state = link.last_state()
    assert 'estop' not in state and state['state'] == 'IDLE'
