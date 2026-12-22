"""
confirm_load over the D link and C's test topic (C proposal, not agreed with D).

The locker stop is a user decision (12-21); the request, state names and fields here are
a pilot for mock and Gazebo. With the option off every message must stay as it was.
"""

import json

import pytest
from robot_mission import d_link
from robot_mission.d_link import Console, d_state, Protocol
from robot_mission.mission_bridge import MissionBridge, SimConfig
from test_mission_node import Run

LIMIT = 120 * 10**9


def raw(rid, mission_id, kind='confirm_load', operator='D-op1', **extra):
    return json.dumps({'v': 1, 'type': 'request', 'sent_ms': 1, 'request_id': rid,
                       'kind': kind, 'mission_id': mission_id, 'operator': operator}
                      | extra).encode()


class LockerRun(Run):
    def make(self, once):
        return MissionBridge(
            self.path, publish=self.sent.append,
            log=lambda level, text: self.logs.append(text),
            command_ready=lambda: self.ready, demo_approve_once=once,
            config=SimConfig(locker_enabled=True, loaded=False))


class Link:
    """A Console with the locker option on, over a real bridge and database."""

    def __init__(self, path):
        self.r, self.out = LockerRun(path), []
        self.connect()

    def connect(self):
        self.console = Console(
            self.r.bridge, Protocol(env='mock', run_id='t', locker=True),
            lambda cid, msg: self.out.append(msg),
            snapshot=lambda now, mono: self.r.bridge.mission_state(now, mono) | {
                'env': 'mock', 'stop_source': 'mock_a'},
            goal_pose=lambda point: (1.8, -3.25, -1.57, 'map') if point == 'locker' else None)
        self.console.on_event(('connected', 1), self.r.now, self.r.mono)

    def restart(self):
        self.r.restart()
        self.connect()

    def send(self, line):
        start = len(self.out)
        self.console.on_event(('line', 1, line), self.r.now, self.r.mono)
        return self.out[start:]

    def local(self, line):
        return self.console.on_local(line, self.r.now, self.r.mono)

    def step(self, type_):
        start = len(self.out)
        self.console.step(self.r.now, self.r.mono)
        return [m for m in self.out[start:] if m['type'] == type_]

    def moves(self):
        return [c['point'] for c in self.r.sent if c['kind'] == 'move']

    @property
    def mid(self):
        return self.r.state.mid


@pytest.fixture
def link(tmp_path):
    g = Link(str(tmp_path / 'm.db'))
    yield g
    g.r.bridge.close()


@pytest.fixture
def loading(link):
    r = link.r
    r.step()
    assert link.send(raw('a1', '', 'approve'))[0]['accepted'], link.out[-1]
    r.reply('accepted')
    assert link.step('state')[-1]['state'] == 'NAVIGATING'
    r.reply('success')
    r.reply('stopped')
    assert r.state.phase == 'loading'
    return link


# ---------------------------------------------------------------- the option is off
def test_off_the_kind_is_unknown_and_the_state_has_no_new_field():
    message, error = Protocol(env='mock', run_id='t').parse(raw('r1', 'demo-1'))
    assert message is None and error['code'] == d_link.UNKNOWN_KIND
    assert not [k for k in d_state({'phase': 'idle'}) if 'load' in k or 'locker' in k]
    assert d_link.CONFIRM_LOAD not in d_link.KINDS + d_link.NOT_IMPLEMENTED


# ---------------------------------------------------------------- validation
@pytest.mark.parametrize('mission_id', ['', None])
def test_mission_id_is_required(link, mission_id):
    [error] = link.send(raw('r1', mission_id))
    assert (error['type'], error['code'], error['request_id']) == (
        'error', 'missing_field', 'r1')


def test_state_shows_the_wait(loading):
    state = loading.step('state')[-1]
    assert (state['state'], state['phase'], state['point']) == (
        'WAITING_FOR_LOAD', 'loading', 'locker')
    assert state['locker_enabled'] is True and state['loaded'] is False
    assert state['load_started_ms'] > 0 and state['load_timeout_ms'] == 120_000


# ---------------------------------------------------------------- confirming
def test_confirm_sends_the_handover_goal_once_and_reports_a(loading):
    line = raw('r1', loading.mid)
    [reply] = loading.send(line)
    assert reply['accepted'] and reply['a_expected'] and reply['mission_id'] == loading.mid
    assert loading.moves() == ['locker', 'handover']
    assert loading.send(line) == [reply]                    # resend: same answer
    assert loading.moves() == ['locker', 'handover']
    loading.r.reply('accepted')
    [result] = loading.step('a_result')
    assert result['request_id'] == 'r1' and result['ok']
    state = loading.out[-1] if loading.out[-1]['type'] == 'state' else [
        m for m in loading.out if m['type'] == 'state'][-1]
    assert state['loaded'] is True and state['state'] == 'NAVIGATING'


def test_one_request_id_is_one_request_over_both_ways(loading):
    line = raw('r1', loading.mid)
    [reply] = loading.local(line)
    assert reply['accepted'] and not reply['a_expected']
    assert loading.send(line) == [reply] and loading.local(line) == [reply]
    assert loading.local(raw('r1', 'demo-other'))[0]['code'] == 'request_id_reused'
    [again] = loading.local(raw('r2', loading.mid))
    assert not again['accepted']
    assert loading.moves() == ['locker', 'handover']
    loading.r.reply('accepted')
    assert loading.step('a_result') == []                   # D never asked for it


def test_resend_after_a_restart_does_not_confirm_again(loading):
    line, mid = raw('r1', loading.mid), loading.mid
    [reply] = loading.local(line)
    assert reply['accepted']
    loading.restart()
    moves = len(loading.moves())
    [again] = loading.local(line)
    assert again['accepted'] and again['mission_id'] == mid
    assert len(loading.moves()) == moves


@pytest.mark.parametrize('operator', ['', '  ', '\u3000'])
def test_confirmation_needs_an_operator(loading, operator):
    [reply] = loading.send(raw('r1', loading.mid, operator=operator))
    assert not reply['accepted'] and loading.r.state.phase == 'loading'
    assert loading.moves() == ['locker']


def test_another_mission_is_never_confirmed(loading):
    [reply] = loading.send(raw('r1', 'demo-other'))
    assert reply['reasons'] == ['mission_mismatch'] and loading.r.state.loaded is False


def test_too_early_is_refused(link):
    link.r.step()
    assert link.send(raw('a1', '', 'approve'))[0]['accepted']
    link.r.reply('accepted')
    [reply] = link.send(raw('r1', link.mid))
    assert not reply['accepted'] and link.r.state.loaded is False
    assert link.moves() == ['locker']


def test_at_the_limit_it_is_refused(loading):
    r = loading.r
    r.now = r.state.load_started_ns + LIMIT
    [reply] = loading.send(raw('r1', loading.mid))
    assert not reply['accepted'] and r.state.loaded is False
    assert 'handover' not in loading.moves()


# ---------------------------------------------------------------- the test topic
def test_topic_takes_nothing_but_confirm_load(link):
    link.r.step()
    for kind in ('approve', 'cancel', 'auto_on', 'pickup'):
        [error] = link.local(raw('x-' + kind, '', kind))
        assert error['code'] == 'unknown_kind', kind
    assert link.local(b'{')[0]['code'] == 'bad_frame'
    assert link.local(b'{"v":1,"type":"ping"}') == []
    assert link.r.sent == []


def test_topic_is_refused_while_shutting_down(loading):
    loading.console.shutting_down = True
    assert loading.local(raw('r1', loading.mid))[0]['reasons'] == ['shutting_down']
    assert loading.moves() == ['locker']


# ---------------------------------------------------------------- naming the worker again
def again(rid, mission_id, **args):
    return raw(rid, mission_id, 'reconfirm_target', args=args)


def test_reconfirm_is_unknown_over_tcp_and_while_off(loading):
    line = again('r1', loading.mid, track_id=2)
    assert loading.send(line)[0]['code'] == 'unknown_kind'
    off = Protocol(env='mock', run_id='t')
    assert off.parse(line, local=True)[1]['code'] == 'unknown_kind'


@pytest.mark.parametrize('args', [
    {}, {'track_id': None}, {'track_id': '2'}, {'track_id': True}, {'track_id': 2.0},
    {'track_id': -1}, {'track_id': 2, 'trak': 3}])
def test_reconfirm_needs_an_explicit_track_id(loading, args):
    [error] = loading.local(again('r1', loading.mid, **args))
    assert error['type'] == 'error' and error['code'] == 'missing_field'


def test_reconfirm_hands_over_what_the_operator_named_once(loading, monkeypatch):
    calls = []
    monkeypatch.setattr(loading.r.bridge, 'reconfirm_target',
                        lambda *a: calls.append(a) or (True, 'ok'), raising=False)
    line, r = again('r1', loading.mid, track_id=7), loading.r
    [reply] = loading.local(line)
    assert reply['accepted'] and not reply['a_expected'] and loading.local(line) == [reply]
    assert calls == [('r1', 'D-op1', loading.mid, 7, r.now, r.mono)]
    [error] = loading.local(again('r1', loading.mid, track_id=8))
    assert error['code'] == 'request_id_reused' and len(calls) == 1
    assert loading.local(again('r2', 'demo-other', track_id=7))[0]['reasons'] == [
        'mission_mismatch']


def test_the_audit_tells_the_topic_from_tcp(loading):
    loading.send(raw('t1', 'demo-other'))
    loading.local(raw('l1', 'demo-other'))
    loading.local(raw('l2', loading.mid))
    rows = loading.r.bridge.controller.db.execute('SELECT request,data FROM d_requests')
    notes = {rid: json.loads(data)['note'] for rid, data in rows}
    assert notes['a1'] == notes['t1'] == d_link.TCP_NOTE
    assert notes['l1'] == notes['l2'] == d_link.LOCAL_NOTE != d_link.TCP_NOTE
