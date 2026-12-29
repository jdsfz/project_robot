"""D console TCP link (C proposal, not agreed with D, C-D1.6): protocol, bridge glue, sockets."""

from contextlib import contextmanager
import json
import socket
import sqlite3
import time

import pytest

from robot_mission import d_link
from robot_mission.d_link import Console, d_state, Protocol, public_state, reasons_of, Server
from test_mission_node import _a_restarted, _receipt, Run

MS = 1_000_000


def line(**fields):
    return json.dumps({'v': 1, 'type': 'request', 'sent_ms': 1} | fields).encode()


def request(rid, kind, mission_id='', **extra):
    return line(request_id=rid, kind=kind, mission_id=mission_id, operator='D-op1',
                robot_id=None, args={}, **extra)


@pytest.fixture
def proto():
    return Protocol(env='mock', run_id='run1', clock_ms=lambda: 1000)


# ------------------------------------------------------------------ Protocol, pure

def test_parse_accepts_request_and_ping(proto):
    msg, err = proto.parse(request('D-1-1', 'approve'))
    assert err is None and msg['kind'] == 'approve'
    msg, err = proto.parse(b'{"v":1,"type":"ping","sent_ms":5}')
    assert err is None and msg['type'] == 'ping'


@pytest.mark.parametrize('raw, code', [
    (b'x' * (d_link.MAX_LINE + 1), d_link.BAD_FRAME),
    (b'not json', d_link.BAD_FRAME),
    (b'\xff\xfe', d_link.BAD_FRAME),
    (b'[1,2]', d_link.BAD_FRAME),
    (b'{"type":"request"}', d_link.MISSING_FIELD),
    (b'{"v":1}', d_link.MISSING_FIELD),
    (b'{"v":2,"type":"ping"}', d_link.VERSION),
    (b'{"v":true,"type":"ping"}', d_link.VERSION),
    (b'{"v":1,"type":"state"}', d_link.UNKNOWN_TYPE),
    (b'{"v":1,"type":"request","kind":"approve"}', d_link.MISSING_FIELD),
    (b'{"v":1,"type":"request","request_id":"r","kind":"fly"}', d_link.UNKNOWN_KIND),
    (b'{"v":1,"type":"request","request_id":"r","kind":"cancel","mission_id":3}',
     d_link.MISSING_FIELD),
    (b'{"v":1,"type":"request","request_id":"r","kind":"cancel","args":[]}',
     d_link.MISSING_FIELD),
    (b'{"v":1,"type":"request","request_id":"r","kind":"cancel","args":{"x":1}}',
     d_link.MISSING_FIELD),
    (b'{"v":1,"type":"request","request_id":"r","kind":"close_on_site","args":{}}',
     d_link.MISSING_FIELD),
    (b'{"v":1,"type":"request","request_id":"r","kind":"close_on_site"}',
     d_link.MISSING_FIELD),
    (line(request_id='r' * 129, kind='cancel'), d_link.MISSING_FIELD),
    (line(request_id='r', kind='cancel', operator='o' * 129), d_link.MISSING_FIELD),
    (line(request_id='r', kind='cancel', mission_id='m' * 129), d_link.MISSING_FIELD),
    (line(request_id='r', kind='cancel', args={'reason': 'x' * 513}), d_link.MISSING_FIELD),
    (line(request_id='r', kind='cancel', args={'reason': 3}), d_link.MISSING_FIELD),
])
def test_parse_errors_have_their_own_code(proto, raw, code):
    msg, err = proto.parse(raw)
    assert msg is None and err['type'] == 'error' and err['code'] == code
    assert err['v'] == 1 and err['sent_ms'] == 1000


def test_limits_are_inclusive_and_args_may_be_absent(proto):
    msg, err = proto.parse(line(request_id='r' * 128, kind='cancel', operator='o' * 128,
                                mission_id='m' * 128, args={'reason': 'x' * 512}))
    assert err is None
    msg, err = proto.parse(b'{"v":1,"type":"request","request_id":"r","kind":"cancel"}')
    assert err is None and msg.get('args') is None
    _, err = proto.parse(line(request_id='r' * 500, kind='fly'))
    assert 'request_id' not in err            # an oversize ID is not echoed back


def test_error_names_the_request_when_it_can(proto):
    _, err = proto.parse(b'{"v":1,"type":"request","request_id":"r9","kind":"fly"}')
    assert err['request_id'] == 'r9'


def test_resend_returns_first_answers_and_reuse_is_an_error(proto):
    msg, _ = proto.parse(request('r1', 'cancel', 'm1'))
    assert proto.seen(msg) is None
    first = proto.reply(msg, True, [], 'm1', 'requested')
    a = proto.a_result('r1', True, 'cancel_accepted', 'm1/handover')
    assert proto.seen(msg) == [first, a]
    assert proto.a_result('r1', False, 'again') is None     # one a_result per request
    other, _ = proto.parse(request('r1', 'pickup', 'm1'))
    [err] = proto.seen(other)
    assert err['code'] == d_link.REQUEST_ID_REUSED and err['request_id'] == 'r1'


def test_request_table_is_bounded():
    p = Protocol(env='mock', run_id='x', keep=3)
    for i in range(5):
        msg, _ = p.parse(request(f'r{i}', 'cancel'))
        p.reply(msg, False, ['no_open_mission'], '')
    assert list(p.requests) == ['r2', 'r3', 'r4']


def test_reply_shape(proto):
    msg, _ = proto.parse(request('r1', 'approve'))
    out = proto.reply(msg, False, ['battery_unknown', 'robot_state_stale'], '')
    assert out['reason'] == 'battery_unknown,robot_state_stale'
    assert out['accepted'] is False and out['mission_id'] == '' and out['kind'] == 'approve'
    assert proto.reply(msg, True, ['x'], 'm')['reasons'] == []


def test_encode_is_one_line(proto):
    data = proto.encode(proto.error('bad_frame', 'a\nb'))
    assert data.endswith(b'\n') and data.count(b'\n') == 1


def test_reasons_of_bridge_texts():
    assert reasons_of('refused: not_receipt phase=moving') == ['not_receipt']
    assert reasons_of('refused: a,b') == ['a', 'b']
    assert reasons_of('active_mission') == ['active_mission']
    assert reasons_of('storage_failure: disk') == ['storage_failure']
    assert reasons_of('') == ['refused']


@pytest.mark.parametrize('phase, point, state', [
    ('idle', 'handover', 'IDLE'), ('pending', 'handover', 'PREPARING'),
    ('moving', 'handover', 'NAVIGATING'), ('replacing', 'handover', 'NAVIGATING'),
    ('await_stop', 'handover', 'CONFIRMING_STOP'), ('receipt', 'handover',
                                                    'WAITING_FOR_PICKUP'),
    ('moving', 'base', 'RETURNING'), ('await_stop', 'base', 'RETURNING'),
    ('operator_wait', 'handover', 'OPERATOR_WAIT'), ('cancelling', 'base', 'CANCELING'),
    ('cancelled', 'handover', 'CANCELED'), ('completed', 'base', 'SUCCEEDED'),
    ('unreceived', 'base', 'UNRECEIVED'), ('failed', 'handover', 'FAILED'),
    ('something_new', 'handover', 'UNKNOWN'),
])
def test_public_state_table(phase, point, state):
    assert public_state(phase, point) == state


def test_d_state_uses_d_names_and_nulls_unknowns():
    c = {'stamp_ns': 20 * 10**9, 'mission_id': 'demo-1', 'phase': 'moving',
         'point': 'handover', 'auto_on': False, 'target': ['cam0', 's1', 7],
         'delivery': 'fixed_handoff', 'goal': 'demo-1/handover', 'reason': 'replaced',
         'stop_ns': 19 * 10**9, 'env': 'mock'}
    out = d_state(c, goal_pose=lambda point: (1.0, 2.0, 0.5, 'map'), sent_ms=100_000)
    assert out['state'] == 'NAVIGATING' and out['target_key'] == 'cam0/s1/7'
    assert out['delivery_mode'] == 'fixed' and out['ppe'] == 'helmet'
    assert out['assigned_robot'] is None and out['candidates'] is None
    assert out['hold_reason'] == '' and out['reason'] == 'replaced'
    assert out['goal'] == {'goal_id': 'demo-1/handover', 'x': 1.0, 'y': 2.0, 'yaw': 0.5,
                           'frame': 'map'}
    assert out['stop_ms'] == 99_000 and out['a_result_ms'] == 0
    idle = d_state({'stamp_ns': 1, 'mission_id': '', 'phase': 'idle'}, sent_ms=5)
    assert idle['state'] == 'IDLE' and idle['goal'] is None and idle['ppe'] is None
    no_pose = d_state(c, sent_ms=1)['goal']
    assert no_pose['x'] is None and no_pose['goal_id'] == 'demo-1/handover'


# ------------------------------------------------------- Console with a real bridge

class Glue:
    """Console over a mock-A MissionBridge (Run); sent messages are collected."""

    def __init__(self, path=':memory:'):
        self.r = Run(path)
        self.out, self.logs = [], []
        self.connect()

    def restart(self):
        """C restarts on the same DB; D connects to the new process."""
        self.r.restart()
        self.connect()

    def connect(self):
        self.console = Console(
            self.r.bridge, Protocol(env='mock', run_id='t'),
            lambda cid, msg: self.out.append(msg),
            snapshot=lambda now, mono: self.r.bridge.mission_state(now, mono) | {
                'env': 'mock', 'stop_source': 'mock_a'},
            goal_pose=lambda point: (0.0, 2.8, 1.571, 'map'),
            log=lambda level, text: self.logs.append(text))
        self.console.on_event(('connected', 1), self.r.now, self.r.mono)

    def send(self, raw):
        start = len(self.out)
        self.console.on_event(('line', 1, raw), self.r.now, self.r.mono)
        return self.out[start:]

    def step(self):
        start = len(self.out)
        self.console.step(self.r.now, self.r.mono)
        return self.out[start:]

    def of(self, type_, msgs=None):
        return [m for m in (self.out if msgs is None else msgs) if m['type'] == type_]

    @property
    def mid(self):
        return self.r.state.mid


@pytest.fixture
def glue():
    g = Glue()
    yield g
    g.r.bridge.close()


def test_connect_sends_hello_state_holds(glue):
    assert [m['type'] for m in glue.out] == ['hello', 'state', 'holds']
    assert glue.out[0]['env'] == 'mock' and glue.out[1]['state'] == 'IDLE'
    assert glue.out[2]['items'] == [] and glue.out[2]['implemented'] is True


def test_full_mission_over_the_link(glue):
    r = glue.r
    r.step()
    [reply] = glue.send(request('D-1-1', 'approve'))
    assert reply['accepted'] and reply['mission_id'] == glue.mid
    assert glue.of('a_result', glue.step()) == []          # A has not answered yet
    r.reply('accepted')
    out = glue.step()
    [a] = glue.of('a_result', out)
    assert a['request_id'] == 'D-1-1' and a['ok'] and a['detail'] == 'goal_accepted'
    assert a['goal_id'] == r.state.goal
    assert glue.of('state', out)[-1]['state'] == 'NAVIGATING'
    _receipt(r)
    assert glue.of('state', glue.step())[-1]['state'] == 'WAITING_FOR_PICKUP'
    [reply] = glue.send(request('D-1-2', 'pickup', glue.mid))
    assert reply['accepted'], reply
    assert glue.of('a_result', glue.step()) == []          # pickup ends at c_reply
    r.reply('accepted')
    assert glue.of('state', glue.step())[-1]['state'] == 'RETURNING'
    r.reply('success')
    r.reply('stopped')
    r.step()
    assert glue.of('state', glue.step())[-1]['state'] == 'SUCCEEDED'
    rows = r.bridge.controller.db.execute('SELECT request,data FROM d_requests').fetchall()
    assert [row[0] for row in rows] == ['D-1-1', 'D-1-2']
    assert json.loads(rows[0][1])['operator'] == 'D-op1'


def test_rejected_goal_gives_a_failed_a_result(glue):
    glue.r.step()
    assert glue.send(request('r1', 'approve'))[0]['accepted']
    glue.r.reply('rejected')
    [a] = glue.of('a_result', glue.step())
    assert not a['ok'] and a['detail'] == 'goal_rejected'


def test_cancel_reports_the_goal_ending(glue):
    r = glue.r
    r.step()
    glue.send(request('r1', 'approve'))
    r.reply('accepted')
    glue.step()
    [reply] = glue.send(request('r2', 'cancel', glue.mid))
    assert reply['accepted'] and reply['detail'] == 'requested'
    assert glue.of('a_result', glue.step()) == []
    r.reply('canceled')
    [a] = glue.of('a_result', glue.step())
    assert a['request_id'] == 'r2' and a['ok'] and a['detail'] == 'cancel_accepted'


def test_resend_does_not_run_twice(glue):
    r = glue.r
    r.step()
    first = glue.send(request('r1', 'approve'))
    again = glue.send(request('r1', 'approve'))
    assert again == first and r.kinds() == ['move']
    assert glue.send(request('r1', 'cancel', glue.mid))[0]['code'] == 'request_id_reused'


def test_mission_mismatch_and_not_implemented(glue):
    r = glue.r
    [reply] = glue.send(request('r1', 'cancel', 'demo-other'))
    assert not reply['accepted'] and reply['reasons'] == ['mission_mismatch']
    r.step()
    glue.send(request('r2', 'approve'))
    [reply] = glue.send(request('r3', 'pickup', 'demo-other'))
    assert reply['reasons'] == ['mission_mismatch'] and reply['mission_id'] == glue.mid
    for i, kind in enumerate(d_link.NOT_IMPLEMENTED):
        [reply] = glue.send(request(f'n{i}', kind))
        assert not reply['accepted'] and reply['reasons'] == ['not_implemented']
    assert r.kinds() == ['move']


def test_refusal_reasons_come_through(glue):
    [reply] = glue.send(request('r1', 'approve'))
    assert not reply['accepted'] and reply['reasons'] == ['no_heartbeat']


def test_close_on_site_needs_true_and_records_the_operator(glue):
    r = glue.r
    r.step()
    glue.send(request('r1', 'approve'))
    r.reply('accepted')
    _a_restarted(r)

    def close(rid, **args):
        return glue.send(line(request_id=rid, kind='close_on_site', mission_id=glue.mid,
                              operator='D-op1', args=args))[0]

    # A missing or misspelt confirmation is a format error, never a confirmation.
    for rid, args in (('r2', {}), ('r3', {'confirmed': True}),
                      ('r4', {'on_site_confirmed': 'yes'}),
                      ('r5', {'on_site_confirmed': True, 'confirmed': True})):
        out = close(rid, **args)
        assert out['type'] == 'error' and out['code'] == 'missing_field', out
    out = close('r6', on_site_confirmed=False)
    assert out['type'] == 'c_reply' and not out['accepted']
    assert r.state.phase != 'cancelled'
    out = close('r7', on_site_confirmed=True, reason='checked on site')
    assert out['accepted'], out
    record = r.state.basis['closed_on_site']
    assert record['operator'] == 'D-op1' and r.state.phase == 'cancelled'


def test_state_is_sent_on_change_and_every_second(glue):
    t = [0.0]
    glue.console.clock = lambda: t[0]
    glue.console.publish_state(glue.r.now, glue.r.mono, force=True)
    assert glue.of('state', glue.step()) == []
    t[0] = 1.01
    assert len(glue.of('state', glue.step())) == 1
    glue.r.step()
    glue.send(request('r1', 'approve'))
    assert len(glue.of('state', glue.step())) == 1


def test_refreshed_stop_evidence_is_not_a_change(glue, monkeypatch):
    """Mock A refreshes the stop evidence every 0.1 s: 5 s give 4 to 7 states."""
    r = glue.r
    t = [0.0]
    glue.console.clock = lambda: t[0]
    # In mock the ROS clock is the wall clock; here both follow the fake ROS time.
    monkeypatch.setattr(d_link, 'wall_ms', lambda: r.now // MS + 7)
    glue.console.publish_state(r.now, r.mono, force=True)
    r.step()
    glue.send(request('r1', 'approve'))
    r.reply('accepted')
    _receipt(r)
    goal = r.state.goal
    glue.step()
    start = len(glue.out)
    for _ in range(50):
        t[0] += 0.1
        r.now += 100 * MS
        r.status('heartbeat')
        r.status('stopped', goal=goal)
        r.frame()
        glue.step()
    out = glue.out[start:]
    states, holds = glue.of('state', out), glue.of('holds', out)
    assert all(m['state'] == 'WAITING_FOR_PICKUP' for m in states)
    assert 4 <= len(states) <= 7 and 4 <= len(holds) <= 7, (len(states), len(holds))
    assert len({m['stop_ms'] for m in states}) > 1        # the evidence did refresh
    assert len({m['a_result_ms'] for m in states}) == 1   # one ROS time, one ms
    r.reply('accepted', goal=goal)                       # a real change goes out at once
    glue.r.bridge.receive(r.now, r.mono)
    assert glue.of('state', glue.step())[-1]['state'] in ('PREPARING', 'RETURNING')


def test_wall_clock_offset_is_fixed_until_it_drifts():
    w = d_link.WallClock()
    assert w.anchor(10**12, 5_000) == 5_000 - 10**6
    assert w.anchor(10**12 + 100 * MS, 5_101) == 5_000 - 10**6   # 1 ms jitter: kept
    assert w.anchor(10**12, 9_000) == 9_000 - 10**6              # jump: re-anchored


def test_change_key_ignores_time_values_but_not_their_presence():
    base = {'phase': 'receipt', 'stop_ns': 5, 'stamp_ns': 9}
    later = base | {'stop_ns': 7, 'stamp_ns': 99}
    assert d_link.change_key(base) == d_link.change_key(later)
    assert d_link.change_key(base) != d_link.change_key(base | {'stop_ns': 0})
    assert d_link.change_key(base) != d_link.change_key(base | {'phase': 'moving'})


def test_drain_handles_at_most_five_lines_per_call(glue):
    from collections import deque
    inbox = deque([('log', None, 'info', 'x')]
                  + [('line', 1, request(f'r{i}', 'cancel', 'none')) for i in range(12)]
                  + [('closed', 1, 'bye')])
    logged, after = [], []
    glue.console.log = lambda level, text: logged.append(text)
    assert glue.console.drain(inbox, glue.r.now, glue.r.mono,
                              lambda: after.append(1)) == 5
    assert len(inbox) == 8 and logged == ['x'] and len(after) == 5
    assert glue.console.drain(inbox, glue.r.now, glue.r.mono) == 5
    assert glue.console.drain(inbox, glue.r.now, glue.r.mono) == 2
    assert not inbox and glue.console.cid is None


def test_shutting_down_refuses_every_request(glue):
    glue.r.step()
    glue.console.shutting_down = True
    [reply] = glue.send(request('r1', 'approve'))
    assert not reply['accepted'] and reply['reasons'] == ['shutting_down']
    assert glue.r.kinds() == [] and glue.r.state is None


def test_cancel_unanswered_until_close_on_site_ends_with_no_a_result(glue):
    r = glue.r
    r.step()
    glue.send(request('r1', 'approve'))
    r.reply('accepted')
    glue.step()
    mid = glue.mid
    assert glue.send(request('r2', 'cancel', mid))[0]['accepted']
    assert glue.of('a_result', glue.step()) == []
    _a_restarted(r)                                   # A never answers the cancel
    raw = line(request_id='r3', kind='close_on_site', mission_id=mid,
               args={'on_site_confirmed': True})
    assert glue.send(raw)[0]['accepted']
    [a] = glue.of('a_result', glue.step())
    assert a['request_id'] == 'r2' and not a['ok'] and a['detail'] == 'no_a_result'
    assert a['cause'] == 'mission_closed'
    assert glue.send(request('r2', 'cancel', mid))[-1] == a     # resend gets it too


def test_unanswered_goal_times_out_with_no_a_result(glue):
    t = [0.0]
    glue.console.clock = lambda: t[0]
    glue.r.step()
    glue.send(request('r1', 'approve'))
    t[0] = 59.0
    assert glue.of('a_result', glue.step()) == []
    t[0] = 61.0
    [a] = glue.of('a_result', glue.step())
    assert a['detail'] == 'no_a_result' and a['cause'] == 'timeout' and not a['ok']
    assert glue.of('a_result', glue.step()) == []


def test_event_times_keep_their_first_wall_ms_across_a_reanchor(glue, monkeypatch):
    r = glue.r
    jump = [0]
    monkeypatch.setattr(d_link, 'wall_ms', lambda: r.now // MS + 7 + jump[0])
    r.step()
    glue.send(request('r1', 'approve'))
    r.reply('accepted')
    _receipt(r)
    glue.console.publish_state(r.now, r.mono, force=True)
    before = glue.of('state')[-1]
    jump[0] = 3500                                   # the wall clock leaps 3.5 s
    glue.console.publish_state(r.now, r.mono, force=True)
    after = glue.of('state')[-1]
    assert after['a_result_ms'] == before['a_result_ms'] != 0
    assert after['stop_ms'] == before['stop_ms'] != 0


def test_events_of_another_connection_are_ignored(glue):
    start = len(glue.out)
    glue.console.on_event(('line', 7, request('r1', 'approve')), glue.r.now, glue.r.mono)
    glue.console.on_event(('closed', 7, 'x'), glue.r.now, glue.r.mono)
    assert glue.out[start:] == [] and glue.console.cid == 1


# --------------------------- answers kept in the DB, a_expected, close_stop_checked (12-20)

@pytest.fixture
def filed(tmp_path):
    g = Glue(str(tmp_path / 'm.db'))
    yield g
    g.r.bridge.close()


def _moving(g):
    g.r.step()
    [reply] = g.send(request('r1', 'approve'))
    g.r.reply('accepted')
    g.step()
    return reply, g.mid


def _closed_and_restarted(g):
    """Approve r1, cancel it to the end, restart C: ready for a new approval."""
    reply, mid = _moving(g)
    g.send(request('r2', 'cancel', mid))
    g.r.reply('canceled')
    g.r.reply('stopped')
    g.step()
    assert g.r.state.phase == 'cancelled'
    g.restart()
    g.r.step()
    return reply, mid


def test_an_old_approve_never_starts_a_new_mission_after_a_restart(filed):
    reply, mid = _closed_and_restarted(filed)
    moves = filed.r.kinds()
    out = filed.send(request('r1', 'approve'))
    assert out[0] == reply and [m['type'] for m in out] == ['c_reply', 'a_result']
    assert out[1]['detail'] == 'goal_accepted'
    filed.step()
    assert filed.r.kinds() == moves and filed.mid == mid
    assert filed.send(request('r1', 'cancel', mid))[0]['code'] == 'request_id_reused'
    # The situation did allow an approval: only the old request_id was the obstacle.
    assert filed.send(request('r9', 'approve'))[0]['accepted'] and filed.mid != mid


def test_an_approve_older_than_the_memory_table_is_not_run_again(glue):
    _, mid = _moving(glue)
    glue.send(request('r2', 'cancel', mid))
    glue.r.reply('canceled')
    glue.r.reply('stopped')
    glue.step()
    glue.r.step()
    glue.console.protocol.requests.clear()      # what KEEP_REQUESTS later requests do
    moves = glue.r.kinds()
    assert glue.send(request('r1', 'approve'))[0]['accepted']
    assert glue.r.kinds() == moves and glue.mid == mid


def test_a_refused_approve_stays_refused_after_a_restart(filed):
    [first] = filed.send(request('r1', 'approve'))
    assert first['reasons'] == ['no_heartbeat']
    filed.restart()
    filed.r.step()
    assert filed.send(request('r1', 'approve')) == [first] and filed.r.state is None


def test_an_approve_interrupted_by_a_crash_is_not_run_again(filed, monkeypatch):
    filed.r.step()

    def crash(*args, **kwargs):
        raise KeyboardInterrupt

    monkeypatch.setattr(filed.r.bridge, 'approve', crash)
    with pytest.raises(KeyboardInterrupt):
        filed.send(request('r1', 'approve'))
    filed.restart()
    filed.r.step()
    for _ in range(2):
        [reply] = filed.send(request('r1', 'approve'))
        assert not reply['accepted'] and reply['reasons'] == ['outcome_unknown']
        assert reply['a_expected'] is False
    assert filed.r.kinds() == [] and filed.r.state is None


def test_a_reused_id_after_a_restart_does_not_hide_an_interrupted_approve(filed, monkeypatch):
    filed.r.step()

    def crash(*args, **kwargs):
        raise KeyboardInterrupt

    monkeypatch.setattr(filed.r.bridge, 'approve', crash)
    with pytest.raises(KeyboardInterrupt):
        filed.send(request('r1', 'approve'))
    filed.restart()
    filed.r.step()
    for _ in range(2):      # another request under the ID first, then the original
        [error] = filed.send(request('r1', 'auto_on'))
        assert (error['type'], error['code']) == ('error', 'request_id_reused')
        [reply] = filed.send(request('r1', 'approve'))
        assert not reply['accepted'] and reply['reasons'] == ['outcome_unknown']
    assert filed.r.kinds() == [] and filed.r.state is None
    assert not filed.r.bridge.controller.auto['on']


def test_a_cancel_resent_after_a_restart_still_stops_a_live_goal(filed):
    _, mid = _moving(filed)
    [first] = filed.send(request('r2', 'cancel', mid))
    assert first['a_expected'] is True
    filed.restart()
    filed.r.step()
    before = filed.r.kinds().count('cancel')
    assert filed.send(request('r2', 'cancel', mid)) == [first]
    assert filed.r.kinds().count('cancel') == before + 1
    assert filed.r.kinds().count('move') == 1
    filed.r.reply('canceled')                   # the promised a_result still comes
    [a] = filed.of('a_result', filed.step())
    assert a['request_id'] == 'r2' and a['ok'] and a['detail'] == 'cancel_accepted'


def test_a_resent_old_cancel_does_not_touch_the_next_mission(filed):
    _, mid = _closed_and_restarted(filed)
    assert filed.send(request('r3', 'approve'))[0]['accepted'] and filed.mid != mid
    sent = filed.r.kinds()
    assert filed.send(request('r2', 'cancel', mid))[0]['accepted']
    assert filed.r.kinds() == sent and filed.r.state.phase != 'cancelling'


def test_a_cancel_refused_while_shutting_down_runs_after_the_restart(filed):
    _, mid = _moving(filed)
    filed.console.shutting_down = True
    assert filed.send(request('r2', 'cancel', mid))[0]['reasons'] == ['shutting_down']
    assert filed.send(request('r3', 'approve'))[0]['reasons'] == ['shutting_down']
    filed.restart()
    filed.r.step()
    assert filed.send(request('r2', 'cancel', mid))[0]['accepted']
    assert filed.send(request('r3', 'approve'))[0]['reasons'] == ['shutting_down']


@pytest.mark.parametrize('broken', ['stored_request', 'begin_request'])
def test_without_the_record_only_cancel_and_auto_off_run(glue, monkeypatch, broken):
    _, mid = _moving(glue)

    def fail(*args):
        raise sqlite3.OperationalError('disk I/O error')

    monkeypatch.setattr(glue.r.bridge, broken, fail)
    sent = glue.r.kinds()
    for i, kind in enumerate(('approve', 'resume', 'return_unreceived', 'pickup', 'auto_on')):
        [reply] = glue.send(request(f'x{i}', kind, mid))
        assert not reply['accepted'] and reply['reasons'] == ['storage_failure'], reply
    assert glue.r.kinds() == sent
    assert glue.send(request('y1', 'auto_off'))[0]['accepted']
    assert glue.send(request('y2', 'cancel', mid))[0]['accepted']
    assert glue.r.kinds() == sent + ['cancel']


def test_a_failed_store_after_the_run_is_logged_and_still_answered(glue, monkeypatch):
    def fail(*args):
        raise sqlite3.OperationalError('disk full')

    monkeypatch.setattr(glue.r.bridge, 'store_reply', fail)
    monkeypatch.setattr(glue.r.bridge, 'store_a_result', fail)
    reply, _ = _moving(glue)
    assert reply['accepted'] and glue.of('a_result')[0]['detail'] == 'goal_accepted'
    assert sum('not stored: disk full' in text for text in glue.logs) == 2


def test_a_expected_says_whether_an_a_result_follows(glue):
    """D waits 10 s for A after an accepted request unless a_expected is false."""
    r = glue.r
    [reply] = glue.send(request('a0', 'approve'))
    assert not reply['accepted'] and reply['a_expected'] is False
    reply, mid = _moving(glue)
    assert reply['a_expected'] is True
    assert glue.send(request('a1', 'pickup', 'other'))[0]['a_expected'] is False
    assert glue.send(request('a2', 'manual_handover'))[0]['a_expected'] is False
    assert glue.send(request('a3', 'auto_off'))[0]['a_expected'] is False
    _receipt(r)
    [reply] = glue.send(request('a4', 'pickup', mid))
    assert reply['accepted'] and reply['a_expected'] is False


def test_a_cancel_without_a_live_goal_expects_no_a_result(glue):
    _, mid = _moving(glue)
    _receipt(glue.r)
    [reply] = glue.send(request('c1', 'cancel', mid))       # receipt -> operator_wait
    assert reply['accepted'] and reply['detail'] == 'recorded'
    assert reply['a_expected'] is False and glue.console.watches == {}
    [reply] = glue.send(request('c2', 'return_unreceived', mid))
    assert reply['accepted'] and reply['a_expected'] is True


def test_a_second_cancel_after_the_goal_ended_expects_no_a_result(glue):
    _, mid = _moving(glue)
    assert glue.send(request('c1', 'cancel', mid))[0]['a_expected'] is True
    assert glue.send(request('c2', 'cancel', mid))[0]['a_expected'] is True
    glue.r.reply('canceled')                                # ended, stop not seen yet
    assert len(glue.of('a_result', glue.step())) == 2
    [reply] = glue.send(request('c3', 'cancel', mid))
    assert reply['detail'] == 'repeated' and reply['a_expected'] is False
    glue.r.reply('stopped')
    assert glue.of('a_result', glue.step()) == []


@pytest.mark.parametrize('moving, checked', [(False, True), (None, False)])
def test_close_stop_checked_tells_c_evidence_from_the_operators_word(filed, moving, checked):
    """None is /odom lost: only the operator saw the robot stand still."""
    _, mid = _moving(filed)
    _a_restarted(filed.r)
    filed.step()
    assert filed.of('state')[-1]['close_stop_checked'] is None
    filed.r.bridge.robot_moving = lambda mono: moving
    [reply] = filed.send(line(request_id='z1', kind='close_on_site', mission_id=mid,
                              args={'on_site_confirmed': True}))
    assert reply['accepted'] and reply['a_expected'] is False
    state = filed.of('state', filed.step())[-1]
    assert state['closed_on_site'] is True and state['close_stop_checked'] is checked
    filed.restart()                                         # read from the mission record
    assert filed.of('state')[-1]['close_stop_checked'] is checked


# ------------------------------------------------------------------ real sockets

class Client:
    def __init__(self, address):
        self.sock = socket.create_connection(address, timeout=2)
        self.buf = b''

    def send(self, data):
        self.sock.sendall(data)

    def read(self, timeout=2.0):
        end = time.monotonic() + timeout
        while b'\n' not in self.buf:
            self.sock.settimeout(max(0.01, end - time.monotonic()))
            chunk = self.sock.recv(65536)
            if not chunk:
                raise EOFError
            self.buf += chunk
        raw, self.buf = self.buf.split(b'\n', 1)
        return json.loads(raw)

    def close(self):
        self.sock.close()


class Echo:
    """Server driven by a loop that answers like Console: hello, then lines back."""

    def __init__(self, **kw):
        self.proto = Protocol(env='mock', run_id='s')
        self.server = Server('127.0.0.1', 0, encode=Protocol.encode,
                             error=self.proto.error, **kw)
        self.events = []

    def pump(self, seconds=0.3):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if not self.server.inbox:
                time.sleep(0.01)
                continue
            event = self.server.inbox.popleft()
            self.events.append(event)
            if event[0] == 'connected':
                self.server.send(event[1], self.proto.hello())
            elif event[0] == 'oversize':
                self.server.send(event[1], self.proto.error('bad_frame', 'long'))
            elif event[0] == 'line':
                msg, err = self.proto.parse(event[2])
                self.server.send(event[1], err or {'type': 'echo', 'kind': msg.get('kind')})


@pytest.fixture
def echo():
    e = Echo()
    yield e
    e.server.close()


def test_socket_hello_and_busy_second_connection(echo):
    a = Client(echo.server.address)
    echo.pump()
    assert a.read()['type'] == 'hello'
    b = Client(echo.server.address)
    assert b.read()['code'] == 'busy'
    with pytest.raises((EOFError, ConnectionError)):
        b.read()
    a.send(b'{"v":1,"type":"ping"}\n')
    echo.pump()
    a.close()
    b.close()


def test_socket_split_oversize_and_bad_lines_keep_connection(echo):
    a = Client(echo.server.address)
    echo.pump()
    a.read()
    raw = request('r1', 'cancel', 'm')
    a.send(raw[:10])
    echo.pump(0.1)
    a.send(raw[10:] + b'\n')
    echo.pump()
    assert a.read()['kind'] == 'cancel'
    a.send(b'x' * (d_link.MAX_LINE + 10) + b'\n')
    a.send(b'garbage\n')
    echo.pump()
    assert a.read()['code'] == 'bad_frame'
    assert a.read()['code'] == 'bad_frame'
    for i in range(50):           # rapid requests, one packet
        a.send(request(f'q{i}', 'cancel', 'm') + b'\n')
    echo.pump(0.5)
    assert [a.read()['kind'] for _ in range(50)] == ['cancel'] * 50
    a.close()


def test_socket_idle_timeout_closes_and_allows_reconnect():
    e = Echo(idle_timeout=0.3)
    try:
        a = Client(e.server.address)
        e.pump(0.6)
        a.read()
        with pytest.raises((EOFError, ConnectionError)):
            a.read(1.0)
        assert ('closed', 1, 'nothing received for 0.3 s') in e.events
        b = Client(e.server.address)
        e.pump()
        assert b.read()['type'] == 'hello'
        a.close()
        b.close()
    finally:
        e.server.close()


def test_socket_close_is_quick_even_if_console_never_reads(echo):
    a = Client(echo.server.address)
    a.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4096)
    echo.pump(0.1)
    big = {'type': 'x', 'pad': 'y' * 60000}
    for _ in range(100):
        echo.server.send(1, big)
    time.sleep(0.3)
    start = time.monotonic()
    echo.server.close()
    assert time.monotonic() - start < 0.5 and not echo.server.thread.is_alive()
    a.close()


def test_port_in_use_raises(echo):
    with pytest.raises(OSError):
        Server(*echo.server.address, encode=Protocol.encode, error=echo.proto.error)


# ------------------------------------------------- node integration (mock A, ROS)

_FRAMES = """
import sys, time
import rclpy
from project_robot_interfaces.msg import TargetObservation, TargetObservationArray
rclpy.init(args=sys.argv)   # --ros-args: demo clock (use_sim_time, /clock remap)
node = rclpy.create_node('d_link_frames')
pub = node.create_publisher(TargetObservationArray, '/perception/observations', 10)
seq = 0
while rclpy.ok():
    rclpy.spin_once(node, timeout_sec=0.2)   # also receives the demo clock
    now = node.get_clock().now().nanoseconds
    if now == 0:
        continue
    seq += 1
    msg = TargetObservationArray()
    msg.header.frame_id = 'map'
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(now, 10**9)
    msg.camera_id, msg.session_id, msg.source_status = 'cam0', 's1', 1
    ob = TargetObservation()
    ob.observation_id = f'tcp-{seq}'
    ob.track_id, ob.track_state = 7, 1
    ob.helmet.state, ob.helmet.confidence, ob.helmet.confirmed_state = 2, 0.9, 2
    for item in (ob.vest, ob.gloves):
        item.reason = 'not_in_scope'
    ob.last_seen.sec, ob.last_seen.nanosec = divmod(now, 10**9)
    ob.valid_until.sec, ob.valid_until.nanosec = divmod(now + 10**9, 10**9)
    ob.position_valid = True
    ob.position.x, ob.position.y = 2.5, -2.5
    msg.observations.append(ob)
    pub.publish(msg)
    time.sleep(0.1)
"""


class DClient:
    """A minimal D: sends requests, pings every 0.5 s, keeps every message it reads."""

    def __init__(self, port):
        end = time.monotonic() + 30
        while True:
            try:
                self.client = Client(('127.0.0.1', port))
                break
            except OSError:
                if time.monotonic() > end:
                    raise
                time.sleep(0.2)
        self.seen, self.n, self.ping = [], 0, 0.0

    def request(self, kind, mission_id='', **args):
        self.n += 1
        rid = f'D-it-{self.n}'
        self.client.send(line(request_id=rid, kind=kind, mission_id=mission_id,
                              operator='D-op1', robot_id=None, args=args) + b'\n')
        return self.wait(lambda m: m['type'] in ('c_reply', 'error')
                         and m.get('request_id') == rid, 10)

    def wait(self, match, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if time.monotonic() - self.ping > 0.5:
                self.client.send(b'{"v":1,"type":"ping","sent_ms":0}\n')
                self.ping = time.monotonic()
            try:
                msg = self.client.read(0.2)
            except (socket.timeout, TimeoutError):
                continue
            self.seen.append(msg)
            if match(msg):
                return msg
        raise AssertionError(f'not seen in {timeout} s; last: {self.seen[-3:]}')

    def states(self):
        return [m['state'] for m in self.seen if m['type'] == 'state']


# Every node runs on mock A's private demo clock (/mission_demo/clock, steady), like
# mission_demo.launch.py demo_clock:=true, so a jump of this machine's wall clock
# (WSL steps it by seconds) cannot age the inputs.
DEMO_CLOCK = ['-p', 'use_sim_time:=true', '-r', '/clock:=/mission_demo/clock']


@contextmanager
def mock_stack(tmp_path, domain):
    """Start mock A, a frame publisher and the mission node with the TCP link on."""
    import os
    import signal
    import subprocess
    import sys
    with socket.socket() as probe:
        probe.bind(('127.0.0.1', 0))
        port = probe.getsockname()[1]
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain),
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', PYTHONUNBUFFERED='1')
    run = [sys.executable, '-c']
    procs = [
        subprocess.Popen(run + ['from robot_mission.mock_a import main; main()',
                                '--ros-args', '-p', 'travel_sec:=2.0',
                                '-p', 'publish_clock:=true', *DEMO_CLOCK], env=env,
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(run + [_FRAMES, '--ros-args', *DEMO_CLOCK], env=env,
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)]
    log = open(tmp_path / 'node.log', 'w')
    node = subprocess.Popen(
        run + ['from robot_mission.mission_node import main; main()', '--ros-args',
               '-p', f'db_path:={tmp_path / "m.db"}', '-p', 'd_tcp_enable:=true',
               '-p', f'd_tcp_port:={port}', *DEMO_CLOCK], env=env, stdout=log,
        stderr=subprocess.STDOUT)
    procs.append(node)
    try:
        yield port, node, env
    finally:
        for p in procs:
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
        for p in procs:
            try:
                p.wait(timeout=10)
            except subprocess.TimeoutExpired:
                p.kill()
        log.close()


def test_node_serves_a_mission_over_tcp_and_exits_cleanly(tmp_path):
    pytest.importorskip('rclpy')
    pytest.importorskip('project_robot_interfaces.msg')
    with mock_stack(tmp_path, 87) as (port, node, _):
        _serve_a_mission(port, node)
    import sqlite3
    with sqlite3.connect(tmp_path / 'm.db') as db:
        (text,), = db.execute("SELECT snapshot FROM events WHERE event='receive'").fetchall()
        rechecks = db.execute('SELECT mission,result FROM ppe_rechecks').fetchall()
    m = json.loads(text)
    assert m['basis']['receipt']['captured_ns'] > m['basis']['receipt']['waiting_since_ns']
    assert rechecks == [(m['mid'], 'not_worn')]      # the test worker never puts it on
    text = (tmp_path / 'node.log').read_text()
    assert [x for x in text.splitlines() if 'forged' in x] == [
        x for x in text.splitlines()
        if 'kind=cancel request_id=D-odd operator=x\\t\\n[ERROR] forged line \\ud800' in x]
    assert text.count('forged') == 1
    assert 'C proposal, not agreed with D (C-D1.6)' in text and 'no authentication' in text
    assert 'Traceback' not in text, text


def _serve_a_mission(port, node):
    """Drive two missions over TCP, then SIGINT the node."""
    import signal
    d = DClient(port)
    assert d.wait(lambda m: m['type'] == 'hello', 5)['env'] == 'mock'
    # Discovery of mock A and the frames takes a moment: retry with new IDs.
    end = time.monotonic() + 30
    while True:
        reply = d.request('approve')
        if reply.get('accepted') or time.monotonic() > end:
            break
        time.sleep(0.5)
    assert reply['accepted'], reply
    mid, rid = reply['mission_id'], reply['request_id']
    a = d.wait(lambda m: m['type'] == 'a_result' and m['request_id'] == rid, 10)
    assert a['ok'] and a['goal_id'] == f'{mid}/handover'
    d.wait(lambda m: m['type'] == 'state' and m['state'] == 'NAVIGATING', 10)
    d.wait(lambda m: m['type'] == 'state' and m['state'] == 'WAITING_FOR_PICKUP', 20)
    assert d.request('pickup', 'demo-wrong')['reasons'] == ['mission_mismatch']
    # Refused as old_observation until a frame captured after the stop arrives.
    while not (reply := d.request('pickup', mid))['accepted']:
        assert reply['reasons'] == ['old_observation'], reply
    d.wait(lambda m: m['type'] == 'state' and m['state'] == 'RETURNING', 10)
    done = d.wait(lambda m: m['type'] == 'state' and m['state'] == 'SUCCEEDED', 30)
    assert done['mission_id'] == mid and done['received']
    assert d.request('manual_handover')['reasons'] == ['not_implemented']
    # A second console is refused as busy; the first keeps working.
    other = Client(('127.0.0.1', port))
    assert other.read()['code'] == 'busy'
    other.close()
    # A second mission, canceled while moving.
    reply = d.request('approve')
    assert reply['accepted'], reply
    mid2 = reply['mission_id']
    d.wait(lambda m: m['type'] == 'state' and m['state'] == 'NAVIGATING'
           and m['mission_id'] == mid2, 10)
    # An operator name with a tab, a line break and broken Unicode does not stop it.
    d.client.send(line(request_id='D-odd', kind='cancel', mission_id=mid2,
                       operator='x\t\n[ERROR] forged line \ud800') + b'\n')
    cancel = d.wait(lambda m: m.get('request_id') == 'D-odd', 10)
    assert cancel['type'] == 'c_reply' and cancel['accepted'], cancel
    a = d.wait(lambda m: m['type'] == 'a_result'
               and m['request_id'] == cancel['request_id'], 10)
    assert a['ok'] and a['detail'] == 'cancel_accepted'
    d.wait(lambda m: m['type'] == 'state' and m['state'] == 'CANCELED', 10)
    start = time.monotonic()
    node.send_signal(signal.SIGINT)
    assert node.wait(timeout=10) == 0
    assert time.monotonic() - start < 5
    with pytest.raises(OSError):
        socket.create_connection(('127.0.0.1', port), timeout=1).close()
    d.client.close()


def test_node_refuses_to_start_when_the_port_is_taken(tmp_path):
    pytest.importorskip('rclpy')
    pytest.importorskip('project_robot_interfaces.msg')
    import os
    import subprocess
    import sys
    env = dict(os.environ, ROS_DOMAIN_ID='88', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    with socket.create_server(('127.0.0.1', 0)) as taken:
        port = taken.getsockname()[1]
        out = subprocess.run(
            [sys.executable, '-c', 'from robot_mission.mission_node import main; main()',
             '--ros-args', '-p', 'd_tcp_enable:=true', '-p', f'd_tcp_port:={port}'],
            env=env, capture_output=True, text=True, timeout=30)
    assert out.returncode == 2, out.stdout + out.stderr
    assert 'start refused: d_tcp 127.0.0.1:' in out.stdout + out.stderr


@pytest.mark.parametrize('env, enable, refused', [
    ('real', 'true', True), ('real', 'false', False), ('mock', 'true', False)])
def test_port_zero_is_refused_only_for_a_real_node_with_the_link_on(env, enable, refused):
    rclpy = pytest.importorskip('rclpy')
    pytest.importorskip('project_robot_interfaces.msg')
    from robot_mission import mission_node
    rclpy.try_shutdown()
    rclpy.init(args=['--ros-args', '-p', f'env:={env}', '-p', f'd_tcp_enable:={enable}',
                     '-p', 'd_tcp_port:=0'])
    node, reason = None, ''
    try:
        node = mission_node.MissionNode()
    except mission_node.StartRefused as error:
        reason = str(error)   # real is refused anyway here: its yaml values are not given
    finally:
        if node is not None:
            node.close_d_link()
            node.bridge.close()
            node.destroy_node()
        rclpy.try_shutdown()
    assert ('d_tcp_port' in reason) is refused, reason
    assert env != 'mock' or node is not None, reason


def test_server_loop_survives_an_error_and_never_calls_a_logger(echo, monkeypatch):
    real = echo.server._flush
    calls = [0]

    def flaky():
        calls[0] += 1
        if calls[0] == 3:
            raise RuntimeError('injected')
        real()

    monkeypatch.setattr(echo.server, '_flush', flaky)
    a = Client(echo.server.address)
    echo.pump(0.6)
    assert a.read()['type'] == 'hello'
    assert echo.server.alive and echo.server.errors == 1
    logs = [e for e in echo.events if e[0] == 'log']
    assert any('injected' in e[3] for e in logs)       # handed over, not logged here
    a.send(request('r1', 'cancel', 'm') + b'\n')
    echo.pump()
    assert a.read()['kind'] == 'cancel'
    a.close()


def test_a_stopped_thread_can_be_restarted(echo):
    echo.server._stop.set()
    echo.server.thread.join(1)
    assert not echo.server.alive
    echo.server._stop.clear()
    assert echo.server.start() and echo.server.alive
    a = Client(echo.server.address)
    echo.pump()
    assert a.read()['type'] == 'hello'
    a.close()


def test_busy_error_carries_the_sending_time(echo):
    t = [1000]
    echo.proto.clock_ms = lambda: t[0]
    a = Client(echo.server.address)
    echo.pump()
    a.read()
    t[0] = 9999
    b = Client(echo.server.address)
    busy = b.read()
    assert busy['code'] == 'busy' and busy['sent_ms'] == 9999
    a.close()
    b.close()


def test_flood_is_cut_off_without_growing_memory():
    e = Echo(max_pending=100)
    try:
        a = Client(e.server.address)
        time.sleep(0.2)
        payload = b''.join(request(f'q{i}', 'cancel', 'm') + b'\n' for i in range(20000))
        try:
            a.sock.sendall(payload)
        except OSError:
            pass                       # the server may close first
        end = time.monotonic() + 5
        while e.server.connected and time.monotonic() < end:
            time.sleep(0.05)
        assert not e.server.connected
        assert len(e.server.inbox) <= 100 + 5        # lines capped, plus a few events
        got = []
        try:
            while True:
                got.append(a.read(1.0))
        except (EOFError, ConnectionError, OSError):
            pass
        assert any(m.get('code') == 'overload' for m in got), got[:3]
        a.close()
        # The console may connect again at once.
        e.server.inbox.clear()
        b = Client(e.server.address)
        e.pump()
        assert b.read()['type'] == 'hello'
        b.close()
    finally:
        e.server.close()


_STATE_GAPS = """
import sys, time
import rclpy
from std_msgs.msg import String
rclpy.init()
node = rclpy.create_node('d_link_gaps')
stamps = []
node.create_subscription(String, '/mission_demo/mission_state',
                         lambda m: stamps.append(time.monotonic()), 50)
end = time.monotonic() + float(sys.argv[1])
while time.monotonic() < end:
    rclpy.spin_once(node, timeout_sec=0.05)
gaps = [b - a for a, b in zip(stamps, stamps[1:])]
print(len(stamps), max(gaps) if gaps else -1, flush=True)
"""


def _rss_kb(pid):
    with open(f'/proc/{pid}/status') as f:
        return next(int(x.split()[1]) for x in f if x.startswith('VmRSS:'))


def test_node_cuts_off_a_flooding_console_and_keeps_its_pace(tmp_path):
    pytest.importorskip('rclpy')
    pytest.importorskip('project_robot_interfaces.msg')
    import subprocess
    import sys
    with mock_stack(tmp_path, 94) as (port, node, env):
        d = DClient(port)
        d.wait(lambda m: m['type'] == 'hello', 5)
        time.sleep(2.0)
        rss = _rss_kb(node.pid)
        # The node's 1 s state topic comes from the same timer that serves D and
        # supervises A: watch its gaps while the console floods.
        gaps = subprocess.Popen([sys.executable, '-c', _STATE_GAPS, '6'], env=env,
                                stdout=subprocess.PIPE, text=True)
        time.sleep(1.0)
        payload = b''.join(request(f'f{i}', 'cancel', 'none') + b'\n'
                           for i in range(50000))
        try:
            d.client.sock.sendall(payload)
        except OSError:
            pass
        seen = []
        try:
            while True:
                seen.append(d.client.read(3.0))
        except (EOFError, ConnectionError, OSError):
            pass
        assert any(m.get('code') == 'overload' for m in seen)
        replies = sum(m['type'] == 'c_reply' for m in seen)
        assert replies <= d_link.MAX_PENDING_LINES + 50, replies
        start = time.monotonic()
        again = DClient(port)
        again.wait(lambda m: m['type'] == 'hello', 2)
        assert time.monotonic() - start < 2
        count, worst = map(float, gaps.communicate(timeout=20)[0].split())
        assert count >= 4 and worst < 1.5, (count, worst)
        assert _rss_kb(node.pid) - rss < 20_000        # under 20 MB more
        again.client.close()
        d.client.close()
    assert 'overload' in (tmp_path / 'node.log').read_text()


def test_close_flushes_queued_answers_before_closing(echo):
    a = Client(echo.server.address)
    echo.pump()
    a.read()
    for i in range(3):
        echo.server.send(1, {'type': 'c_reply', 'request_id': f'r{i}',
                             'reasons': ['shutting_down']})
    start = time.monotonic()
    echo.server.close(flush_sec=0.1)
    assert time.monotonic() - start < 0.5
    got = [a.read(1.0)['request_id'] for _ in range(3)]
    assert got == ['r0', 'r1', 'r2']
    with pytest.raises((EOFError, ConnectionError)):
        a.read(1.0)
    a.close()


def test_closing_console_answers_queued_requests_with_shutting_down(glue):
    from collections import deque
    glue.r.step()
    glue.console.shutting_down = True
    inbox = deque([('line', 1, request(f'r{i}', 'approve')) for i in range(8)])
    start = len(glue.out)
    glue.console.drain(inbox, glue.r.now, glue.r.mono, max_lines=100)
    replies = glue.of('c_reply', glue.out[start:])
    assert len(replies) == 8 and all(m['reasons'] == ['shutting_down'] for m in replies)
    assert glue.r.state is None and glue.r.kinds() == []


def _open_missions(db):
    import sqlite3
    with sqlite3.connect(db) as conn:
        row = conn.execute('SELECT snapshot FROM events ORDER BY seq DESC LIMIT 1').fetchone()
    if not row:
        return None
    m = json.loads(row[0])
    return m if m['phase'] not in ('cancelled', 'completed', 'unreceived', 'rejected',
                                   'failed') else None


def test_operator_requests_right_after_sigint_leave_no_move_behind(tmp_path, monkeypatch):
    """
    SIGINT, then 0 to 0.1 s later an approve over ROS and over TCP (mock, demo clock).

    Either it is refused (shutting_down), or, if it ran before the signal was seen,
    a cancel for its goal went out: no move is left without a cancel. Odd runs send
    the ROS approve first and the signal 0 to 0.1 s later (an approve already
    running when the signal comes). MISSION_SHUTDOWN_RUNS sets the runs (default 4).
    """
    pytest.importorskip('rclpy')
    pytest.importorskip('project_robot_interfaces.msg')
    import os
    import signal
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    runs = int(os.environ.get('MISSION_SHUTDOWN_RUNS', '4'))
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    outcomes = []
    for n in range(runs):
        run_dir = tmp_path / f'run{n}'
        run_dir.mkdir()
        delay = 0.1 * (n // 2) / max(1, runs // 2 - 1)
        approve_first = n % 2 == 1
        ctx = Context()
        rclpy.init(context=ctx, domain_id=96)
        probe = rclpy.create_node('shutdown_probe', context=ctx)
        executor = SingleThreadedExecutor(context=ctx)
        executor.add_node(probe)
        commands = []
        probe.create_subscription(String, '/mission_demo/command',
                                  lambda m: commands.append(json.loads(m.data)), 50)
        approve = probe.create_client(Trigger, '/mission_demo/approve')
        try:
            with mock_stack(run_dir, 96) as (port, node, _):
                d = DClient(port)
                d.wait(lambda m: m['type'] == 'state' and m['a_ready'], 20)
                assert approve.wait_for_service(timeout_sec=10)
                time.sleep(1.0)                      # frames and heartbeats flowing
                if approve_first:
                    future = approve.call_async(Trigger.Request())
                    executor.spin_once(timeout_sec=0)
                    time.sleep(delay)
                    node.send_signal(signal.SIGINT)
                    tcp = 'not sent'
                else:
                    node.send_signal(signal.SIGINT)
                    time.sleep(delay)
                    try:
                        d.client.send(request('SHUT-1', 'approve') + b'\n')
                        tcp = 'sent'
                    except OSError:
                        tcp = 'closed'
                    future = approve.call_async(Trigger.Request())
                end = time.monotonic() + 3
                while time.monotonic() < end and not future.done():
                    executor.spin_once(timeout_sec=0.05)
                try:
                    d.wait(lambda m: m.get('request_id') == 'SHUT-1', 1)
                except (AssertionError, EOFError, ConnectionError, OSError):
                    pass
                code = node.wait(timeout=10)
                end = time.monotonic() + 0.5
                while time.monotonic() < end:
                    executor.spin_once(timeout_sec=0.05)
                reply = next((m for m in d.seen if m.get('request_id') == 'SHUT-1'), None)
                ros = future.result() if future.done() else None
                moves = {c['goal'] for c in commands if c['kind'] == 'move'}
                cancels = {c['goal'] for c in commands if c['kind'] == 'cancel'}
                outcomes.append({
                    'delay': round(delay, 3), 'approve_first': approve_first, 'exit': code,
                    'cancels': sorted(cancels),
                    'ros': (ros.success, ros.message) if ros else None,
                    'tcp': tcp if reply is None else (reply['type'], reply.get('reasons')),
                    'moves_left': sorted(moves - cancels),
                    'open': _open_missions(run_dir / 'm.db')})
        finally:
            executor.shutdown()
            probe.destroy_node()
            rclpy.try_shutdown(context=ctx)
    for o in outcomes:
        assert o['exit'] == 0, outcomes
        assert o['moves_left'] == [], outcomes
        if o['ros'] and o['ros'][0] is False:
            assert o['ros'][1] in ('refused: shutting_down',) or 'refused' in o['ros'][1]
        if isinstance(o['tcp'], tuple) and o['tcp'][0] == 'c_reply':
            assert o['tcp'][1] in ([], ['shutting_down']), outcomes
    print(json.dumps(outcomes, default=str))


# A stand-in for A outside mock: RobotStatus, /odom and a Nav2 action server that never
# ends a goal. Commands on /fake_a/ctl: 'stop' (zero odometry), 'restart' (new session),
# 'mute' (no odometry).
_FAKE_A = """
import sys
import rclpy
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from project_robot_interfaces.msg import RobotStatus
from rclpy.action import ActionServer, CancelResponse
from std_msgs.msg import String
rclpy.init(args=sys.argv)
node = rclpy.create_node('fake_a')
state = {'session': 'a1', 'vx': 0.0, 'mute': False}
status = node.create_publisher(RobotStatus, '/robot/status', 10)
odom = node.create_publisher(Odometry, '/odom', 10)


async def execute(handle):
    state['vx'] = 0.2
    await rclpy.task.Future()


def on_ctl(msg):
    if msg.data == 'restart':
        state['session'] = 'a2'
    elif msg.data == 'stop':
        state['vx'] = 0.0
    elif msg.data == 'mute':
        state['mute'] = True


def tick():
    s = RobotStatus(session=state['session'], pose_valid=True, battery_percent=80.0)
    s.header.stamp = node.get_clock().now().to_msg()
    status.publish(s)
    if not state['mute']:
        o = Odometry()
        o.twist.twist.linear.x = state['vx']
        odom.publish(o)


server = ActionServer(node, NavigateToPose, '/navigate_to_pose', execute,
                      cancel_callback=lambda handle: CancelResponse.REJECT)
node.create_subscription(String, '/fake_a/ctl', on_ctl, 10)
node.create_timer(0.05, tick)
rclpy.spin(node)
"""


@pytest.mark.parametrize('ctl,domain', [('stop', 99), ('mute', 100)])
def test_node_refuses_close_on_site_while_the_robot_moves(tmp_path, ctl, domain):
    """Over ROS and TCP, env=gazebo with a stand-in A: no simulator, no real robot."""
    pytest.importorskip('nav2_msgs.action')
    pytest.importorskip('project_robot_interfaces.msg')
    import os
    import subprocess
    import sys
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import String
    from std_srvs.srv import SetBool
    from test_mission_node import GAZEBO
    with socket.socket() as probe:
        probe.bind(('127.0.0.1', 0))
        port = probe.getsockname()[1]
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain),
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', PYTHONUNBUFFERED='1')
    params = [*GAZEBO, ('db_path', tmp_path / 'm.db'), ('d_tcp_enable', True),
              ('d_tcp_port', port)]
    args = []
    for name, value in params:
        args += ['-p', f'{name}:=' + (json.dumps(value) if isinstance(value, (list, bool))
                                      else str(value))]
    run = [sys.executable, '-c']
    log = open(tmp_path / 'node.log', 'w')
    clock = ['from robot_mission.mock_a import main; main()', '--ros-args',
             '-p', 'publish_clock:=true', *DEMO_CLOCK]
    procs = [subprocess.Popen(run + cmd, env=env, stdout=log, stderr=subprocess.STDOUT)
             for cmd in (clock, [_FRAMES, '--ros-args', *DEMO_CLOCK],
                         [_FAKE_A, '--ros-args', *DEMO_CLOCK],
                         ['from robot_mission.mission_node import main; main()',
                          '--ros-args', *args, *DEMO_CLOCK])]
    ctx = Context()
    rclpy.init(context=ctx, domain_id=domain)
    node = rclpy.create_node('close_probe', context=ctx)
    executor = SingleThreadedExecutor(context=ctx)
    executor.add_node(node)
    pub = node.create_publisher(String, '/fake_a/ctl', 10)
    close = node.create_client(SetBool, '/mission_demo/close_on_site')
    try:
        d = DClient(port)
        end = time.monotonic() + 30
        while not (reply := d.request('approve')).get('accepted'):
            assert time.monotonic() < end, reply
            time.sleep(0.5)
        mid = reply['mission_id']
        d.wait(lambda m: m['type'] == 'state' and m['phase'] == 'moving', 10)
        assert close.wait_for_service(timeout_sec=10)
        end = time.monotonic() + 20
        while True:
            # Sent again until it works: the stand-in may subscribe later than this.
            # wait() also keeps the link alive with pings meanwhile.
            pub.publish(String(data='restart'))
            try:
                s = d.wait(lambda m: m['type'] == 'state' and m['recovering'], 1)
                break
            except AssertionError:
                assert time.monotonic() < end
        assert s['reason'] == 'robot_session_changed' and s['a_session_changed']
        reply = d.request('close_on_site', mid, on_site_confirmed=True)
        assert not reply['accepted'] and reply['reasons'] == ['robot_moving'], reply
        future = close.call_async(SetBool.Request(data=True))
        executor.spin_until_future_complete(future, timeout_sec=5)
        assert future.result().message == 'refused: robot_moving'
        pub.publish(String(data=ctl))
        end = time.monotonic() + 10
        while not (reply := d.request('close_on_site', mid,
                                      on_site_confirmed=True))['accepted']:
            assert reply['reasons'] == ['robot_moving'] and time.monotonic() < end, reply
            pub.publish(String(data=ctl))
            time.sleep(0.2)
        d.wait(lambda m: m['type'] == 'state' and m['state'] == 'CANCELED', 10)
        d.client.close()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown(context=ctx)
        for p in reversed(procs):
            p.terminate()
        for p in procs:
            try:
                p.wait(timeout=10)
            except subprocess.TimeoutExpired:
                p.kill()
        log.close()


# Auto mode and approval holds over the link ------------------------------------

def test_auto_on_and_off_over_the_link(glue):
    r = glue.r
    r.step(confirmed=0)
    assert not {'auto_on', 'auto_off'} & set(d_link.NOT_IMPLEMENTED)
    first = glue.send(request('a1', 'auto_on'))
    assert first[0]['accepted'] and first[0]['reasons'] == []
    state = glue.of('state', glue.step())[-1]
    assert state['auto_mode'] is True and state['auto_off_reasons'] == []
    r.step()
    assert r.kinds() == ['move']
    r.step()
    out = glue.step()
    assert glue.of('a_result', out) == []
    assert glue.of('state', out)[-1]['auto_hold_reasons'] == ['active_mission']
    # About the whole system: no mission_mismatch while a mission is open.
    assert glue.send(request('a2', 'auto_off'))[0]['accepted']
    assert glue.send(request('a1', 'auto_on')) == first         # resent: not run again
    state = glue.of('state', glue.step())[-1]
    assert state['auto_mode'] is False and state['auto_off_reasons'] == ['operator_off']
    assert r.kinds() == ['move'] and r.state.phase == 'sent'    # the mission goes on


def test_holds_use_the_fields_of_the_d_mock(glue):
    r = glue.r
    r.step()
    item, = glue.of('holds', glue.step())[-1]['items']
    assert set(item) == {'hold_id', 'mission_id', 'target_key', 'ppe', 'reason',
                         'reason_text', 'candidates', 'robot_id', 'since', 'source'}
    assert item['target_key'] == 'fake_cctv_0/s0/1' and item['reason'] == 'auto_off'
    assert abs(item['since'] - time.time()) < 5
    r.step()
    assert glue.of('holds', glue.step()) == []                  # unchanged: not sent again
    [reply] = glue.send(line(request_id='h1', kind='approve', hold_id='hold-gone'))
    assert not reply['accepted'] and reply['reasons'] == ['hold_mismatch'] and r.sent == []
    [reply] = glue.send(line(request_id='h2', kind='approve', hold_id=item['hold_id']))
    assert reply['accepted']
    assert glue.of('holds', glue.step())[-1]['items'] == []


def test_approving_a_flickering_hold_names_the_real_reason(glue):
    r = glue.r
    r.step()
    item, = glue.of('holds', glue.step())[-1]['items']
    r.step(confirmed=0)
    glue.step()
    [reply] = glue.send(line(request_id='f1', kind='approve', hold_id=item['hold_id']))
    assert not reply['accepted'] and reply['reasons'] == ['confirmed_state']
    r.step()
    glue.step()
    [reply] = glue.send(line(request_id='f2', kind='approve', hold_id=item['hold_id']))
    assert reply['accepted'] and r.kinds() == ['move']


# Control characters in what D sends --------------------------------------------

BAD_CHARS = ['\n', '\r', '\x00', '\x1b', '\u2028', '\ud800']


@pytest.mark.parametrize('bad', BAD_CHARS)
@pytest.mark.parametrize('name', ['request_id', 'mission_id', 'hold_id', 'robot_id'])
def test_non_printable_identifiers_are_refused(glue, name, bad):
    r = glue.r
    r.step()
    before = len(r.logs)
    fields = {'request_id': 'r1', 'kind': 'approve', 'operator': 'D-op1'}
    [out] = glue.send(line(**fields | {name: f'x{bad}[INFO] forged'}))
    assert out['type'] == 'error' and out['code'] == 'missing_field'
    assert name in out['detail'] and 'non-printable' in out['detail']
    assert out.get('request_id') == (None if name == 'request_id' else 'r1')
    Protocol.encode(out)                         # can be sent whatever D put in
    assert r.sent == [] and r.logs[before:] == []
    assert not r.bridge.controller.db.execute(
        "SELECT 1 FROM sqlite_master WHERE name='d_requests'").fetchone()


def test_korean_operator_and_multi_line_reason_are_accepted(glue):
    r = glue.r
    r.step()
    [out] = glue.send(line(request_id='요청-1', kind='approve', operator='홍길동 (관제 1)',
                           args={'reason': '현장 확인\n이상 없음\x1b'}))
    assert out['accepted']
    assert ('operator request kind=approve request_id=요청-1 operator=홍길동 (관제 1)'
            in r.logs)
    assert all(text.isprintable() for text in r.logs)
    assert not any('현장 확인' in text for text in r.logs)


@pytest.mark.parametrize('odd', ['\n', '\t', '\u00a0', '\u3000', '\u200b', '\ud800'])
@pytest.mark.parametrize('form', ['{}', '홍{}길동'])
def test_an_odd_operator_name_never_stops_a_request(glue, odd, form):
    r = glue.r
    name = form.format(odd)
    r.step()
    [out] = glue.send(line(request_id='r1', kind='approve', operator=name))
    assert out['accepted'] and r.kinds() == ['move']
    r.reply('accepted')
    [out] = glue.send(line(request_id='r2', kind='cancel', mission_id=glue.mid,
                           operator=name))
    assert out['accepted'] and r.kinds()[-1] == 'cancel'
    for rid, kind in (('r3', 'auto_on'), ('r4', 'auto_off')):
        [out] = glue.send(line(request_id=rid, kind=kind, operator=name))
        assert out['type'] == 'c_reply' and 'operator_required' not in out['reasons']
    assert out['accepted']                       # auto_off
    r.reply('canceled')
    r.reply('stopped')
    r.step()
    glue.step()
    assert r.state.phase == 'cancelled'
    for msg in glue.out:
        raw = Protocol.encode(msg)
        assert raw.count(b'\n') == 1 and json.loads(raw) == msg
    json.dumps(r.bridge.mission_state(r.now, r.mono)).encode()     # the state topic
    assert all(text.isprintable() for text in r.logs)
    assert sum('request_id=r2 ' in text for text in r.logs) == 1
    rows = r.bridge.controller.db.execute('SELECT data FROM d_requests').fetchall()
    assert [json.loads(d)['operator'] for d, in rows] == [name] * 4


def test_a_blank_operator_can_still_close_on_site(glue):
    r = glue.r
    r.step()
    assert glue.send(request('r1', 'approve'))[0]['accepted']
    [out] = glue.send(line(request_id='r2', kind='close_on_site', mission_id=glue.mid,
                           operator='\u3000', args={'on_site_confirmed': True}))
    assert 'evidence_required' not in out['reasons']


def test_encode_survives_broken_unicode():
    raw = Protocol.encode({'a': 'x\ud800\udfff한'})
    assert json.loads(raw.decode('utf-8'))['a'].startswith('x') and '한'.encode() in raw


def test_a_long_operator_is_still_refused(glue):
    [out] = glue.send(line(request_id='r1', kind='cancel', operator='x' * 129))
    assert out['code'] == 'missing_field' and 'operator longer' in out['detail']
