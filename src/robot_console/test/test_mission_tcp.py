"""
TcpMissionLink 시험: 가짜 C 서버 스레드에 실제 소켓으로 붙는다 (작업 09 R2~R12).

시간 기한 판정은 가상 시계 시험(test_console_mission_tcp_state)이 맡고, 여기서는
소켓·스레드 동작을 짧은 실제 시간 안에서 확인한다. 끝나면 남은 스레드가 없어야 한다.
"""
import socket
import threading
import time

from fake_c_server import FakeCServer
import pytest
from robot_console.console_state import (
    apply_link_event, InputMonitor, LINK_NEVER, LINK_OK, LINK_STALE, RequestTracker,
    STAGE_A_CONFIRMED, STAGE_C_DONE, STAGE_C_REJECTED, STAGE_C_RESTARTED, STAGE_NOT_SENT,
    STAGE_REQUESTED)
from robot_console.mission_protocol import MAX_LINE
from robot_console.mission_tcp import TcpMissionLink

WALL = 1_800_000_000.0


def wait_for(cond, timeout=3.0):
    """cond()가 참이 될 때까지 기다린다. 시간 안에 안 되면 거짓."""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.01)
    return cond()


def free_port():
    """지금 아무도 듣지 않는 포트."""
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


class Console:
    """노드 tick과 같은 순서로 연결부 사건을 반영하는 ROS 없는 대역."""

    def __init__(self, link):
        self.link = link
        self.tracker = RequestTracker(3.0, 10.0)
        self.shared = InputMonitor({'mission': ('C 임무', 5.0)})
        self.logs = []
        self.events = []

    def _state(self, value, now, wall):
        self.shared.received('mission', now, wall, value)

    def tick(self):
        """사건을 꺼내 반영한다 (노드 tick과 같은 함수)."""
        now = time.monotonic()
        for event in self.link.poll(now):
            self.events.append(event)
            self.logs += apply_link_event(event, self.tracker, self.link, now, WALL,
                                          self._state, self.shared)
        self.tracker.tick(now)

    def until(self, cond, timeout=3.0):
        """tick을 돌리며 cond()를 기다린다."""
        def step():
            self.tick()
            return cond()
        return wait_for(step, timeout)

    def submit(self, kind, mission_id='M1', robot_id='r1', hold_id=None):
        """노드 submit과 같은 순서: 기록 → 보내기 → 못 보내면 보내지 않음으로 끝냄."""
        req = self.tracker.new(kind, mission_id, 'D', time.monotonic(), WALL, robot_id, hold_id)
        if not self.link.submit(req, time.monotonic()):
            self.tracker.not_sent(req.request_id)
        return req


@pytest.fixture
def server():
    srv = FakeCServer()
    yield srv
    srv.stop()


@pytest.fixture
def make_link():
    links = []

    def make(port, **kw):
        link = TcpMissionLink('127.0.0.1', port, kw.pop('reconnect_sec', 0.05),
                              kw.pop('ping_sec', 0.3), **kw)
        links.append(link)
        link.start()
        return link
    yield make
    for link in links:
        assert link.close(2.0), '연결 스레드가 끝나지 않음'


@pytest.fixture(autouse=True)
def no_threads_left():
    """시험이 끝나면 mission_tcp 스레드가 남지 않는다 (R4)."""
    yield
    assert wait_for(lambda: not [t for t in threading.enumerate()
                                 if t.name == 'mission_tcp'], 2.0)


def connected(console, server):
    """hello까지 받아 요청을 보낼 수 있는 상태가 되길 기다린다."""
    return console.until(lambda: console.link.view()['status'] == 'connected')


# ------------------------------------------------------------------ 수신

def test_state_received_only_when_state_arrives(server, make_link):
    """연결·hello만으로는 「수신 전」, state 전문을 받아야 정상 (R6)."""
    c = Console(make_link(server.port))
    assert connected(c, server)
    assert c.shared.status('mission', time.monotonic()) == LINK_NEVER
    assert c.link.view()['env'] == 'mock' and c.link.view()['run_id'] == 'run-1'
    server.send({'type': 'state', 'state': 'IDLE', 'mission_id': 'M1', 'auto_mode': False,
                 'extra_from_c': 1})
    assert c.until(lambda: c.shared.status('mission', time.monotonic()) == LINK_OK)
    value = c.shared.view(time.monotonic())['mission']['value']
    assert value['state'] == 'IDLE' and value['extra_from_c'] == 1 and 'v' not in value


def test_socket_close_makes_stale_at_once(server, make_link):
    """소켓이 닫히면 기한 안이어도 바로 단절, 다시 붙어도 첫 state 전까지 단절 (R6)."""
    c = Console(make_link(server.port))
    assert connected(c, server)
    server.send({'type': 'state', 'state': 'IDLE'})
    assert c.until(lambda: c.shared.status('mission', time.monotonic()) == LINK_OK)
    server.drop()
    assert c.until(lambda: c.shared.status('mission', time.monotonic()) == LINK_STALE, 1.0)
    assert c.until(lambda: server.connected() and c.link.view()['status'] == 'connected')
    assert c.shared.status('mission', time.monotonic()) == LINK_STALE
    server.send({'type': 'state', 'state': 'IDLE'})
    assert c.until(lambda: c.shared.status('mission', time.monotonic()) == LINK_OK)


def test_state_deadline_without_close():
    """연결돼 있어도 state가 기한 넘게 없으면 단절 (기한 판정은 InputMonitor)."""
    mon = InputMonitor({'mission': ('C 임무', 5.0)})
    mon.received('mission', 0.0, WALL, {})
    assert mon.status('mission', 5.0) == LINK_OK and mon.status('mission', 5.01) == LINK_STALE


def test_bad_lines_dropped_and_counted(server, make_link):
    """JSON 오류·v 불일치·UTF-8 아님·64 KiB 초과 줄은 버리고 센다. 다음 줄은 정상 처리 (R2)."""
    c = Console(make_link(server.port))
    assert connected(c, server)
    server.send_raw(b'{"v":1,"type":\n')
    server.send_raw(b'{"v":2,"type":"state","state":"X"}\n')
    server.send_raw(b'\xff\xfe\n')
    server.send_raw(b'{"v":1,"type":"state","pad":"' + b'a' * (MAX_LINE + 10) + b'"}\n')
    server.send_raw(b'{"v":1,"type":"future_type"}\n')
    server.send({'type': 'state', 'state': 'IDLE'})
    assert c.until(lambda: c.shared.status('mission', time.monotonic()) == LINK_OK)
    view = c.link.view()
    assert view['dropped_lines'] == 4 and view['ignored_types'] == 1
    assert c.shared.view(time.monotonic())['mission']['value']['state'] == 'IDLE'


def test_same_drop_reason_logged_once(server, make_link):
    """같은 이유로 이어서 버리면 로그는 한 번, 수는 모두 센다 (R2)."""
    c = Console(make_link(server.port))
    assert connected(c, server)
    for _ in range(3):
        server.send_raw(b'not json\n')
    assert c.until(lambda: c.link.view()['dropped_lines'] == 3)
    c.tick()
    assert sum('C 전문 버림' in text for _, text in c.logs) == 1


# ------------------------------------------------------------------ 요청

def _reply(accepted=True, a_ok=True, reasons=(), a_detail='done'):
    def reply(msg):
        out = [{'type': 'c_reply', 'request_id': msg['request_id'], 'kind': msg['kind'],
                'accepted': accepted, 'reasons': list(reasons), 'reason': ','.join(reasons),
                'mission_id': msg.get('mission_id', ''), 'detail': ''}]
        if accepted and msg['kind'] in ('approve', 'cancel'):
            out.append({'type': 'a_result', 'request_id': msg['request_id'],
                        'kind': msg['kind'], 'ok': a_ok, 'detail': a_detail})
        return out
    return reply


def test_approve_c_reply_then_a_result():
    """승인 요청 → c_reply → a_result, 보낸 전문에 hold_id·mission_id ""·v·sent_ms (R8·R9)."""
    srv = FakeCServer(auto_reply=_reply())
    link = TcpMissionLink('127.0.0.1', srv.port, 0.05, 0.3)
    link.start()
    try:
        c = Console(link)
        assert connected(c, srv)
        r = c.submit('approve', mission_id='', robot_id=None, hold_id='H-7')
        assert c.until(lambda: r.stage == STAGE_A_CONFIRMED)
        sent = srv.received('request')[0]
        assert sent['hold_id'] == 'H-7' and sent['mission_id'] == ''
        assert sent['v'] == 1 and isinstance(sent['sent_ms'], int)
        assert sent['request_id'] == r.request_id and sent['args'] == {}
    finally:
        assert link.close()
        srv.stop()


def test_reject_and_a_fail():
    """C 거부는 사유와 함께, A 실패는 실패로 남는다."""
    for reply, check in ((_reply(accepted=False, reasons=('robot_moving',)),
                          lambda r: r.stage == STAGE_C_REJECTED
                          and r.c_reasons == ['robot_moving']),
                         (_reply(a_ok=False, a_detail='aborted'),
                          lambda r: r.stage == 'a_failed' and r.a_detail == 'aborted')):
        srv = FakeCServer(auto_reply=reply)
        link = TcpMissionLink('127.0.0.1', srv.port, 0.05, 0.3)
        link.start()
        try:
            c = Console(link)
            assert connected(c, srv)
            r = c.submit('cancel')
            assert c.until(lambda: check(r))
        finally:
            assert link.close()
            srv.stop()


def test_no_a_kind_pickup():
    """pickup은 C 수락에서 끝난다 (R10)."""
    srv = FakeCServer(auto_reply=_reply())
    link = TcpMissionLink('127.0.0.1', srv.port, 0.05, 0.3)
    link.start()
    try:
        c = Console(link)
        assert connected(c, srv)
        r = c.submit('pickup')
        assert c.until(lambda: r.stage == STAGE_C_DONE)
        assert srv.received('request')[0]['mission_id'] == 'M1'
    finally:
        assert link.close()
        srv.stop()


def test_no_a_result_event(server, make_link):
    """a_result no_a_result는 cause와 함께 「확인 안 됨」이다."""
    c = Console(make_link(server.port))
    assert connected(c, server)
    r = c.submit('cancel')
    assert wait_for(lambda: server.received('request'))
    server.send({'type': 'c_reply', 'request_id': r.request_id, 'accepted': True})
    server.send({'type': 'a_result', 'request_id': r.request_id, 'ok': False,
                 'detail': 'no_a_result', 'cause': 'timeout'})
    assert c.until(lambda: r.a_cause == 'timeout')
    assert r.stage == 'no_a_reply'


def test_error_with_and_without_request_id(server, make_link):
    """request_id 있는 error는 그 요청의 거부, 없으면 연결 상태의 C 오류 목록과 로그 (R12)."""
    c = Console(make_link(server.port))
    assert connected(c, server)
    r = c.submit('cancel')
    assert wait_for(lambda: server.received('request'))
    server.send({'type': 'error', 'request_id': r.request_id, 'code': 'missing_field',
                 'detail': 'mission_id'})
    server.send({'type': 'error', 'code': 'bad_frame', 'detail': '깨진 줄'})
    assert c.until(lambda: r.stage == STAGE_C_REJECTED and c.link.view()['c_errors'])
    assert r.c_reasons == ['missing_field']
    assert c.link.view()['c_errors'][0]['code'] == 'bad_frame'
    assert any('bad_frame' in text for _, text in c.logs)


def test_shutting_down_reject_not_retried(server, make_link):
    """shutting_down 거부는 「C 종료 중」, 자동으로 다시 보내지 않는다 (R12)."""
    c = Console(make_link(server.port))
    assert connected(c, server)
    r = c.submit('cancel')
    assert wait_for(lambda: server.received('request'))
    server.send({'type': 'c_reply', 'request_id': r.request_id, 'accepted': False,
                 'reasons': ['shutting_down'], 'reason': 'shutting_down'})
    assert c.until(lambda: r.stage == STAGE_C_REJECTED)
    assert '임무 서버 종료 중' in r.view()['stage_label']
    server.drop()
    assert c.until(lambda: c.link.view()['status'] == 'connected' and server.connected())
    c.until(lambda: False, 0.3)
    assert len(server.received('request')) == 1


def test_busy_status_and_keep_reconnecting(server, make_link):
    """다른 연결이 있으면 busy를 보이고 계속 다시 접속한다. 로그는 바뀔 때만 (R4)."""
    other = socket.create_connection(('127.0.0.1', server.port))
    try:
        assert wait_for(server.connected)
        c = Console(make_link(server.port))
        assert c.until(lambda: server.busy_sent >= 3)
        assert c.link.view()['status'] == 'busy'
        assert sum('사용 중' in text for _, text in c.logs) == 1
    finally:
        other.close()
    assert c.until(lambda: c.link.view()['status'] == 'connected', 3.0)


# ------------------------------------------------------------------ 재전송 (R11)

def test_resend_same_run_once_over_socket(server, make_link):
    """같은 run_id로 다시 붙으면 답 못 받은 요청을 같은 ID로 정확히 한 번 다시 보낸다."""
    c = Console(make_link(server.port))
    assert connected(c, server)
    r = c.submit('approve', mission_id='', robot_id=None, hold_id='H-1')
    assert wait_for(lambda: server.received('request'))
    server.drop()
    assert c.until(lambda: len(server.received('request')) == 2)
    server.drop()
    assert c.until(lambda: server.connected() and c.link.view()['status'] == 'connected')
    c.until(lambda: False, 0.3)
    sent = server.received('request')
    assert [m['request_id'] for m in sent] == [r.request_id, r.request_id]
    assert r.stage == STAGE_REQUESTED and r.resent


def test_restart_resends_only_cancel_over_socket(server, make_link):
    """run_id가 바뀌면 cancel만 다시 보내고 approve는 다시 보내지 않는다 (R11 ②)."""
    c = Console(make_link(server.port))
    assert connected(c, server)
    approve = c.submit('approve', mission_id='', robot_id=None, hold_id='H-1')
    cancel = c.submit('cancel')
    assert wait_for(lambda: len(server.received('request')) == 2)
    server.run_id = 'run-2'
    server.drop()
    assert c.until(lambda: approve.stage == STAGE_C_RESTARTED)
    assert c.until(lambda: len(server.received('request')) == 3)
    c.until(lambda: False, 0.3)
    assert [m['kind'] for m in server.received('request')] == ['approve', 'cancel', 'cancel']
    assert cancel.resent and c.link.view()['restart_wall'] is not None


def test_request_while_disconnected_is_never_sent(make_link):
    """연결이 없을 때 누른 요청은 보내지 않음으로 끝나고 나중에 붙어도 보내지 않는다 (R11 ③)."""
    port = free_port()
    c = Console(make_link(port))
    r = c.submit('cancel')
    assert r.stage == STAGE_NOT_SENT
    srv = FakeCServer(port=port)
    try:
        assert connected(c, srv)
        c.until(lambda: False, 0.3)
        assert srv.received('request') == []
    finally:
        srv.stop()


def test_late_reply_after_unconfirmed(server, make_link):
    """「확인 안 됨」 뒤 늦은 C 응답은 반영하되 늦음 표시 (기존 규칙 유지)."""
    c = Console(make_link(server.port))
    c.tracker.c_reply_timeout = 0.1
    assert connected(c, server)
    r = c.submit('cancel')
    assert c.until(lambda: r.stage == 'no_c_reply')
    server.send({'type': 'c_reply', 'request_id': r.request_id, 'accepted': True})
    assert c.until(lambda: r.late == ['c'])


# ------------------------------------------------------------------ holds (R7)

def test_holds_none_until_first_holds_then_list(server, make_link):
    """첫 holds 전·끊긴 뒤는 None(C 제공 안 됨), items []는 빈 목록 (R7)."""
    c = Console(make_link(server.port))
    assert connected(c, server)
    assert c.link.holds() is None
    server.send({'type': 'holds', 'items': [], 'implemented': True})
    assert wait_for(lambda: c.link.holds() == [])
    server.send({'type': 'holds', 'implemented': True,
                 'items': [{'hold_id': 'H-1', 'mission_id': '', 'since': 1.5, 'new': 'x'}]})
    assert wait_for(lambda: c.link.holds() and c.link.holds()[0]['hold_id'] == 'H-1')
    item = c.link.holds()[0]
    assert item['new'] == 'x' and item['target_key'] is None and item['since'] == 1.5
    server.drop()
    assert wait_for(lambda: c.link.holds() is None)


# ------------------------------------------------------------------ 연결·tick (R3·R4)

def test_tick_does_not_block_while_refused(make_link):
    """접속이 거부되는 동안 poll·submit·view는 막히지 않는다 (R3)."""
    c = Console(make_link(free_port()))
    worst = 0.0
    for _ in range(30):
        t0 = time.monotonic()
        c.tick()
        c.link.view()
        c.submit('cancel')
        worst = max(worst, time.monotonic() - t0)
        time.sleep(0.01)
    assert worst < 0.05
    assert c.link.view()['status'] == 'reconnecting'


def test_ping_interval(server, make_link):
    """요청이 없으면 ping_sec마다 ping을 보낸다 (C 5 s 무수신 종료 방지, R4)."""
    c = Console(make_link(server.port, ping_sec=0.1))
    assert connected(c, server)
    time.sleep(0.55)
    pings = len(server.received('ping'))
    assert 3 <= pings <= 7


def test_close_leaves_no_thread_and_socket(server):
    """닫은 뒤 스레드가 끝나고 서버 쪽 연결도 끊긴다 (R4)."""
    link = TcpMissionLink('127.0.0.1', server.port, 0.05, 0.3)
    link.start()
    assert wait_for(server.connected)
    assert link.close(2.0)
    assert wait_for(lambda: not server.connected())


def test_bad_settings_rejected():
    """간격이 0 이하이면 만들지 않는다."""
    with pytest.raises(ValueError):
        TcpMissionLink('127.0.0.1', 1, 0, 1)
    with pytest.raises(ValueError):
        TcpMissionLink('127.0.0.1', 1, 1, -1)
