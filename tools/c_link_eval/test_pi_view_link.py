"""
pi_view_link.ViewLink 시험: D 의 실제 TCP 연결부로 붙어 hello·idle 상태와 읽기 전용을 본다.

이 PC 의 127.0.0.1:18765 만 쓴다 (ROS·Pi·원격 접속 없음). 포트와 event 내용은 C 임의, 다른 파트 미합의.
"""
import json
from pathlib import Path
import socket
import sys
import time

import pytest

ROOT = Path(__file__).resolve().parents[2]
for path in ('src/robot_mission', 'src/robot_console', 'tools/c_link_eval'):
    sys.path.insert(0, str(ROOT / path))

from pi_view_link import ViewLink                                      # noqa: E402
from robot_console.mission_tcp import ST_CONNECTED, TcpMissionLink     # noqa: E402
from robot_mission import d_link                                       # noqa: E402

HOST, PORT = '127.0.0.1', 18765
WAIT_SEC = 5.0
# OnboardControl.update 가 돌려주는 dict 와 같은 필드. 임무도 대기점 확인도 없는 관찰 상태다
EVENT = {'mission_id': '', 'phase': '', 'at_base': False, 'cctv_ok': True, 'candidate_id': '',
         'internet_ok': True, 'api': 'unavailable', 'local': 'unavailable',
         'api_reason': '', 'local_reason': '', 'action': 'hold', 'reason': '출동 차단'}


@pytest.fixture
def view():
    link = ViewLink()
    try:
        yield link
    finally:
        link.close()


def pump(view, done, event=EVENT):
    """노드처럼 update 를 0.05 초마다 부르며 done() 이 참 값을 줄 때까지 기다린다."""
    end = time.monotonic() + WAIT_SEC
    while time.monotonic() < end:
        view.update(dict(event), time.time_ns())
        found = done()
        if found:
            return found
        time.sleep(0.05)
    pytest.fail(f'{WAIT_SEC} s 안에 기다린 전문이 오지 않음')


class Client:
    """줄 단위 JSON 을 그대로 주고받는 접속 하나. 받은 전문은 messages 에 순서대로 쌓인다."""

    def __init__(self):
        self.sock = socket.create_connection((HOST, PORT), 2.0)
        self.sock.settimeout(0.02)
        self.buffer, self.messages, self.closed = b'', [], False

    def read(self):
        """지금 와 있는 것만 읽는다."""
        try:
            while not self.closed:
                data = self.sock.recv(65536)
                self.closed = not data
                self.buffer += data
        except socket.timeout:
            pass
        except ConnectionError:
            self.closed = True
        *lines, self.buffer = self.buffer.split(b'\n')
        self.messages += [json.loads(line) for line in lines]
        return self.messages

    def of(self, kind):
        return [m for m in self.read() if m['type'] == kind]

    def send(self, **fields):
        msg = {'v': d_link.PROTOCOL_VERSION, 'sent_ms': time.time_ns() // 1_000_000, **fields}
        self.sock.sendall(json.dumps(msg).encode() + b'\n')


@pytest.fixture
def client(view):
    c = Client()
    try:
        yield c
    finally:
        c.sock.close()


def assert_idle(state):
    """임무 없음: D 화면이 진행 중인 임무나 목표로 보일 값이 하나도 없다."""
    assert state['state'] == d_link.public_state('idle') and state['phase'] == 'idle'
    assert state['mission_id'] == '' and state['goal'] is None
    assert state['auto_mode'] is False and state['a_ready'] is False
    assert state['received'] is False and state['cancel_sent'] is False


def test_hello_comes_first_then_idle_state(view, client):
    pump(view, lambda: client.of('state'))
    hello = client.messages[0]
    assert hello['type'] == 'hello' and hello['v'] == d_link.PROTOCOL_VERSION
    assert hello['server'] == d_link.SERVER_NAME
    assert isinstance(hello['run_id'], str) and hello['run_id']
    assert_idle(client.of('state')[0])


def test_the_real_d_client_connects_and_sees_idle(view):
    """D 의 연결부(mission_link: tcp)를 고치지 않고 그대로 붙인다."""
    d = TcpMissionLink(HOST, PORT, reconnect_sec=0.1, ping_sec=0.2)
    d.start()
    try:
        state = pump(view, d.snapshot)
        assert_idle(state)
        assert d.connected and d.view()['status'] == ST_CONNECTED
        assert d.view()['dropped_lines'] == 0 and d.view()['c_errors'] == []
        assert not d.holds()                 # 승인할 항목이 없다
    finally:
        assert d.close()


def test_state_keeps_coming_while_nothing_changes(view, client):
    """D 는 state 를 C 의 생존 신호로 쓴다."""
    states = pump(view, lambda: len(client.of('state')) >= 3 and client.of('state'))
    for state in states:
        assert_idle(state)
    sent = [s['sent_ms'] for s in states]
    assert sent == sorted(sent)


@pytest.mark.parametrize('kind', d_link.KINDS + d_link.NOT_IMPLEMENTED)
def test_every_request_is_refused_and_changes_nothing(view, client, kind):
    pump(view, lambda: client.of('state'))
    rid = 'view-' + kind
    args = {'on_site_confirmed': True} if kind == 'close_on_site' else {}
    client.send(type='request', request_id=rid, kind=kind, mission_id=None,
                operator='test', args=args)

    def answers():
        return [m for m in client.of('c_reply') + client.of('error')
                if m.get('request_id') == rid]

    answer = pump(view, answers)[0]
    # c_reply 의 거부든 error 든 된다. 받아들였다는 답만 없으면 된다
    assert answer['type'] == 'error' or answer['accepted'] is False
    seen = len(client.of('state'))
    pump(view, lambda: len(client.of('state')) > seen)
    assert_idle(client.of('state')[-1])
    assert client.of('a_result') == []


def test_an_event_that_looks_like_a_mission_is_not_shown_as_a_goal(view, client):
    """판단 dict 에 조치가 있어도 읽기 전용 연결이 목표나 승인 항목을 만들지 않는다."""
    event = {**EVENT, 'internet_ok': False, 'action': 'operator_needed', 'reason': '상실'}
    pump(view, lambda: len(client.of('state')) >= 2, event)
    assert_idle(client.of('state')[-1])
    assert all(m['items'] == [] for m in client.of('holds'))


def test_it_listens_on_loopback_only(view):
    port = f'{PORT:04X}'
    found = []
    for table in ('/proc/net/tcp', '/proc/net/tcp6'):
        if not Path(table).exists():
            continue
        for row in Path(table).read_text().splitlines()[1:]:
            local, state = row.split()[1], row.split()[3]
            if state == '0A' and local.endswith(':' + port):     # 0A: LISTEN
                found.append(local)
    assert found == ['0100007F:' + port]                         # 127.0.0.1


def test_close_ends_the_connection_and_frees_the_port():
    link = ViewLink()
    try:
        client = Client()
        pump(link, lambda: client.of('hello'))
    finally:
        link.close()
    end = time.monotonic() + WAIT_SEC
    while not client.closed and time.monotonic() < end:
        client.read()
    client.sock.close()
    assert client.closed
    with pytest.raises(ConnectionRefusedError):
        socket.create_connection((HOST, PORT), 2.0)
    ViewLink().close()                       # 같은 포트를 다시 열 수 있다
