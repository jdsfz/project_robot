"""
d_tcp_client.py 시험. 가짜 C 서버(스레드)로 전문을 주고받는다. ROS 없이 돈다.

전문은 협업요청 C-D1.6의 C 제안(D 미합의) 기준이다.
"""

import json
import pathlib
import socket
import sys
import threading
import time

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

import d_tcp_client as dc  # noqa: E402


class FakeServer:
    """요청마다 c_reply를, approve·cancel에는 a_result도 보낸다. 같은 request_id는 처음 답."""

    def __init__(self):
        self.srv = socket.socket()
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(('127.0.0.1', 0))
        self.srv.listen(1)
        self.port = self.srv.getsockname()[1]
        self.received = []
        self.answers = {}
        self.conn = None
        self.stop = threading.Event()
        threading.Thread(target=self._run, daemon=True).start()

    def send(self, msg):
        self.conn.sendall((json.dumps({'v': 1, 'sent_ms': 0, **msg}) + '\n').encode())

    def _run(self):
        self.srv.settimeout(0.2)
        while not self.stop.is_set():
            try:
                self.conn, _ = self.srv.accept()
            except socket.timeout:
                continue
            self.send({'type': 'hello', 'server': 'fake', 'env': 'mock', 'run_id': 'r1'})
            self.send({'type': 'state', 'mission_id': '', 'state': 'IDLE', 'phase': 'idle'})
            self.send({'type': 'holds', 'items': []})
            buf = b''
            self.conn.settimeout(0.2)
            while not self.stop.is_set():
                try:
                    chunk = self.conn.recv(4096)
                except socket.timeout:
                    continue
                if not chunk:
                    break
                buf += chunk
                while b'\n' in buf:
                    line, buf = buf.split(b'\n', 1)
                    self._handle(json.loads(line))
            self.conn.close()

    def _handle(self, msg):
        self.received.append(msg)
        if msg['type'] != 'request':
            return
        rid = msg['request_id']
        if rid not in self.answers:
            ok = msg['kind'] != 'manual_handover'  # still without a C path
            out = [{'type': 'c_reply', 'request_id': rid, 'accepted': ok,
                    'reasons': [] if ok else ['not_implemented'],
                    'reason': '' if ok else 'not_implemented'}]
            if ok and msg['kind'] in ('approve', 'cancel'):
                out.append({'type': 'a_result', 'request_id': rid, 'ok': True,
                            'detail': 'goal_accepted'})
            self.answers[rid] = out
        for m in self.answers[rid]:
            self.send(m)

    def close(self):
        self.stop.set()
        self.srv.close()


def wait_for(fn, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        value = fn()
        if value:
            return value
        time.sleep(0.02)
    return fn()


def collect(link, n, timeout=3.0):
    out = []
    end = time.monotonic() + timeout
    while time.monotonic() < end and len(out) < n:
        out += link.poll(0)
        time.sleep(0.02)
    return out


def test_encode_is_one_utf8_line_with_version():
    line = dc.encode({'type': 'ping', 'note': '한글'})
    assert line.endswith(b'\n') and line.count(b'\n') == 1
    data = json.loads(line)
    assert data['v'] == 1 and data['type'] == 'ping' and data['note'] == '한글'
    assert isinstance(data['sent_ms'], int)


def test_request_message_uses_d_request_names():
    req = dc._Request('D-1-1', 'approve', '', 'D-op1', None, 'H-1', {})
    msg = dc.request_message(req)
    assert msg == {'type': 'request', 'request_id': 'D-1-1', 'kind': 'approve',
                   'mission_id': '', 'operator': 'D-op1', 'robot_id': None, 'args': {},
                   'hold_id': 'H-1'}


def test_link_has_d_mission_link_methods():
    for name in ('submit', 'poll', 'snapshot', 'holds'):
        assert callable(getattr(dc.TcpMissionLink, name))


def test_state_holds_and_replies_through_mission_link_methods():
    srv = FakeServer()
    link = dc.TcpMissionLink('127.0.0.1', srv.port, retry_sec=0.1)
    try:
        assert link.wait_connected(3.0)
        assert wait_for(lambda: link.snapshot().get('state') == 'IDLE')
        assert link.snapshot()['source'] == 'tcp'
        assert link.holds() == []
        assert link.hello['env'] == 'mock'
        link.submit(dc._Request('D-1-1', 'approve', operator='D-op1'), 0)
        events = collect(link, 2)
        assert events == [('c', 'D-1-1', True, ''), ('a', 'D-1-1', True, 'goal_accepted')]
        link.submit(dc._Request('D-1-2', 'manual_handover'), 0)
        assert collect(link, 1) == [('c', 'D-1-2', False, 'not_implemented')]
    finally:
        link.close()
        srv.close()


def test_resend_same_request_id_gets_same_answer():
    srv = FakeServer()
    link = dc.TcpMissionLink('127.0.0.1', srv.port, retry_sec=0.1)
    try:
        assert link.wait_connected(3.0)
        req = dc._Request('D-9-1', 'cancel', 'demo-x')
        link.submit(req, 0)
        first = collect(link, 2)
        link.submit(req, 0)
        assert collect(link, 2) == first
        sent = [m for m in srv.received if m['type'] == 'request']
        assert [m['request_id'] for m in sent] == ['D-9-1', 'D-9-1']
    finally:
        link.close()
        srv.close()


def test_client_pings_when_idle():
    srv = FakeServer()
    link = dc.TcpMissionLink('127.0.0.1', srv.port, retry_sec=0.1)
    try:
        assert link.wait_connected(3.0)
        assert wait_for(lambda: any(m['type'] == 'ping' for m in srv.received), 3.0)
        assert link.last_rx_age() is not None
    finally:
        link.close()
        srv.close()


def test_submit_without_server_returns_false_and_reconnects_later():
    probe = socket.socket()
    probe.bind(('127.0.0.1', 0))
    port = probe.getsockname()[1]
    probe.close()
    link = dc.TcpMissionLink('127.0.0.1', port, retry_sec=0.1)
    try:
        assert link.submit(dc._Request('D-0-1', 'cancel'), 0) is False
        assert link.snapshot() == {} and link.poll(0) == []
    finally:
        link.close()


def test_cli_send_prints_c_and_a(capsys):
    srv = FakeServer()
    try:
        code = dc.main(['--port', str(srv.port), 'send', 'approve', '--request-id', 'T-1',
                        '--wait', '3'])
        out = capsys.readouterr().out
        assert code == 0
        assert '"event": "c"' in out and '"event": "a"' in out and 'T-1' in out
    finally:
        srv.close()


def test_cli_close_on_site_sends_on_site_flag():
    srv = FakeServer()
    try:
        dc.main(['--port', str(srv.port), 'send', 'close_on_site', '--mission-id', 'demo-x',
                 '--on-site', '--request-id', 'T-2', '--wait', '0.5'])
        req = next(m for m in srv.received if m['type'] == 'request')
        assert req['kind'] == 'close_on_site' and req['args'] == {'on_site_confirmed': True}
        assert req['mission_id'] == 'demo-x'
    finally:
        srv.close()
