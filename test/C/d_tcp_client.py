#!/usr/bin/env python3
"""
C 임무 노드의 D용 TCP 서버에 붙는 시험·참고 클라이언트 (C 소유 시험 도구).

[주의] C가 만든 참고용이다. D 패키지(src/robot_console)에 넣지 않는다. 전문 형식은
협업요청 C-D1.6의 C 제안이며 D와 합의되지 않았다(C 제안, D 미합의).

표준 라이브러리만 쓴다. 전문은 줄 단위 JSON(UTF-8, 한 줄에 하나, 줄 끝은 개행 문자)이다.

TcpMissionLink는 D의 mission_link(origin/main src/robot_console/robot_console/mission_link.py)
와 같은 네 메서드를 가진다. D가 실제 연결부를 쓸 때 참고하라고 같은 모양으로 만들었다.

    submit(request, now)  요청 전달. request는 request_id, kind, mission_id, operator,
                          robot_id 속성을 가진 객체(D의 console_state.Request와 같은 이름).
                          hold_id, args 속성이 있으면 함께 보낸다.
    poll(now)             도착한 응답 목록. ('c', request_id, accepted, reason)
                          ('a', request_id, ok, detail)
    snapshot()            마지막으로 받은 state 사전 (없으면 {}). source='tcp'를 붙인다.
    holds()               마지막으로 받은 승인 대기 목록 (없으면 빈 목록)

명령행:

  # state·holds·응답을 받는 대로 출력 (Ctrl+C로 끝냄)
  python3 test/C/d_tcp_client.py [--port 8765] watch   # --host·--port는 하위 명령 앞에

  # 요청 하나를 보내고 c_reply·a_result를 기다려 출력
  python3 test/C/d_tcp_client.py send approve
  python3 test/C/d_tcp_client.py send cancel --mission-id demo-...   # approve 밖은 열린 임무 ID 필수
  python3 test/C/d_tcp_client.py send close_on_site --mission-id demo-... --on-site
  python3 test/C/d_tcp_client.py send pickup --mission-id demo-... --request-id D-1-1
                                                    # 같은 ID로 다시 보내 재전송 확인

인증·암호화가 없다. 로컬이나 닫힌 시험망에서만 쓴다.
"""

import argparse
import itertools
import json
import socket
import sys
import threading
import time

VERSION = 1
STATE_WAIT = 1.5            # a_result가 없는 요청 뒤 새 state를 기다리는 상한 (state는 약 1 s마다)
MAX_LINE = 64 * 1024        # C-D1.6 제안: 한 줄 최대 64 KiB
PING_SEC = 1.0              # C-D1.6 제안: 요청이 없을 때 1 s마다 ping
KINDS = ('approve', 'cancel', 'auto_on', 'auto_off', 'pickup', 'return_unreceived',
         'resume', 'recover', 'close_on_site')


def wall_ms():
    return int(time.time() * 1000)


def encode(message):
    """전문 하나를 한 줄 바이트로. 공통 필드 v·sent_ms를 채운다."""
    data = {'v': VERSION, 'sent_ms': wall_ms(), **message}
    line = json.dumps(data, ensure_ascii=False, separators=(',', ':')).encode('utf-8') + b'\n'
    if len(line) > MAX_LINE:
        raise ValueError(f'message longer than {MAX_LINE} bytes')
    return line


def request_message(request):
    """D Request 모양의 객체를 request 전문으로 바꾼다."""
    msg = {'type': 'request', 'request_id': request.request_id, 'kind': request.kind,
           'mission_id': getattr(request, 'mission_id', '') or '',
           'operator': getattr(request, 'operator', '') or '',
           'robot_id': getattr(request, 'robot_id', None) or None,
           'args': dict(getattr(request, 'args', None) or {})}
    hold_id = getattr(request, 'hold_id', None)
    if hold_id:
        msg['hold_id'] = hold_id
    return msg


class TcpMissionLink:
    """
    D mission_link 모양의 TCP 클라이언트 (C가 만든 참고용, D 미합의).

    읽기는 백그라운드 스레드가 한다. 끊기면 retry_sec 간격으로 다시 접속한다.
    """

    source = 'tcp'

    def __init__(self, host='127.0.0.1', port=8765, retry_sec=1.0, on_message=None):
        self.host, self.port, self.retry_sec = host, int(port), float(retry_sec)
        self.on_message = on_message      # 받은 전문마다 부르는 함수 (출력용)
        self.mode = 'tcp'
        self.hello = None
        self.errors = []
        self.no_a = set()                 # c_reply가 a_expected=false로 온 request_id
        self._lock = threading.Lock()
        self._sock = None
        self._events = []
        self._state = {}
        self._holds = []
        self._last_rx = None              # 단조 시계, 마지막 수신
        self._last_tx = 0.0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    # ---- D mission_link와 같은 메서드 ----

    def submit(self, request, now=None):
        """요청을 보낸다. 연결이 없으면 False (D는 응답 기한으로 '확인 안 됨'을 표시)."""
        return self._send(request_message(request))

    def poll(self, now=None):
        with self._lock:
            out, self._events = self._events, []
        return out

    def snapshot(self):
        with self._lock:
            return dict(self._state, source=self.source) if self._state else {}

    def holds(self):
        with self._lock:
            return [dict(h) for h in self._holds]

    # ---- 그 밖 ----

    @property
    def connected(self):
        return self._sock is not None

    def last_rx_age(self):
        """마지막 수신 뒤 지난 초 (받은 적 없으면 None). D의 단절 판정용."""
        return None if self._last_rx is None else time.monotonic() - self._last_rx

    def wait_connected(self, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.connected:
                return True
            time.sleep(0.02)
        return False

    def wait_hello(self, timeout):
        """C가 연결을 받아들였는지 (hello 수신). 소켓만 열리고 busy로 닫힌 것과 구분한다."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.hello is not None and self.connected:
                return True
            time.sleep(0.02)
        return False

    def refused_busy(self):
        """다른 연결(D 화면 등)이 이미 있어 C가 거절한 적이 있는지."""
        return any(isinstance(e, dict) and e.get('code') == 'busy' for e in list(self.errors))

    def close(self):
        self._stop.set()
        sock, self._sock = self._sock, None
        if sock:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            sock.close()
        self._thread.join(timeout=2.0)

    def _send(self, message):
        sock = self._sock
        if sock is None:
            return False
        try:
            sock.sendall(encode(message))
        except OSError:
            return False
        self._last_tx = time.monotonic()
        return True

    def _run(self):
        while not self._stop.is_set():
            try:
                sock = socket.create_connection((self.host, self.port), timeout=self.retry_sec)
            except OSError:
                self._stop.wait(self.retry_sec)
                continue
            sock.settimeout(0.2)
            # 접속 직후에는 ping을 보내지 않는다: C가 busy로 닫은 소켓에 쓰면 busy 줄을 못 읽을 수 있다.
            self._last_tx = time.monotonic()
            self._sock = sock
            try:
                self._read(sock)
            finally:
                self._sock = None
                sock.close()
            self._stop.wait(self.retry_sec)

    def _read(self, sock):
        buf = b''
        while not self._stop.is_set():
            if time.monotonic() - self._last_tx >= PING_SEC:
                self._send({'type': 'ping'})
            try:
                chunk = sock.recv(65536)
            except socket.timeout:
                continue
            except OSError:
                return
            if not chunk:
                return
            buf += chunk
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                if line.strip():
                    self._handle(line)
            if len(buf) > MAX_LINE:
                self.errors.append('line too long from server')
                buf = b''

    def _handle(self, line):
        self._last_rx = time.monotonic()
        try:
            msg = json.loads(line.decode('utf-8'))
        except (UnicodeDecodeError, ValueError):
            self.errors.append(f'bad line: {line[:80]!r}')
            return
        kind = msg.get('type')
        with self._lock:
            if kind == 'hello':
                self.hello = msg
            elif kind == 'state':
                self._state = {k: v for k, v in msg.items() if k not in ('v', 'type')}
            elif kind == 'holds':
                self._holds = list(msg.get('items') or [])
            elif kind == 'c_reply':
                reason = msg.get('reason')
                if reason is None:
                    reason = ','.join(msg.get('reasons') or [])
                if msg.get('a_expected') is False:   # 필드가 없으면(옛 C) 모름으로 둔다
                    self.no_a.add(msg.get('request_id'))
                self._events.append(('c', msg.get('request_id'), bool(msg.get('accepted')),
                                     reason))
            elif kind == 'a_result':
                self._events.append(('a', msg.get('request_id'), bool(msg.get('ok')),
                                     msg.get('detail') or ''))
            elif kind == 'error':
                self.errors.append(msg)
        if self.on_message:
            self.on_message(msg)


class _Request:
    """명령행용 요청. D console_state.Request와 같은 속성 이름."""

    def __init__(self, request_id, kind, mission_id='', operator='', robot_id=None,
                 hold_id=None, args=None):
        self.request_id, self.kind, self.mission_id = request_id, kind, mission_id
        self.operator, self.robot_id, self.hold_id = operator, robot_id, hold_id
        self.args = args or {}


_SEQ = itertools.count(1)


def new_request_id(prefix='C-TOOL'):
    """D의 'D-<벽시계 초>-<순번>'과 같은 모양. 앞머리로 시험 도구 요청임을 구분한다."""
    return f'{prefix}-{int(time.time())}-{next(_SEQ)}'


def _print(msg):
    try:
        print(json.dumps(msg, ensure_ascii=False), flush=True)
    except BrokenPipeError:
        pass


def main(argv=None):
    ap = argparse.ArgumentParser(description='C TCP server test client (C 제안, D 미합의)')
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--port', type=int, default=8765)
    sub = ap.add_subparsers(dest='cmd', required=True)
    w = sub.add_parser('watch', help='print every message from C')
    w.add_argument('--states', action='store_true', help='also print every 1 s state')
    s = sub.add_parser('send', help='send one request and print c_reply / a_result')
    s.add_argument('kind', choices=KINDS)
    s.add_argument('--request-id', default='')
    s.add_argument('--mission-id', default='')
    s.add_argument('--hold-id', default='')
    s.add_argument('--operator', default='C-tool')
    s.add_argument('--robot-id', default='')
    s.add_argument('--on-site', action='store_true',
                   help='close_on_site: operator confirmed the stop on site')
    s.add_argument('--reason', default='', help='free text reason (args.reason)')
    s.add_argument('--wait', type=float, default=15.0, help='seconds to wait for a_result')
    a = ap.parse_args(argv)

    if a.cmd == 'watch':
        def show(msg):
            if msg.get('type') != 'state' or a.states:
                _print(msg)
        link = TcpMissionLink(a.host, a.port, on_message=show)
        last = None
        try:
            while True:
                time.sleep(0.5)
                if a.states:
                    continue
                st = link.snapshot()
                key = (st.get('mission_id'), st.get('state'), st.get('phase'),
                       st.get('recovering'))
                if st and key != last:
                    last = key
                    _print({'type': 'state(changed)', **st})
        except KeyboardInterrupt:
            pass
        finally:
            link.close()
        return 0

    link = TcpMissionLink(a.host, a.port, on_message=None)
    try:
        if not link.wait_hello(3.0):
            if link.refused_busy():
                print(f'busy: {a.host}:{a.port}에 다른 연결(D 화면이나 watch)이 이미 있음. '
                      '요청을 보내지 않았음. 그 연결을 닫거나 ROS 서비스로 조작', file=sys.stderr)
            elif link.connected:
                print(f'connected to {a.host}:{a.port} but no hello, request not sent',
                      file=sys.stderr)
            else:
                print(f'no C TCP server at {a.host}:{a.port}', file=sys.stderr)
            return 2
        args = {}
        if a.kind == 'close_on_site':
            args['on_site_confirmed'] = bool(a.on_site)
        if a.reason:
            args['reason'] = a.reason
        req = _Request(a.request_id or new_request_id(), a.kind, a.mission_id, a.operator,
                       a.robot_id or None, a.hold_id or None, args)
        _print({'sent': request_message(req)})
        link.submit(req)
        got_c = got_a = None
        seen_state = None                 # a_result가 없는 요청의 답을 받은 때의 state 시각
        end = time.monotonic() + a.wait
        while time.monotonic() < end and got_a is None:
            if seen_state is not None and link.snapshot().get('sent_ms', 0) != seen_state:
                break                     # 답 뒤의 새 state까지 받았다
            for ev in link.poll():
                if ev[1] != req.request_id:
                    continue
                _print({'event': ev[0], 'request_id': ev[1], 'ok': ev[2], 'detail': ev[3]})
                if ev[0] == 'c':
                    got_c = ev
                    if not ev[2]:
                        end = 0   # rejected: no A step follows
                    elif req.request_id in link.no_a:
                        seen_state = link.snapshot().get('sent_ms', 0)
                        end = min(end, time.monotonic() + STATE_WAIT)
                else:
                    got_a = ev
            for err in link.errors:
                _print({'error': err})
            link.errors.clear()
            time.sleep(0.05)
        if got_c is None:
            print('no c_reply (C 무응답)', file=sys.stderr)
            return 1
        if got_c[2] and got_a is None and req.request_id not in link.no_a:
            print('no a_result within --wait (A 단계가 없는 kind이거나 A 무응답)',
                  file=sys.stderr)
        st = link.snapshot()
        if st:
            _print({'state': {k: st.get(k) for k in (
                'mission_id', 'state', 'phase', 'recovering', 'reason')}})
        return 0 if got_c[2] else 3
    finally:
        link.close()


if __name__ == '__main__':
    try:
        sys.exit(main())
    except BrokenPipeError:   # e.g. `watch | head`
        sys.exit(0)
