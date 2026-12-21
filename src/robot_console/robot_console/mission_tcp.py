"""
D ↔ C TCP 연결부 (mission_link: tcp). ROS 의존 없음.

D가 클라이언트, C 임무 노드가 서버다 (사용자 결정 12-18, C-D1.6 2절).
소켓 입출력은 전용 스레드 하나에서만 한다. 노드(ROS 콜백·타이머·웹 스레드)는
아래 메서드만 부르며, 어느 것도 네트워크를 기다리지 않는다 (작업 09 R3).

    submit(request, now)  요청을 보낼 줄에 넣는다. C와 hello까지 주고받은 연결이
                          없으면 넣지 않고 False (R11 ③)
    resend(request)       다시 접속한 뒤 같은 request_id로 다시 보낸다 (R11 ①②)
    poll(now)             스레드가 모은 사건 목록을 꺼낸다 (오래된 것부터)
                            ('hello', run_id, env, restarted)
                            ('state', value)             C state 전문 (v·type 뺀 나머지 그대로)
                            ('lost', why)                연결이 끊김
                            ('c', request_id, accepted, reason, extra)
                            ('a', request_id, ok, detail, extra)
                            ('log', level, text)         노드가 ROS 로그로 옮긴다
    holds()               승인 대기 항목. 첫 holds 전·연결이 없으면 None(C 제공 안 됨)
    view()                연결 상태 (화면 표시용)
    start(), close()      스레드 시작·정지. close 뒤에는 스레드·소켓이 남지 않는다

잠금: self._lock이 사건 목록·상태·holds를 노드 스레드와 연결 스레드 사이에서 보호한다.
연결 스레드는 노드의 잠금을 잡지 않는다 (잠금 순서: 노드 잠금 → 이 잠금).
"""
import queue
import select
import socket
import threading
import time

from robot_console.mission_protocol import (
    decode, DROP_LABELS, DROP_OVERSIZE, encode, MAX_LINE, ping_message, reasons_list,
    request_message, text_or_empty, TYPES_FROM_C)

# 연결 상태
ST_CONNECTING = 'connecting'       # 소켓 연결 시도 중이거나 hello 대기
ST_CONNECTED = 'connected'         # hello를 받음. 요청을 보낼 수 있음
ST_DISCONNECTED = 'disconnected'   # 방금 끊김
ST_RECONNECTING = 'reconnecting'   # 접속 실패, reconnect_sec 뒤 다시 시도
ST_BUSY = 'busy'                   # C가 다른 요청 연결이 있다며 거절 (hello 받을 때까지 유지)

STATUS_LABELS = {
    ST_CONNECTING: '접속 중',
    ST_CONNECTED: '연결됨',
    ST_DISCONNECTED: '끊김',
    ST_RECONNECTING: '다시 접속 중',
    ST_BUSY: '임무 서버 사용 중 (다른 연결이 있음) — 다시 접속 중',
}

# C 12-19 구현의 holds 항목 필드 (C 13절 #6). 없는 필드는 None으로 둔다 (R7).
HOLD_FIELDS = ('hold_id', 'mission_id', 'target_key', 'ppe', 'reason', 'reason_text',
               'candidates', 'robot_id', 'since', 'source')

POLL_SEC = 0.05          # 읽기 대기 (보낼 줄을 이 간격 안에 내보냄)
SEND_TIMEOUT_SEC = 2.0   # 한 줄 보내기가 이보다 오래 막히면 연결을 끊는다
KEEP_C_ERRORS = 5        # 화면에 보일 request_id 없는 C 오류 수


class TcpMissionLink:
    """C 임무 노드의 TCP 서버에 붙는 클라이언트."""

    source = 'tcp'
    mode = None

    def __init__(self, host, port, reconnect_sec=1.0, ping_sec=1.0, *,
                 clock=time.monotonic, wall=time.time, connect_timeout=2.0):
        """host·port는 C 서버 주소. 시간 값은 초. clock·wall은 시험에서 바꿀 수 있다."""
        if float(reconnect_sec) <= 0 or float(ping_sec) <= 0:
            raise ValueError('mission_tcp_reconnect_sec·mission_tcp_ping_sec은 0보다 커야 합니다')
        self.host, self.port = str(host), int(port)
        self.reconnect_sec, self.ping_sec = float(reconnect_sec), float(ping_sec)
        self.connect_timeout = float(connect_timeout)
        self._clock, self._wall = clock, wall
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._outbox = queue.Queue()     # (연결 번호, 보낼 바이트)
        # 아래는 self._lock으로 보호한다.
        self._events = []
        self._conn = 0                   # 지금(또는 마지막) 연결 번호
        self._ready = None               # hello를 받은 연결 번호. 없으면 None
        self._status = ST_CONNECTING
        self._status_wall = None
        self._holds = None
        self._state = None
        self._env = None
        self._run_id = None
        self._restart_wall = None
        self._dropped = 0                # 버린 받은 줄 수
        self._last_drop = None
        self._ignored_types = 0          # 모르는 type이라 무시한 줄 수
        self._c_errors = []              # request_id 없는 C error 전문 (최근 KEEP_C_ERRORS개)
        self._sent_lines = 0

    # ------------------------------------------------------------ 노드 쪽
    def start(self):
        """연결 스레드를 띄운다."""
        if self._thread is not None:
            return
        self._thread = threading.Thread(target=self._run, name='mission_tcp', daemon=True)
        self._thread.start()

    def close(self, timeout=2.0):
        """스레드를 멈추고 소켓을 닫는다. 스레드가 timeout 안에 끝나면 참."""
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout)
            return not self._thread.is_alive()
        return True

    def submit(self, request, now):
        """요청을 보낼 줄에 넣는다. hello까지 받은 연결이 없으면 넣지 않고 False."""
        return self._queue(request_message(request))

    def resend(self, request):
        """같은 request_id로 다시 보낸다. 연결이 없으면 False (다시 보낸 것으로 치지 않음)."""
        return self._queue(request_message(request))

    def _queue(self, msg):
        line = encode(msg, int(self._wall() * 1000))
        with self._lock:
            if self._ready is None:
                return False
            self._outbox.put((self._ready, line))
            return True

    def poll(self, now):
        with self._lock:
            out, self._events = self._events, []
        return out

    def holds(self):
        with self._lock:
            return None if self._holds is None else [dict(h) for h in self._holds]

    def snapshot(self):
        """마지막으로 받은 state 값 (없으면 None). 단절 판정은 노드의 InputMonitor가 한다."""
        with self._lock:
            return None if self._state is None else dict(self._state)

    @property
    def connected(self):
        with self._lock:
            return self._ready is not None

    def view(self):
        with self._lock:
            return {
                'kind': 'tcp',
                'host': self.host, 'port': self.port,
                'status': self._status,
                'status_label': STATUS_LABELS[self._status],
                'status_wall': self._status_wall,
                'env': self._env,
                'run_id': self._run_id,
                'restart_wall': self._restart_wall,
                'holds_provided': self._holds is not None,
                'dropped_lines': self._dropped,
                'last_drop': self._last_drop,
                'ignored_types': self._ignored_types,
                'c_errors': list(self._c_errors),
            }

    # ------------------------------------------------------- 연결 스레드
    def _event(self, *event):
        """사건을 쌓는다. self._lock을 잡은 채로 부른다."""
        self._events.append(event)

    def _log(self, level, text):
        with self._lock:
            self._event('log', level, text)

    def _set_status(self, status, detail=''):
        """상태가 바뀔 때만 바꾸고 로그를 남긴다. busy는 hello를 받을 때까지 유지한다."""
        with self._lock:
            if self._status == ST_BUSY and status in (ST_CONNECTING, ST_DISCONNECTED):
                return
            if self._status == status:
                return
            self._status, self._status_wall = status, self._wall()
            level = 'info' if status in (ST_CONNECTING, ST_CONNECTED) else 'warning'
            tail = f' — {detail}' if detail else ''
            self._event('log', level, f'C 임무 연결 {STATUS_LABELS[status]} '
                                      f'({self.host}:{self.port}){tail}')

    def _run(self):
        while not self._stop.is_set():
            try:
                sock = socket.create_connection((self.host, self.port), self.connect_timeout)
            except OSError as e:
                self._set_status(ST_RECONNECTING, f'접속 실패: {e}')
                self._stop.wait(self.reconnect_sec)
                continue
            with self._lock:
                self._conn += 1
                cid = self._conn
            self._set_status(ST_CONNECTING)
            why = '노드 종료'
            try:
                why = self._serve(sock, cid)
            except OSError as e:
                why = f'소켓 오류: {e!r}'
            except Exception as e:   # 연결 스레드 최상단: 기록하고 다시 접속한다 (conventions §10)
                why = f'연결 처리 오류: {e!r}'
                self._log('error', f'C 임무 연결 처리 오류: {e!r}')
            finally:
                try:
                    sock.close()
                except OSError:
                    pass   # 이미 끊긴 소켓이다
                self._closed(cid, why)
            if not self._stop.is_set():
                self._stop.wait(self.reconnect_sec)

    def _closed(self, cid, why):
        """연결 하나가 끝났다. 보내지 못한 줄은 버린다 (다시 보낼지는 노드가 정함, R11)."""
        with self._lock:
            self._ready = None
            self._holds = None
            self._event('lost', why)
        while True:
            try:
                self._outbox.get_nowait()
            except queue.Empty:
                break
        if not self._stop.is_set():
            self._set_status(ST_DISCONNECTED, why)

    def _serve(self, sock, cid):
        """연결 하나를 끊길 때까지 처리하고 끊긴 이유를 돌려준다."""
        sock.settimeout(SEND_TIMEOUT_SEC)
        buf = b''
        dropping = False   # 상한을 넘은 줄의 나머지를 줄바꿈까지 버리는 중
        last_send = self._clock()
        while not self._stop.is_set():
            # 1) 보낼 줄 (이 연결 몫만. 앞 연결 몫은 버림)
            while True:
                try:
                    owner, line = self._outbox.get_nowait()
                except queue.Empty:
                    break
                if owner != cid:
                    continue
                sock.sendall(line)
                last_send = self._clock()
                with self._lock:
                    self._sent_lines += 1
            if self._clock() - last_send >= self.ping_sec:
                sock.sendall(encode(ping_message(), int(self._wall() * 1000)))
                last_send = self._clock()
            # 2) 받을 줄
            readable, _, _ = select.select([sock], [], [], POLL_SEC)
            if not readable:
                continue
            data = sock.recv(65536)
            if not data:
                return 'C가 연결을 닫음'
            buf += data
            while True:
                idx = buf.find(b'\n')
                if dropping:
                    if idx < 0:
                        buf = b''
                        break
                    buf, dropping = buf[idx + 1:], False
                    continue
                if idx < 0:
                    if len(buf) > MAX_LINE:
                        self._drop(DROP_OVERSIZE)
                        buf, dropping = b'', True
                    break
                line, buf = buf[:idx], buf[idx + 1:]
                self._handle(line, cid)
        return '노드 종료'

    def _drop(self, why):
        """받은 줄을 버린다. 같은 이유가 이어지면 로그는 처음 한 번만 남긴다 (R2)."""
        with self._lock:
            self._dropped += 1
            if self._last_drop != why:
                self._event('log', 'warning', f'C 전문 버림: {DROP_LABELS.get(why, why)} '
                                              f'(누계 {self._dropped})')
            self._last_drop = why

    def _handle(self, line, cid):
        msg, why = decode(line)
        if why:
            self._drop(why)
            return
        kind = msg['type']
        if kind not in TYPES_FROM_C:
            with self._lock:
                self._ignored_types += 1
            return
        getattr(self, f'_on_{kind}')(msg, cid)

    def _on_hello(self, msg, cid):
        run_id = text_or_empty(msg.get('run_id'))
        env = text_or_empty(msg.get('env'))
        with self._lock:
            restarted = self._run_id is not None and run_id != self._run_id
            if restarted:
                self._restart_wall = self._wall()
            self._run_id, self._env, self._ready = run_id, env, cid
            self._event('hello', run_id, env, restarted)
            if restarted:
                self._event('log', 'warning', f'C 재시작 감지 (run_id {run_id})')
            # busy는 hello를 받아야 풀린다.
            if self._status == ST_BUSY:
                self._status = ST_CONNECTING
        self._set_status(ST_CONNECTED, f'env={env} run_id={run_id}')

    def _on_state(self, msg, cid):
        value = {k: v for k, v in msg.items() if k not in ('v', 'type')}
        with self._lock:
            self._state = value
            self._event('state', value)

    def _on_holds(self, msg, cid):
        items = msg.get('items')
        if not isinstance(items, list):
            self._drop('holds_items')
            return
        holds = []
        for item in items:
            if isinstance(item, dict):
                # C 필드는 받은 그대로, 없는 필드는 None. 모르는 필드도 그대로 둔다 (R7).
                holds.append(dict({f: None for f in HOLD_FIELDS}, **item))
        with self._lock:
            self._holds = holds

    def _on_c_reply(self, msg, cid):
        rid = msg.get('request_id')
        accepted = msg.get('accepted')
        if not isinstance(rid, str) or not isinstance(accepted, bool):
            self._drop('c_reply_fields')
            return
        extra = {'reasons': reasons_list(msg), 'detail': text_or_empty(msg.get('detail')),
                 'a_expected': msg.get('a_expected'),
                 'mission_id': text_or_empty(msg.get('mission_id'))}
        with self._lock:
            self._event('c', rid, accepted, text_or_empty(msg.get('reason')), extra)

    def _on_a_result(self, msg, cid):
        rid = msg.get('request_id')
        ok = msg.get('ok')
        if not isinstance(rid, str) or not isinstance(ok, bool):
            self._drop('a_result_fields')
            return
        extra = {'cause': text_or_empty(msg.get('cause')),
                 'goal_id': text_or_empty(msg.get('goal_id'))}
        with self._lock:
            self._event('a', rid, ok, text_or_empty(msg.get('detail')), extra)

    def _on_error(self, msg, cid):
        code = text_or_empty(msg.get('code'))
        detail = text_or_empty(msg.get('detail'))
        rid = msg.get('request_id')
        if code == 'busy':
            self._set_status(ST_BUSY, detail)
            return
        if isinstance(rid, str) and rid:
            # 요청이 원인인 형식 오류: 그 요청을 C 거부로 기록하고 사유에 오류 코드 (R12)
            extra = {'reasons': [code], 'detail': detail, 'error': True}
            with self._lock:
                self._event('c', rid, False, code, extra)
            return
        with self._lock:
            self._c_errors = (self._c_errors + [
                {'wall': self._wall(), 'code': code, 'detail': detail}])[-KEEP_C_ERRORS:]
            self._event('log', 'warning', f'C 오류 {code}: {detail}')
