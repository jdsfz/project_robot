"""
시험용 가짜 C 임무 TCP 서버 (C-D1.6 2절 흉내, 작업 09 시험·재현용).

한 번에 한 연결만 받는다. 받은 줄을 모두 기록하고, 시험이 보낼 줄을 정한다.
hello는 접속하자마자 보낸다(auto_hello). 두 번째 연결에는 busy를 보내고 닫는다.
"""
import json
import socket
import threading
import time


class FakeCServer:
    """줄 단위 JSON을 주고받는 가짜 C 서버."""

    def __init__(self, port=0, run_id='run-1', env='mock', auto_hello=True, auto_reply=None):
        """포트가 0이면 빈 포트를 고른다. auto_reply(msg)는 받은 request에 보낼 전문 목록을 돌려준다."""
        self.run_id, self.env = run_id, env
        self.auto_hello = auto_hello
        self.auto_reply = auto_reply
        self.lines = []          # 받은 줄 (사전 또는 해석 실패한 bytes)
        self.connections = 0
        self.busy_sent = 0
        self._lock = threading.Lock()
        self._client = None
        self._stop = threading.Event()
        self._listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._listener.bind(('127.0.0.1', port))
        self._listener.listen(4)
        self._listener.settimeout(0.05)
        self.port = self._listener.getsockname()[1]
        self._threads = [threading.Thread(target=self._accept, daemon=True)]
        self._threads[0].start()

    # ---------------------------------------------------------- 시험 쪽
    def send(self, msg):
        """지금 연결에 전문 사전 하나를 보낸다(v·sent_ms 없으면 넣음). 연결이 없으면 거짓."""
        out = dict({'v': 1, 'sent_ms': int(time.time() * 1000)}, **msg)
        return self.send_raw(json.dumps(out, ensure_ascii=False).encode() + b'\n')

    def send_raw(self, data):
        """지금 연결에 바이트를 그대로 보낸다. 연결이 없으면 거짓."""
        with self._lock:
            client = self._client
        if client is None:
            return False
        try:
            client.sendall(data)
        except OSError:
            return False
        return True

    def received(self, msg_type=None):
        """받은 전문 중 type이 같은 것 (None이면 모두)."""
        with self._lock:
            lines = list(self.lines)
        return [m for m in lines if isinstance(m, dict)
                and (msg_type is None or m.get('type') == msg_type)]

    def drop(self):
        """지금 연결을 끊는다 (서버는 계속 받음)."""
        with self._lock:
            client, self._client = self._client, None
        if client is not None:
            try:
                client.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass   # 이미 끊긴 연결이다
            client.close()

    def connected(self):
        """지금 연결이 있으면 참."""
        with self._lock:
            return self._client is not None

    def stop(self):
        """서버를 닫고 스레드를 모두 멈춘다."""
        self._stop.set()
        self.drop()
        for t in self._threads:
            t.join(2.0)
        self._listener.close()

    # ---------------------------------------------------------- 서버 스레드
    def _accept(self):
        while not self._stop.is_set():
            try:
                client, _ = self._listener.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            with self._lock:
                busy = self._client is not None
                if not busy:
                    self._client = client
                    self.connections += 1
            if busy:
                # C 14절: 두 번째 연결에는 busy를 보내고 닫는다
                client.sendall(json.dumps({'v': 1, 'type': 'error', 'sent_ms': 0,
                                           'code': 'busy', 'detail': '다른 연결 있음'}
                                          ).encode() + b'\n')
                client.close()
                with self._lock:
                    self.busy_sent += 1
                continue
            if self.auto_hello:
                self.send({'type': 'hello', 'env': self.env, 'run_id': self.run_id})
            t = threading.Thread(target=self._read, args=(client,), daemon=True)
            self._threads.append(t)
            t.start()

    def _read(self, client):
        buf = b''
        client.settimeout(0.05)
        while not self._stop.is_set():
            try:
                data = client.recv(65536)
            except socket.timeout:
                continue
            except OSError:
                break
            if not data:
                break
            buf += data
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                try:
                    msg = json.loads(line)
                except ValueError:
                    msg = line
                with self._lock:
                    self.lines.append(msg)
                if (self.auto_reply and isinstance(msg, dict)
                        and msg.get('type') == 'request'):
                    for out in self.auto_reply(msg):
                        self.send(out)
        with self._lock:
            if self._client is client:
                self._client = None
        try:
            client.close()
        except OSError:
            pass   # 이미 닫혔다
