"""
시험용 가짜 중계 서버, 새 판 CTM2 (작업 33 R11).

임무 서버 패키지(robot_mission)도 관제의 telemetry_link도 가져오지 않는다. 전문은 규격(지시서 R2·R6)대로
여기서 직접 만들고 읽는다: 머리 10바이트 `!4sBBI`(표식 CTM2, 종류, 로봇, 본문 길이).
  보내는 종류: 0 연결 확인, 1~5 로봇별 값, 6 지도, 7 CCTV 영상, 8 CCTV 관측.
  받는 종류: 9 비상 정지 (본문 = 1바이트 값 + 대상 ASCII). 받은 것은 estops에 순서대로 적는다.
한 번에 한 손님만 둔다 (새 손님이 오면 앞 손님을 닫는다).
"""
import socket
import struct
import threading
import time

HEADER = struct.Struct('!4sBBI')
MAGIC = b'CTM2'
KIND_HEARTBEAT, KIND_ESTOP = 0, 9


def packet(kind, payload=b'', robot=0, magic=MAGIC):
    """검사 없이 패킷 하나를 만든다 (틀린 전문도 만들 수 있게)."""
    return HEADER.pack(magic, kind, robot, len(payload)) + bytes(payload)


class FakeRelayV2:
    """
    CTM2 가짜 중계.

    heartbeat_sec을 주면 지금 손님에게 그 간격으로 연결 확인을 보낸다 (quiet()로 멈추고 resume()으로 다시).
    estops: [(받은 단조 시각, 값 bool, 대상 문자열, 몇 번째 손님)]. other: 비상 정지가 아닌 받은 패킷.
    """

    def __init__(self, port=0, heartbeat_sec=None):
        self.sock = socket.socket()
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(('127.0.0.1', port))
        self.sock.listen(4)
        self.sock.settimeout(0.05)
        self.port = self.sock.getsockname()[1]
        self.client = None
        self.accepted = 0
        self.accept_times = []          # 손님을 받은 단조 시각
        self.estops = []
        self.other = []
        self._beat = heartbeat_sec
        self._quiet = threading.Event()
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._threads = [threading.Thread(target=self._accept, daemon=True)]
        if heartbeat_sec is not None:
            self._threads.append(threading.Thread(target=self._heartbeats, daemon=True))
        for thread in self._threads:
            thread.start()

    # ------------------------------------------------------------------ 받기
    def _accept(self):
        while not self._stop.is_set():
            try:
                client, _ = self.sock.accept()
            except (socket.timeout, OSError):
                continue
            with self._lock:
                if self.client is not None:
                    self.client.close()
                self.client = client
                self.accepted += 1
                index = self.accepted
                self.accept_times.append(time.monotonic())
            threading.Thread(target=self._read, args=(client, index), daemon=True).start()

    @staticmethod
    def _exact(client, n):
        data = b''
        while len(data) < n:
            chunk = client.recv(n - len(data))
            if not chunk:
                raise EOFError
            data += chunk
        return data

    def _read(self, client, index):
        """손님이 보낸 패킷을 읽어 적는다. 연결이 끝나면 조용히 끝난다."""
        try:
            while True:
                magic, kind, robot, length = HEADER.unpack(self._exact(client, HEADER.size))
                body = self._exact(client, length) if length else b''
                now = time.monotonic()
                with self._lock:
                    if magic == MAGIC and kind == KIND_ESTOP and robot == 0 and body:
                        self.estops.append((now, body[0] == 1, body[1:].decode('ascii'), index))
                    else:
                        self.other.append((magic, kind, robot, body))
        except (EOFError, OSError):
            return

    def _heartbeats(self):
        while not self._stop.wait(self._beat):
            if not self._quiet.is_set():
                self.heartbeat()

    # ------------------------------------------------------------------ 시험이 부르는 것
    def wait_client(self, timeout=6.0, after=0):
        """받은 손님 수가 after보다 많아질 때까지 기다린다 (다시 접속한 새 손님인지 확인)."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self._lock:
                if self.client is not None and self.accepted > after:
                    return True
            time.sleep(0.01)
        return False

    def send_raw(self, data):
        with self._lock:
            client = self.client
        if client is None:
            return False
        try:
            client.sendall(data)
        except OSError:
            return False
        return True

    def send(self, kind, payload=b'', robot=0):
        return self.send_raw(packet(kind, payload, robot))

    def heartbeat(self):
        return self.send(KIND_HEARTBEAT)

    def quiet(self):
        """연결 확인을 멈춘다 (연결은 열어 둔다)."""
        self._quiet.set()

    def resume(self):
        self._quiet.clear()

    def received(self):
        """지금까지 받은 비상 정지를 [(값, 대상)]으로."""
        with self._lock:
            return [(on, target) for _, on, target, _ in self.estops]

    def drop(self):
        """지금 손님 연결을 닫는다."""
        with self._lock:
            client, self.client = self.client, None
        if client is not None:
            try:
                client.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass   # 이미 끊긴 손님
            client.close()

    def stop(self):
        self._stop.set()
        self.drop()
        self.sock.close()
        for thread in self._threads:
            thread.join(2.0)
