"""
중계(텔레메트리) 입력 연결 (작업 23, D-C3). ROS 불필요.

임무 서버가 로봇·인식 입력 다섯 가지를 TCP 한 줄로 모아 보내는 중계에 D가 클라이언트로 붙는다. 전문 형식은
`robot_mission/TELEMETRY.md`와 같고(표식 CTM1, 임무 서버 임의·합의 문서로 올리는 중), 이 모듈은 임무 서버 코드를
가져오지 않는다.

패킷 = 머리 9바이트 `!4sBI`(표식, 종류, 본문 길이) + 본문(ROS CDR). 종류 1~5, 본문 1..4194304 바이트.
표식이 `CTM`으로 시작하지만 `CTM1`이 아니면 「지원하지 않는 전문 판」이다 (형식이 바뀌면 끝 숫자를 올리기로 함).

연결 관리: 백그라운드 스레드가 접속하고 끊기면 간격을 두고 다시 접속한다. 직접 구독으로 우회하지 않는다.
형식 오류(표식·종류·길이)는 연결을 닫고 다시 접속하고, 처리 실패(역직렬화 등)는 그 패킷만 버린다. 둘 다 횟수를 세고
마지막 오류 문구를 남기며, 같은 오류는 로그에 반복해서 찍지 않는다.
"""
import select
import socket
import struct
import threading
import time

HEADER = struct.Struct('!4sBI')
MAGIC = b'CTM1'
MAGIC_PREFIX = b'CTM'
MAX_PAYLOAD = 4194304

KIND_IMAGE, KIND_OBSERVATIONS, KIND_ODOM, KIND_ROBOT_STATUS, KIND_STOP_REASON = 1, 2, 3, 4, 5
KIND_NAMES = {KIND_IMAGE: 'image', KIND_OBSERVATIONS: 'observations', KIND_ODOM: 'odom',
              KIND_ROBOT_STATUS: 'robot_status', KIND_STOP_REASON: 'stop_reason'}

DEFAULT_HOST = '127.0.0.1'
DEFAULT_PORT = 18766
RECONNECT_SEC = 1.0
MAX_RECONNECT_SEC = 5.0
CONNECT_TIMEOUT_SEC = 1.0
SILENCE_SEC = 3.0            # 연결은 열려 있는데 이 시간 넘게 패킷이 없으면 「수신 없음」 (잠정, 작업 23 r1 D1)
PACKET_TIMEOUT_SEC = 5.0     # 패킷 하나를 읽는 도중 이 시간 넘게 멈추면 연결을 닫고 다시 접속
IDLE_POLL_SEC = 0.5          # 데이터를 기다리며 멈춤 요청과 수신 없음을 살피는 간격

STATUS_CONNECTING = 'connecting'   # 아직 한 번도 연결되지 않음
STATUS_OK = 'ok'
STATUS_SILENT = 'silent'           # 연결은 열려 있는데 어떤 패킷도 SILENCE_SEC 넘게 안 옴 (중계 멈춤 또는 입력이 모두 조용함)
STATUS_LOST = 'lost'               # 연결된 적이 있고 지금은 끊김


class FormatError(ValueError):
    """전문 형식 오류 (표식·종류·길이). 연결을 닫고 다시 접속해야 한다."""


def check_port(value):
    """telemetry_port를 검사한다. 1..65535 정수가 아니면 ValueError (조용히 기본값으로 바꾸지 않는다)."""
    if type(value) is not int or not 1 <= value <= 65535:
        raise ValueError(f'telemetry_port={value!r}: 1~65535 정수여야 한다')
    return value


def check_silence(value):
    """telemetry_silence_sec를 검사한다. 0보다 큰 유한한 수가 아니면 ValueError."""
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not 0 < value < float('inf')):
        raise ValueError(f'telemetry_silence_sec={value!r}: 0보다 큰 수여야 한다')
    return float(value)


def check_host(value):
    """telemetry_host를 검사한다. 비었거나 글자가 아니면 ValueError."""
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f'telemetry_host={value!r}: 비어 있지 않은 주소여야 한다')
    return value.strip()


def parse_header(raw):
    """머리 9바이트를 (종류, 본문 길이)로. 형식이 틀리면 FormatError."""
    magic, kind, length = HEADER.unpack(raw)
    if magic != MAGIC:
        if magic.startswith(MAGIC_PREFIX):
            raise FormatError(f'지원하지 않는 전문 판: 표식 {magic!r} (지원: {MAGIC!r})')
        raise FormatError(f'표식이 맞지 않음: {magic!r}')
    if kind not in KIND_NAMES:
        raise FormatError(f'모르는 종류: {kind}')
    if not 1 <= length <= MAX_PAYLOAD:
        raise FormatError(f'본문 길이가 범위 밖: {length} (1..{MAX_PAYLOAD})')
    return kind, length


def recv_exact(sock, n):
    """정확히 n바이트를 읽는다. 연결이 닫히면 EOFError."""
    parts, got = [], 0
    while got < n:
        chunk = sock.recv(min(65536, n - got))
        if not chunk:
            raise EOFError('상대가 연결을 닫음')
        parts.append(chunk)
        got += len(chunk)
    return b''.join(parts)


def read_packet(sock):
    """패킷 하나를 (종류, 본문)으로 읽는다. 형식 오류는 FormatError, 연결 끝은 EOFError."""
    kind, length = parse_header(recv_exact(sock, HEADER.size))
    return kind, recv_exact(sock, length)


def encode_packet(kind, payload, magic=MAGIC):
    """시험·가짜 서버용 패킷 만들기. 검사하지 않고 그대로 쌓는다."""
    return HEADER.pack(magic, kind, len(payload)) + bytes(payload)


class TelemetryLink:
    """
    중계 TCP 클라이언트 스레드.

    handler(kind, payload)는 수신 스레드에서 불린다. 거기서 예외가 나면 그 패킷만 버리고(decode_errors) 연결은
    그대로 둔다. view()는 다른 스레드에서 불러도 된다.
    """

    def __init__(self, host, port, handler, log=None, reconnect_sec=RECONNECT_SEC,
                 max_reconnect_sec=MAX_RECONNECT_SEC, connect_timeout=CONNECT_TIMEOUT_SEC,
                 silence_sec=SILENCE_SEC, reconnect_after_sec=None):
        """
        silence_sec: 연결은 열려 있는데 패킷이 이만큼 없으면 상태가 silent.

        reconnect_after_sec: 이만큼 없으면 멈춘 연결로 보고 닫고 다시 접속한다 (기본 max(15, silence × 5)).
        """
        self.host, self.port = host, port
        self._silence = silence_sec
        self._reconnect_after = (max(15.0, silence_sec * 5) if reconnect_after_sec is None
                                 else reconnect_after_sec)
        self._activity = time.monotonic()   # 마지막으로 패킷이 온(또는 연결된) 단조 시각
        self._handler = handler
        self._log = log or (lambda level, text: None)
        self._reconnect = reconnect_sec
        self._max_reconnect = max_reconnect_sec
        self._connect_timeout = connect_timeout
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._sock = None
        self._thread = threading.Thread(target=self._run, name='telemetry_link', daemon=True)
        self._status = STATUS_CONNECTING
        self._since = time.time()
        self._last_received = None
        self._packets = {name: 0 for name in KIND_NAMES.values()}
        self._format_errors = 0
        self._decode_errors = 0
        self._connects = 0
        self._disconnects = 0
        self._last_error = None
        self._logged = {}   # 오류 종류 -> 마지막으로 로그한 문구 (같은 오류를 반복해 찍지 않음)

    def start(self):
        """수신 스레드를 시작한다."""
        self._thread.start()

    def alive(self):
        """수신 스레드가 살아 있는지."""
        return self._thread.is_alive()

    def close(self, timeout=2.0):
        """멈추고 스레드가 끝나기를 기다린다. timeout 안에 끝났으면 True."""
        self._stop.set()
        with self._lock:
            sock = self._sock
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass   # 이미 닫힌 소켓
        if self._thread.ident is not None:
            self._thread.join(timeout)
        return not self._thread.is_alive()

    def view(self):
        """상태 JSON용 값 (작업 23 R7)."""
        with self._lock:
            status, since = self._status, self._since
            idle = time.monotonic() - self._activity
            if status == STATUS_OK and idle > self._silence:
                # 연결은 열려 있지만 아무것도 안 옴: 「중계는 정상」으로 보이지 않게 한다
                status, since = STATUS_SILENT, time.time() - idle + self._silence
            return {
                'mode': 'telemetry', 'host': self.host, 'port': self.port,
                'status': status, 'since': since, 'idle_s': round(idle, 1),
                'last_received': self._last_received, 'packets': dict(self._packets),
                'format_errors': self._format_errors, 'decode_errors': self._decode_errors,
                'connects': self._connects, 'disconnects': self._disconnects,
                'last_error': self._last_error,
            }

    # ------------------------------------------------------------------ 내부
    def _note_error(self, category, text):
        """마지막 오류를 남기고, 같은 종류의 같은 문구는 로그에 다시 찍지 않는다."""
        with self._lock:
            self._last_error = text
            repeated = self._logged.get(category) == text
            self._logged[category] = text
        if not repeated:
            self._log('warning', f'중계 {self.host}:{self.port} {text}')

    def _set_status(self, status):
        with self._lock:
            if self._status != status:
                self._status, self._since = status, time.time()

    def _run(self):
        delay = self._reconnect
        while not self._stop.is_set():
            try:
                sock = socket.create_connection((self.host, self.port), self._connect_timeout)
            except OSError as e:
                self._note_error('connect', f'연결 실패: {e}')
                self._stop.wait(delay)
                delay = min(delay * 2, self._max_reconnect)
                continue
            sock.settimeout(PACKET_TIMEOUT_SEC)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
            with self._lock:
                self._activity = time.monotonic()
                self._sock = sock
                self._connects += 1
                self._logged.pop('connect', None)   # 마지막 오류 문구는 남긴다
            self._set_status(STATUS_OK)
            self._log('info', f'중계 {self.host}:{self.port} 연결됨')
            delay = self._reconnect
            reason = self._serve(sock)
            with self._lock:
                self._sock = None
                self._disconnects += 1
            try:
                sock.close()
            except OSError:
                pass   # 이미 닫힘
            if self._stop.is_set():
                break
            self._set_status(STATUS_LOST)
            self._note_error('lost', f'연결 끊김: {reason} — 다시 접속합니다 (직접 구독으로 우회하지 않음)')
            self._stop.wait(delay)

    def _serve(self, sock):
        """연결 하나에서 패킷을 읽는다. 끝난 이유 문구를 돌려준다."""
        while not self._stop.is_set():
            try:
                readable = select.select([sock], [], [], IDLE_POLL_SEC)[0]
            except (OSError, ValueError) as e:
                return f'소켓 오류: {e}'
            if not readable:
                with self._lock:
                    idle = time.monotonic() - self._activity
                if idle >= self._reconnect_after:
                    # 연결이 열린 채 멈춘 중계(케이블 빠짐 등)는 TCP가 알려 주지 않으므로 직접 닫는다
                    return f'수신 없음 {idle:.0f} s: 멈춘 연결로 보고 닫음'
                continue
            try:
                kind, payload = read_packet(sock)
            except EOFError as e:
                return str(e)
            except FormatError as e:
                with self._lock:
                    self._format_errors += 1
                return f'형식 오류: {e}'
            except OSError as e:
                return f'소켓 오류: {e}'
            with self._lock:
                self._activity = time.monotonic()
            try:
                self._handler(kind, payload)
            except Exception as e:   # noqa: BLE001 — 패킷 하나의 처리 실패는 그 패킷만 버린다
                with self._lock:
                    self._decode_errors += 1
                self._note_error('decode', f'{KIND_NAMES[kind]} 패킷 처리 실패, 버림: {e!r}')
                continue
            with self._lock:
                self._packets[KIND_NAMES[kind]] += 1
                self._last_received = time.time()
        return '종료'
