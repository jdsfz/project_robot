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

새 판 CTM2 (작업 33, D-C4·D-C5). `TelemetryLink(version=2)`일 때만 쓰고, 기본(1)은 위 그대로다.
  머리 10바이트 `!4sBBI`(표식 CTM2, 종류, 로봇, 본문 길이). 로봇 0은 공통, 1은 r1, 2는 r2.
  받는 종류: 0 연결 확인(본문 0바이트, 로봇 0), 1~5(로봇 1·2), 6 지도·7 CCTV 영상·8 CCTV 관측(로봇 0).
  보내는 종류: 9 비상 정지(로봇 0, 본문 = 1바이트(1 켬, 0 해제) + 대상 ASCII: 빈 값 전체, r1, r2).
  - 연결 확인은 수신 시각만 갱신하고 handler에 넘기지 않는다.
  - 어떤 패킷도 silence_sec 동안 오지 않으면 연결을 닫고 다시 접속한다.
  - TCP 접속만으로는 「정상」이 아니다. 그 연결에서 맞는 머리를 처음 받은 뒤에야 정상이고 비상 정지도 그 뒤에만 보낸다
    (SSH 터널은 건너편이 죽어 있어도 접속을 받아 준다).
  - 비상 정지는 막히지 않게 한 번에 보낸다. 보내지 못한 값은 쌓아 두지 않는다 (send_estop).
판이 맞지 않으면(1로 설정했는데 CTM2가 옴, 또는 반대) 「지원하지 않는 전문 판」 형식 오류이고 view의
version_mismatch에 남는다 (맞는 패킷을 받을 때까지).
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

# ---- CTM2 (작업 33) ----
HEADER_V2 = struct.Struct('!4sBBI')
MAGIC_V2 = b'CTM2'
KIND_HEARTBEAT, KIND_MAP, KIND_CCTV_IMAGE, KIND_CCTV_OBSERVATIONS, KIND_ESTOP = 0, 6, 7, 8, 9
KIND_NAMES_V2 = {KIND_HEARTBEAT: 'heartbeat', **KIND_NAMES, KIND_MAP: 'map',
                 KIND_CCTV_IMAGE: 'cctv_image', KIND_CCTV_OBSERVATIONS: 'cctv_observations'}
ROBOT_SHARED = 0
ROBOT_IDS = {1: 'r1', 2: 'r2'}                 # 머리의 로봇 번호 -> 로봇 ID
ESTOP_TARGETS = ('',) + tuple(ROBOT_IDS.values())
VERSIONS = (1, 2)
MAGICS = {1: MAGIC, 2: MAGIC_V2}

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


class VersionError(FormatError):
    """표식이 CTM으로 시작하지만 설정한 판이 아니다 (지원하지 않는 전문 판)."""


class Dropped(Exception):
    """
    handler가 「형식은 맞지만 쓰지 않는 패킷」을 버릴 때 낸다 (CTM2).

    처리 실패(decode_errors)와 따로 센다. reason은 view의 dropped_by 키가 된다.
    """

    def __init__(self, reason):
        super().__init__(reason)
        self.reason = reason


class NotAccepted(Dropped):
    """
    handler가 「설정으로 꺼 둔 입력의 패킷」을 받지 않을 때 낸다 (CTM2, 작업 35 R1).

    오류가 아니다: 중계는 보내는데 이쪽 설정이 그 종류를 받지 않을 뿐이다. 전부터 있던 dropped·dropped_by에는
    그대로 세고(키의 뜻을 바꾸지 않음), 그 가운데 이것만 not_accepted·not_accepted_by에 한 번 더 센다.
    마지막 오류 문구(last_error)는 바꾸지 않고 로그는 사유마다 한 번, info로만 남긴다.
    """


def check_version(value):
    """telemetry_version을 검사한다. 정수 1·2가 아니면 ValueError (조용히 1로 바꾸지 않는다)."""
    if type(value) is not int or value not in VERSIONS:
        raise ValueError(f'telemetry_version={value!r}: 1(CTM1) 또는 2(CTM2)만 지원한다')
    return value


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
            raise VersionError(f'지원하지 않는 전문 판: 표식 {magic!r} (지원: {MAGIC!r})')
        raise FormatError(f'표식이 맞지 않음: {magic!r}')
    if kind not in KIND_NAMES:
        raise FormatError(f'모르는 종류: {kind}')
    if not 1 <= length <= MAX_PAYLOAD:
        raise FormatError(f'본문 길이가 범위 밖: {length} (1..{MAX_PAYLOAD})')
    return kind, length


def parse_header_v2(raw):
    """
    CTM2 머리 10바이트를 (종류, 로봇 번호, 본문 길이)로. 형식이 틀리면 FormatError.

    종류·로봇·길이 조합: 0은 로봇 0·길이 0, 1~5는 로봇 1·2, 6·7·8은 로봇 0. 0이 아닌 종류의 길이는
    1..MAX_PAYLOAD. 비상 정지(9)는 보내기만 하는 종류라 받으면 모르는 종류다.
    """
    magic, kind, robot, length = HEADER_V2.unpack(raw)
    if magic != MAGIC_V2:
        if magic.startswith(MAGIC_PREFIX):
            raise VersionError(f'지원하지 않는 전문 판: 표식 {magic!r} (지원: {MAGIC_V2!r})')
        raise FormatError(f'표식이 맞지 않음: {magic!r}')
    if kind not in KIND_NAMES_V2:
        raise FormatError(f'모르는 종류: {kind}')
    allowed = tuple(ROBOT_IDS) if kind in KIND_NAMES else (ROBOT_SHARED,)
    if robot not in allowed:
        raise FormatError(f'종류 {kind}의 로봇 번호가 맞지 않음: {robot} (허용 {allowed})')
    if kind == KIND_HEARTBEAT:
        if length != 0:
            raise FormatError(f'연결 확인의 본문 길이가 0이 아님: {length}')
    elif not 1 <= length <= MAX_PAYLOAD:
        raise FormatError(f'본문 길이가 범위 밖: {length} (1..{MAX_PAYLOAD})')
    return kind, robot, length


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


def read_packet_v2(sock):
    """CTM2 패킷 하나를 (종류, 로봇 번호, 본문)으로 읽는다. 연결 확인은 본문이 빈 바이트다."""
    kind, robot, length = parse_header_v2(recv_exact(sock, HEADER_V2.size))
    return kind, robot, (recv_exact(sock, length) if length else b'')


def encode_packet(kind, payload, magic=MAGIC):
    """시험·가짜 서버용 패킷 만들기. 검사하지 않고 그대로 쌓는다."""
    return HEADER.pack(magic, kind, len(payload)) + bytes(payload)


def encode_packet_v2(kind, payload=b'', robot=ROBOT_SHARED, magic=MAGIC_V2):
    """시험·가짜 서버용 CTM2 패킷 만들기. 검사하지 않고 그대로 쌓는다."""
    return HEADER_V2.pack(magic, kind, robot, len(payload)) + bytes(payload)


def encode_estop(on, target=''):
    """
    비상 정지 패킷(종류 9, 관제 → 중계)을 만든다.

    on은 bool만, target은 ''(전체)·'r1'·'r2'만 받는다. 아니면 ValueError (다른 값으로 바꿔 보내지 않는다).
    """
    if type(on) is not bool:
        raise ValueError(f'비상 정지 값은 bool이어야 한다: {on!r}')
    if type(target) is not str or target not in ESTOP_TARGETS:
        raise ValueError(f'모르는 비상 정지 대상: {target!r} (허용 {ESTOP_TARGETS})')
    body = bytes([1 if on else 0]) + target.encode('ascii')
    return HEADER_V2.pack(MAGIC_V2, KIND_ESTOP, ROBOT_SHARED, len(body)) + body


class TelemetryLink:
    """
    중계 TCP 클라이언트 스레드.

    handler(kind, payload)는 수신 스레드에서 불린다. 거기서 예외가 나면 그 패킷만 버리고(decode_errors) 연결은
    그대로 둔다. view()는 다른 스레드에서 불러도 된다.

    version=2 (CTM2): handler(kind, payload, robot)로 부른다 (robot은 머리의 로봇 번호, 연결 확인은 넘기지
    않음). handler가 Dropped를 내면 처리 실패가 아니라 「버린 패킷」으로 센다. 그 가운데 NotAccepted는
    설정으로 꺼 둔 입력이라 받지 않은 것으로 따로 세고 오류 문구를 남기지 않는다. send_estop()은 어느
    스레드에서 불러도 된다.

    잠금: _lock은 상태 값(수신 스레드가 쓰고 view·send_estop이 읽음), _send_lock은 소켓에 쓰는 일만 지킨다
    (보내는 스레드는 여럿일 수 있다: HTTP 요청, 1 s 반복 타이머). 수신 스레드는 소켓에 쓰지 않는다.
    _send_lock을 쥔 채 _lock을 잡는 순서만 쓰고 그 반대는 없다.
    """

    def __init__(self, host, port, handler, log=None, reconnect_sec=RECONNECT_SEC,
                 max_reconnect_sec=MAX_RECONNECT_SEC, connect_timeout=CONNECT_TIMEOUT_SEC,
                 silence_sec=SILENCE_SEC, reconnect_after_sec=None, version=1):
        """
        silence_sec: 연결은 열려 있는데 패킷이 이만큼 없으면 상태가 silent.

        reconnect_after_sec: 이만큼 없으면 멈춘 연결로 보고 닫고 다시 접속한다. 기본은 1판 max(15, silence × 5),
        2판 silence_sec (연결 확인이 1 s마다 오므로 그만큼 없으면 끊긴 것으로 본다. 작업 33 R5).
        """
        self.host, self.port = host, port
        self.version = check_version(version)
        self._silence = silence_sec
        if reconnect_after_sec is not None:
            self._reconnect_after = reconnect_after_sec
        elif self.version == 1:
            self._reconnect_after = max(15.0, silence_sec * 5)
        else:
            self._reconnect_after = silence_sec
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
        names = KIND_NAMES if self.version == 1 else KIND_NAMES_V2
        self._packets = {name: 0 for name in names.values()}
        self._version_mismatch = None   # 판이 다른 전문을 받았을 때의 문구 (맞는 패킷이 오면 지움)
        # ---- 2판 전용 ----
        self._ready = False             # 지금 연결에서 맞는 머리를 받았는지 (그 뒤에만 정상·송신)
        self._dropped = 0               # 형식은 맞지만 버린 패킷 수
        self._dropped_by = {}           # 버린 사유 -> 수
        self._not_accepted = 0          # 위 가운데 설정으로 꺼 둔 입력이라 받지 않은 패킷 수 (오류 아님)
        self._not_accepted_by = {}      # 받지 않은 사유 -> 수
        self._send_lock = threading.Lock()
        self._estop_sent = 0            # 소켓에 넘긴 비상 정지 패킷 수
        self._estop_failures = 0        # 보내지 못한 비상 정지 패킷 수
        self._last_estop = None         # (값, 대상 목록, 단조 시각, 벽시계)
        self._last_estop_failure = None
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
                'version': self.version, 'version_mismatch': self._version_mismatch,
                **self._view_v2(),
            }

    def _view_v2(self):
        """2판에서만 더하는 값 (작업 33 R10). _lock을 쥔 채 부른다."""
        if self.version == 1:
            return {}
        last = None
        if self._last_estop is not None:
            on, targets, t_mono, wall = self._last_estop
            last = {'on': on, 'targets': list(targets), 'wall': wall,
                    'age_s': round(time.monotonic() - t_mono, 1)}
        return {
            'ready': self._ready, 'dropped': self._dropped, 'dropped_by': dict(self._dropped_by),
            'not_accepted': self._not_accepted, 'not_accepted_by': dict(self._not_accepted_by),
            'estop_sent': self._estop_sent, 'estop_send_failures': self._estop_failures,
            'last_estop': last, 'last_estop_failure': self._last_estop_failure,
        }

    def current(self):
        """
        (접속 순번, 지금 연결이 쓸 수 있는지)를 돌려준다.

        접속 순번은 TCP 접속이 될 때마다 1씩 는다. 값을 받은 연결이 지금 연결인지 가릴 때 쓴다 (작업 33 R8).
        1판은 TCP가 붙어 있으면 쓸 수 있는 것으로 본다.
        """
        with self._lock:
            if self.version == 1:
                return self._connects, self._sock is not None
            return self._connects, self._ready

    def send_estop(self, items):
        """
        비상 정지(종류 9)를 지금 연결로 보낸다. items는 [(on, target)]. 보냈으면 None, 못 보냈으면 사유 문구.

        기다리지 않는다: 연결이 없거나, 이 연결에서 아직 아무것도 받지 못했거나, 소켓이 지금 전부 받아 주지
        않으면 실패다. 실패한 값은 쌓아 두지 않으며 다시 보낼지는 부른 쪽이 정한다 (작업 33 R7). 일부만 나간
        경우에는 반쪽 패킷이 남지 않게 연결을 끊는다. 「보냈다」는 이 PC의 소켓에 넘겼다는 뜻이고 로봇이
        받았다는 뜻이 아니다.
        """
        if self.version != 2:
            raise ValueError('비상 정지 전문은 2판(CTM2)에서만 보낸다')
        items = [(on, target) for on, target in items]
        data = b''.join(encode_estop(on, target) for on, target in items)
        if not items:
            return None
        with self._send_lock:
            with self._lock:
                sock, ready = self._sock, self._ready
            if sock is None:
                problem = '중계 끊김'
            elif not ready:
                problem = '중계 연결 확인 전 (이 연결에서 아직 받은 것이 없음)'
            else:
                problem = self._send_now(sock, data)
            now, wall = time.monotonic(), time.time()
            with self._lock:
                if problem is None:
                    self._estop_sent += len(items)
                    self._last_estop = (items[-1][0], [t for _, t in items], now, wall)
                else:
                    self._estop_failures += len(items)
                    self._last_estop_failure = {
                        'on': items[-1][0], 'targets': [t for _, t in items], 'wall': wall,
                        'reason': problem}
        return problem

    @staticmethod
    def _send_now(sock, data):
        """막히지 않고 한 번에 보낸다. 다 보냈으면 None, 아니면 사유. 일부만 나갔으면 연결을 끊는다."""
        try:
            sent = sock.send(data, socket.MSG_DONTWAIT)
        except (BlockingIOError, InterruptedError):
            return '소켓이 지금 받지 못함 (보내기 대기열 가득 참)'
        except (OSError, ValueError) as e:
            return f'소켓 오류: {e}'
        if sent == len(data):
            return None
        try:
            # 반쪽 패킷 뒤에 다른 값을 이어 보내면 전문이 어긋난다: 끊고 다시 접속하게 한다
            sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass   # 이미 닫힌 소켓
        return f'일부만 보내짐 ({sent}/{len(data)} 바이트): 연결을 끊음'

    # ------------------------------------------------------------------ 내부
    def _note_error(self, category, text):
        """마지막 오류를 남기고, 같은 종류의 같은 문구는 로그에 다시 찍지 않는다."""
        with self._lock:
            self._last_error = text
            repeated = self._logged.get(category) == text
            self._logged[category] = text
        if not repeated:
            self._log('warning', f'중계 {self.host}:{self.port} {text}')

    def _note_not_accepted(self, reason, text):
        """꺼 둔 입력의 패킷을 사유마다 한 번만 info로 남긴다. 오류가 아니라 last_error는 건드리지 않는다."""
        key = f'off:{reason}'
        with self._lock:
            seen = key in self._logged
            self._logged[key] = text
        if not seen:
            self._log('info', f'중계 {self.host}:{self.port} {text} (오류 아님, 이후 같은 사유는 적지 않음)')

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
                self._ready = False
                self._connects += 1
                self._logged.pop('connect', None)   # 마지막 오류 문구는 남긴다
            if self.version == 1:
                self._set_status(STATUS_OK)
                self._log('info', f'중계 {self.host}:{self.port} 연결됨')
            # 2판은 맞는 머리를 처음 받은 뒤에야 「정상」이다 (_serve). 그 전에는 앞 상태(연결 중·끊김) 그대로
            delay = self._reconnect
            reason = self._serve(sock)
            with self._lock:
                self._sock = None
                self._ready = False
                self._disconnects += 1
            if self.version == 2:
                try:
                    # 아직 나가지 못한 비상 정지 바이트를 버리고 닫는다 (늦게 닿는 해제를 만들지 않음)
                    sock.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack('ii', 1, 0))
                except OSError:
                    pass   # 이미 닫힌 소켓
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
                if self.version == 1:
                    kind, payload = read_packet(sock)
                    args = (kind, payload)
                else:
                    kind, robot, payload = read_packet_v2(sock)
                    args = (kind, payload, robot)
            except EOFError as e:
                return str(e)
            except FormatError as e:
                with self._lock:
                    self._format_errors += 1
                    if isinstance(e, VersionError):
                        self._version_mismatch = str(e)
                return f'형식 오류: {e}'
            except OSError as e:
                return f'소켓 오류: {e}'
            name = (KIND_NAMES if self.version == 1 else KIND_NAMES_V2)[kind]
            with self._lock:
                self._activity = time.monotonic()
                self._version_mismatch = None
                first = self.version == 2 and not self._ready
                self._ready = True
            if first:
                self._set_status(STATUS_OK)
                self._log('info', f'중계 {self.host}:{self.port} 연결됨 (CTM2)')
            if kind == KIND_HEARTBEAT and self.version == 2:
                # 연결 확인: 수신 시각만 갱신한다. 어떤 입력의 값·시각도 바꾸지 않는다 (작업 33 R5)
                with self._lock:
                    self._packets[name] += 1
                    self._last_received = time.time()
                continue
            try:
                self._handler(*args)
            except Dropped as e:
                off = isinstance(e, NotAccepted)
                with self._lock:
                    self._dropped += 1
                    self._dropped_by[e.reason] = self._dropped_by.get(e.reason, 0) + 1
                    if off:
                        self._not_accepted += 1
                        seen = self._not_accepted_by.get(e.reason, 0)
                        self._not_accepted_by[e.reason] = seen + 1
                if off:
                    self._note_not_accepted(e.reason, f'{name} 패킷 받지 않음: {e.reason}')
                else:
                    self._note_error(f'drop:{e.reason}', f'{name} 패킷 버림: {e.reason}')
                continue
            except Exception as e:   # noqa: BLE001 — 패킷 하나의 처리 실패는 그 패킷만 버린다
                with self._lock:
                    self._decode_errors += 1
                self._note_error('decode', f'{name} 패킷 처리 실패, 버림: {e!r}')
                continue
            with self._lock:
                self._packets[name] += 1
                self._last_received = time.time()
        return '종료'
