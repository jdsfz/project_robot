"""
C 관제 전달 서버 (telemetry_server).

D가 A·B ROS 입력을 직접 구독하지 않고 C에서 받도록 한 곳에 모아 TCP로 넘긴다. C 임의, 다른 파트 미합의 (12-21 main 지시 공유 계약, 시험용).

구독 (D console_node와 같은 토픽·QoS, 로봇 1대 r1·접두어 없음)
  /perception/observations  TargetObservationArray  RELIABLE KEEP_LAST 10
  /camera/image_raw         sensor_msgs/Image       RELIABLE KEEP_LAST 1 (C 임의)
                            camera_transport=raw (기본) 일 때만
  /camera/image_raw/compressed  CompressedImage     BEST_EFFORT KEEP_LAST 1 (C 임의)
                            camera_transport=compressed 일 때만
  /odom                     nav_msgs/Odometry       depth 10
  /robot/status             RobotStatus             RELIABLE KEEP_LAST 10
  /safety/stop_reason       std_msgs/UInt8          depth 10

내보내기: 127.0.0.1:C_TELEMETRY_PORT(기본 18766)의 TCP 손님마다 telemetry_wire 패킷.
  - B 관측은 원문을 종류 2로 그대로 보낸다 (C가 고치거나 줄이지 않음).
  - 영상은 라벨·박스를 그리지 않는다. 작업자 스레드가 최신 1장만 남겨 단조 시계 격자로 최대
    TARGET_FPS(15)까지 telemetry_image.JpegEncoder(jpeg_quality=80)로 압축하고, 원래 영상 header를
    그대로 쓴 CompressedImage(종류 1)로 보낸다. 같은 영상(stamp·frame_id)은 다시 보내지 않는다.
    화면의 라벨·박스 표시는 D가 B 관측(종류 2)으로 한다.
  - camera_transport=compressed (실물 Pi 용. C 임의, 다른 파트 미합의): 압축 토픽 하나만 구독하고
    비압축 토픽은 구독하지 않는다. 토픽 이름은 A real.launch.py 의 remap, 값 이름은 D console_node 의
    camera_transport 와 같다. 받은 JPEG 바이트를 다시 압축하지 않고 그대로 넘긴다 (같은 작업자: 최대
    fps, 같은 영상 버리기, 원래 header, format 은 전처럼 'jpeg'). cv2·numpy 를 쓰지 않는다.
    format 이 JPEG 가 아니거나, 비었거나, JPEG 시작(FF D8 FF)·끝(FF D9) 표시가 없는 영상은 버리고
    다음 영상을 기다린다 (rejected). 그림 내용은 풀어 보지 않는다.
  - 손님은 접속한 뒤 publish된 값만 받는다 (지난 값 재전송 없음).
  - 손님마다 종류별 최신 1개만 담아 둔다 (느린 손님은 덮어써서 버림). ROS 콜백은
    소켓을 기다리지 않는다. 손님이 끊기거나 보내기가 send_timeout을 넘으면 그 손님만 정리한다.
기존 C 임무 TCP(d_link)와 D의 비상 정지 직접 출력은 바꾸지 않는다.

CTM2 (D-C4·D-C5 수용. C_TELEMETRY_VERSION=2 를 준 때만. 주지 않으면 위 CTM1 그대로다)
  전문은 telemetry_wire 의 CTM2, ROS 구독·정지 발행은 telemetry_ros2.install 이 만든다 (이 파일은
  CTM2 에서 구독을 만들지 않는다). D 정식 수신기는 input_link=telemetry, telemetry_version=2에서 CTM2를 받는다 (#146).
  실물·다른 장비에서 확인하지 않았다 (같은 PC 의 loopback 모의만).
  - 로봇: C_TELEMETRY_ROBOTS 기본 r1 (실물 1대, 접두어 없음). r1,r2 는 가상 시험 전용 (/r1 /r2).
    CTM1 에 r1,r2 를 주면 시작을 거부한다 (CTM1 은 로봇을 가리지 못함).
  - 양방향: 손님마다 보내기 스레드와 읽기 스레드를 따로 둔다. 보내기가 막혀도 정지 요청은 읽는다.
  - heartbeat(종류 0, 본문 없음): 손님마다 마지막으로 무엇이든 보낸 뒤 1 s 동안 보낸 것이 없으면
    보낸다. 값이 계속 나가면 따로 보내지 않는다 (1 s 는 D-C4 #4 의 잠정값, C·D 임의).
  - 지도(종류 6): 마지막 지도 1개를 캐시한다. 손님이 접속하면 바로 한 번 보내고, 그 뒤에는 바이트가
    달라졌을 때만 보낸다 (stamp 만 달라도 달라진 것으로 본다). 받은 적이 없으면 보내지 않는다.
    4194304 바이트를 넘는 지도는 보내지 않고 로그에 남기며, 캐시도 비운다 (옛 지도를 지금 것처럼
    주지 않으려는 것. C 임의, 다른 파트 미합의).
  - 다른 값은 CTM1 처럼 (종류, 로봇)별 최신 1개만 담고 접속 전 값은 다시 보내지 않는다. 보내는
    순서는 SEND_PRIORITY (C 임의): 같은 급에서는 먼저 기다린 것부터라 r1·r2·CCTV 가 서로 굶기지 않는다.
  - 정지(종류 9, 관제 → 중계): 손님이 보낸 것은 이것만 받는다. 받을 때마다 바로 on_estop(on, target)
    에 넘긴다 (모으거나 미루거나 걸러 내지 않음, 응답도 보내지 않음). 대상은 '' (전체) 또는 설정된
    로봇만 받고, 설정에 없는 대상은 '전체'로 넓히지 않고 버린 뒤 로그에 남긴다. 정지가 아닌 패킷·틀린
    값을 보낸 손님은 끊는다. 손님이 끊기거나 서버가 끝날 때 마지막 요청을 다시 내거나 정지를 풀지
    않는다 (재생·자동 해제 없음). 중계가 스스로 켜거나 푸는 일은 없다.
    늦은 해제 버리기 (C 임의, 다른 파트 미합의): 중계 프로세스가 멈췄다 다시 돌면 (SIGSTOP·절전 등)
    멈춘 동안 관제가 보낸 요청이 소켓에 쌓여 있다. 그 사이 관제는 중계가 끊긴 것으로 보고 연결을
    닫았을 수 있으므로, 읽기 루프가 STALL_SEC(2 s = D 의 3 s 판정 - heartbeat 1 s) 넘게 멈춰 있었으면
    쌓인 요청 가운데 해제는 넘기지 않고 버리고 그 연결을 끊어 다시 접속하게 한다. 켬은 막지 않고
    바로 넘긴다. PARTIAL_SEC(1 s) 넘게 끝나지 않은 패킷이 남아 있어도 넘기지 않고 끊는다.
    한계: 중계는 돌고 있는데 사이의 터널·망만 늦게 전한 요청은 가려내지 못한다 (보낸 시각이 전문에 없음).
    원격 정지는 망과 이 중계에 기대는 보조 수단이다. 로봇의 safety_monitor 와 현장 정지가 우선이다.
  - 127.x.x.x 에서만 열고 loopback 이 아닌 상대는 받지 않는다 (인증 없음). 원격 PC 는 SSH 포트
    넘김으로 받는다 (D-C5 #1).

실행: python3 -m robot_mission.telemetry_server --ros-args -p use_sim_time:=true
      python3 -m robot_mission.telemetry_server --ros-args -p camera_transport:=compressed
      C_TELEMETRY_VERSION=2 python3 -m robot_mission.telemetry_server
"""
import ipaddress
import os
import select
import socket
import threading
import time

from robot_mission import telemetry_wire as wire

MAX_CLIENTS = 4                 # C 임의
PEER_CHECK_SEC = 0.5           # C 임의: 보낼 것이 없을 때 끊김 확인 주기
SEND_TIMEOUT_SEC = 2.0          # C 임의: 한 패킷 보내기가 이보다 오래 막히면 그 손님을 끊음
TARGET_FPS = 15.0               # C 임의, 다른 파트 미합의: 영상 최대 전달 fps (A sim 카메라 15 Hz)
JPEG_QUALITY = 80               # C 임의, 다른 파트 미합의
STATS_WINDOW = 31               # 최근 fps 계산에 쓰는 보낸 시각 수
CAMERA_TRANSPORTS = ('raw', 'compressed')   # D console_node camera_transport 와 같은 값
COMPRESSED_TOPIC = '/camera/image_raw/compressed'   # A real.launch.py usb_cam remap 과 같은 이름
SEND_ORDER = (wire.KIND_STOP_REASON, wire.KIND_ROBOT_STATUS, wire.KIND_OBSERVATIONS,
              wire.KIND_ODOM, wire.KIND_IMAGE)
VERSIONS = (1, 2)               # 1 CTM1 (기본), 2 CTM2
HEARTBEAT_IDLE_SEC = 1.0        # D-C4 #2: 손님에게 이만큼 보낸 것이 없으면 heartbeat (잠정, C·D 임의)
ESTOP_LOG_SEC = 5.0             # C 임의: 같은 정지 요청 로그를 다시 적는 간격 (전달은 매번 한다)
# on_estop 이 돌려줄 수 있는 결과 (C 임의, 다른 파트 미합의). _estop() 참고
ESTOP_DELIVERED = 'delivered'       # 요청한 로봇 모두에 냈다
ESTOP_FAILED = 'failed'             # 하나라도 내지 못했다 (전체 요청의 일부 실패 포함)
ESTOP_UNDELIVERED = 'undelivered'   # 받을 쪽이 닫혀 있어 내지 않았다
ESTOP_REJECTED = 'rejected'         # 대상을 몰라 내지 않았다
ESTOP_MESSAGES = {
    ESTOP_DELIVERED: 'forwarded',
    ESTOP_FAILED: 'on_estop failed to publish to all requested robots',
    ESTOP_UNDELIVERED: 'on_estop closed, not forwarded',
    ESTOP_REJECTED: 'on_estop refused the target, not forwarded',
}
# 아래 넷은 C 임의, 다른 파트 미합의 (늦은 해제 버리기)
READ_TICK_SEC = 0.2             # 읽기 루프가 시각을 다시 재는 주기
STALL_SEC = 2.0                 # 읽기 루프가 이만큼 멈춰 있었으면 쌓인 해제를 버린다 (D 3 s - heartbeat 1 s)
PARTIAL_SEC = 1.0               # 끝나지 않은 정지 패킷을 이만큼 넘게 기다리지 않는다
DRAIN_MAX = 1 << 20             # 멈춘 뒤 한 번에 읽어 들이는 쌓인 요청의 한도 (바이트)
# 보내는 급 (작을수록 먼저). CTM1 종류는 SEND_ORDER 와 같은 순서다. C 임의, 다른 파트 미합의:
# CCTV 관측은 B 관측과, CCTV 영상은 로봇 영상과 같은 급, 지도는 영상 앞.
SEND_PRIORITY = {wire.KIND_STOP_REASON: 0, wire.KIND_ROBOT_STATUS: 1,
                 wire.KIND_OBSERVATIONS: 2, wire.KIND_CCTV_OBSERVATIONS: 2,
                 wire.KIND_ODOM: 3, wire.KIND_MAP: 4,
                 wire.KIND_IMAGE: 5, wire.KIND_CCTV_IMAGE: 5}


def loopback_host(host):
    """IPv4 loopback 주소(127.x.x.x)이면 True. 이름('localhost')·빈 값·다른 주소는 False."""
    try:
        return ipaddress.IPv4Address(host).is_loopback
    except (ValueError, TypeError):
        return False


def check_setup(version, robots):
    """판·로봇 목록이 맞지 않으면 ValueError. 맞으면 로봇 목록을 tuple 로 돌려준다."""
    if type(version) is not int or version not in VERSIONS:
        raise ValueError(f'telemetry version={version!r}: 1(CTM1) 또는 2(CTM2)만 지원한다')
    robots = tuple(robots)
    if not robots or len(set(robots)) != len(robots) or \
            any(r not in wire.ROBOT_CODES for r in robots):
        raise ValueError(f'telemetry robots={robots!r}: {tuple(wire.ROBOT_CODES)} 가운데서만 고른다')
    if version == 1 and robots != ('r1',):
        raise ValueError(f'telemetry robots={robots!r}: CTM1 은 로봇을 가리지 못한다 '
                         f'(r1 하나만). 2대는 {wire.VERSION_ENV}=2 에서만 쓴다')
    return robots


def stall_clock():
    """읽기 루프가 멈췄는지 재는 시계(초). 프로세스가 멈춘 동안에도, 되는 곳에서는 절전 동안에도 흐른다."""
    try:
        return time.clock_gettime(time.CLOCK_BOOTTIME)
    except (AttributeError, OSError):
        return time.monotonic()


class _Bytes:
    """wire.recv_estop 에 소켓 대신 넘기는 바이트 묶음."""

    def __init__(self, data):
        self.data, self.pos = data, 0

    def recv(self, n):
        chunk = bytes(self.data[self.pos:self.pos + n])
        self.pos += len(chunk)
        return chunk


def _parse(buf):
    """
    Buf 앞의 온전한 정지 요청을 꺼내 ([(on, target), ...], 형식 오류 또는 '')로 돌려준다.

    꺼낸 만큼 buf 에서 지운다. 끝나지 않은 뒷부분은 buf 에 남긴다.
    """
    out = []
    while buf:
        src = _Bytes(buf)
        try:
            out.append(wire.recv_estop(src))
        except EOFError:
            break
        except ValueError as exc:
            return out, str(exc)
        del buf[:src.pos]
    return out, ''


class _Client:
    """
    손님 하나. (종류, 로봇)별 최신 패킷 1개만 보관하고 전용 스레드가 보낸다.

    CTM2(on_estop 을 준 때)에서는 읽기 스레드를 따로 둔다. 보내기가 막혀 있어도 정지 요청은 바로
    읽어 넘긴다. CTM1 에서는 전처럼 손님이 보낸 바이트를 쓰지 않고 버린다.
    """

    def __init__(self, sock, addr, on_close, send_timeout, *, kinds=wire.KINDS, heartbeat=None,
                 heartbeat_idle=HEARTBEAT_IDLE_SEC, on_estop=None, clock=time.monotonic,
                 stall_clock=stall_clock):
        self.sock = sock
        self.addr = addr
        self._on_close = on_close
        self._on_estop = on_estop             # on_estop(client, on, target, late). None: 읽지 않음
        self._stall_clock = stall_clock
        self._beat_at = None                  # 읽기 루프가 마지막으로 시각을 잰 때
        self._heartbeat = heartbeat           # 보낼 heartbeat 패킷. None 이면 보내지 않음 (CTM1)
        self._heartbeat_idle = heartbeat_idle
        self._clock = clock
        self._cond = threading.Condition()
        self._slots = {}                      # (종류, 로봇) → [기다리기 시작한 순번, 패킷]
        self._seq = 0
        self._closed = False
        self._last_send = clock()             # 마지막으로 무엇이든 보낸 시각 (접속 시각에서 시작)
        self.problem = ''                     # 손님이 보낸 패킷이 틀려 끊었으면 그 이유
        self.sent = {k: 0 for k in kinds}
        self.replaced = {k: 0 for k in kinds}
        sock.settimeout(send_timeout)
        self.thread = threading.Thread(target=self._run, name=f'telemetry-send-{addr}',
                                       daemon=True)
        self.reader = None
        if on_estop is not None:
            self.reader = threading.Thread(target=self._read, name=f'telemetry-recv-{addr}',
                                           daemon=True)

    def start(self):
        self.thread.start()
        if self.reader is not None:
            self.reader.start()

    def offer(self, kind, packet, robot=0):
        """막히지 않음. 아직 못 보낸 같은 (종류, 로봇)이 있으면 덮어쓴다 (기다린 순번은 그대로)."""
        with self._cond:
            if self._closed:
                return
            slot = self._slots.get((kind, robot))
            if slot is None:
                self._seq += 1
                self._slots[(kind, robot)] = [self._seq, packet]
            else:
                self.replaced[kind] += 1
                slot[1] = packet
            self._cond.notify()

    def _idle_wait(self):
        """보낼 것이 없을 때 기다릴 초. heartbeat 를 보내는 손님은 다음 heartbeat 때까지만."""
        if self._heartbeat is None:
            return PEER_CHECK_SEC
        due = self._last_send + self._heartbeat_idle - self._clock()
        return min(PEER_CHECK_SEC, max(0.0, due))

    def _take(self):
        while True:
            with self._cond:
                if not self._slots and not self._closed:
                    self._cond.wait(self._idle_wait())
                if self._closed:
                    return None
                if self._slots:
                    # 급한 종류 먼저, 같은 급에서는 먼저 기다린 것부터 (한 로봇·영상이 굶지 않게)
                    key = min(self._slots,
                              key=lambda k: (SEND_PRIORITY[k[0]], self._slots[k][0]))
                    return key[0], self._slots.pop(key)[1]
                if self._heartbeat is not None and \
                        self._clock() - self._last_send >= self._heartbeat_idle:
                    return wire.KIND_HEARTBEAT, self._heartbeat
            # 보낼 것이 없을 때도 끊긴 손님을 정리 (읽기 스레드가 있으면 그쪽이 본다)
            if self.reader is None and self._peer_closed():
                return None

    def _peer_closed(self):
        """손님이 닫았으면 True. 손님이 보낸 바이트는 쓰지 않고 버린다 (CTM1)."""
        # settimeout 소켓의 recv는 MSG_DONTWAIT여도 시간 제한까지 기다리므로 select로 먼저 본다
        try:
            readable, _, _ = select.select([self.sock], [], [], 0)
            if not readable:
                return False
            return self.sock.recv(4096) == b''
        except (BlockingIOError, InterruptedError, socket.timeout):
            return False
        except (OSError, ValueError):
            return True

    def _run(self):
        try:
            while True:
                item = self._take()
                if item is None:
                    return
                self.sock.sendall(item[1])
                self._last_send = self._clock()
                self.sent[item[0]] += 1
        except OSError:
            pass
        finally:
            self.close()

    def _beat(self):
        """읽기 루프가 지난 확인 뒤 STALL_SEC 넘게 멈춰 있었으면 그 초, 아니면 0.0."""
        now = self._stall_clock()
        gap, self._beat_at = now - self._beat_at, now
        return gap if gap >= STALL_SEC else 0.0

    def _drain(self, buf):
        """지금 소켓에 쌓여 있는 것을 기다리지 않고 buf 에 모두 옮긴다."""
        try:
            while len(buf) < DRAIN_MAX and select.select([self.sock], [], [], 0)[0]:
                chunk = self.sock.recv(65536)
                if not chunk:
                    return
                buf += chunk
        except (OSError, ValueError):
            pass

    def _late(self, packets, buf, stalled):
        """
        읽기 루프가 stalled 초 멈춰 있었다: 그동안 쌓인 요청은 언제 보낸 것인지 알 수 없다.

        켬은 바로 넘기고 해제는 버리게 표시해 넘긴 뒤 (late), 이 연결을 끊어 다시 접속하게 한다.
        """
        self._drain(buf)
        more, _ = _parse(buf)
        for on, target in packets + more:
            self._on_estop(self, on, target, stalled)
        self.problem = f'read loop stalled {stalled:.1f} s, late releases are not forwarded'

    def _read(self):
        """
        CTM2 역방향: 정지 요청만 받는다. 받을 때마다 바로 넘기고 모으거나 미루지 않는다.

        READ_TICK_SEC 마다 시각을 재서 이 루프가 멈춰 있었는지 본다 (_late). 해제는 넘기기 바로 전에
        한 번 더 잰다.
        """
        buf, partial_at = bytearray(), None
        self._beat_at = self._stall_clock()
        try:
            while True:
                with self._cond:
                    if self._closed:
                        return
                readable = select.select([self.sock], [], [], READ_TICK_SEC)[0]
                stalled = self._beat()
                if stalled:
                    self._late([], buf, stalled)
                    return
                if readable:
                    chunk = self.sock.recv(65536)
                    if not chunk:               # 끊김. 읽다 만 패킷은 버린다 (넘기지 않음)
                        return
                    buf += chunk
                packets, problem = _parse(buf)
                for i, (on, target) in enumerate(packets):
                    stalled = 0.0 if on else self._beat()
                    if stalled:
                        self._late(packets[i:], buf, stalled)
                        return
                    self._on_estop(self, on, target, 0.0)
                if problem:                     # 정지가 아닌 패킷·틀린 값: 이 손님을 끊는다
                    self.problem = problem
                    return
                if not buf:
                    partial_at = None
                elif packets or partial_at is None:
                    partial_at = self._beat_at
                elif self._beat_at - partial_at >= PARTIAL_SEC:
                    self.problem = f'estop packet not finished in {PARTIAL_SEC:g} s'
                    return
        except (OSError, ValueError):           # 끊김, 또는 다른 스레드가 소켓을 닫음
            pass
        finally:
            self.close()

    def close(self):
        with self._cond:
            if self._closed:
                return
            self._closed = True
            self._slots.clear()
            self._cond.notify_all()
        try:
            self.sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self.sock.close()
        self._on_close(self)

    def join(self, timeout=2.0):
        for t in (self.thread, self.reader):
            if t is not None and t.is_alive() and t is not threading.current_thread():
                t.join(timeout=timeout)


class TelemetryHub:
    """
    ROS와 무관한 TCP 쪽. publish()는 ROS 콜백·그리기 작업자에서 부르며 막히지 않는다.

    version 1(기본)은 CTM1 그대로다. version 2(CTM2)는 모듈 설명의 'CTM2' 항목대로 heartbeat·
    지도 캐시·정지 요청 받기를 더한다. on_estop(on: bool, target: str)은 나중에 hub.on_estop 에
    넣어도 된다 (telemetry_ros2.install 이 넣는다). on_estop 이 돌려준 값은 _estop() 에서
    집계한다: 값을 돌려주지 않으면(None) delivered, 예외는 failed.
    """

    def __init__(self, host=wire.BIND_HOST, port=wire.DEFAULT_PORT,
                 max_clients=MAX_CLIENTS, send_timeout=SEND_TIMEOUT_SEC, log=None,
                 version=1, robots=('r1',), on_estop=None, heartbeat_idle=HEARTBEAT_IDLE_SEC,
                 stall_clock=stall_clock):
        if not loopback_host(host):
            # 인증이 없는 전문이라 loopback 에서만 연다 (D-C5 #1: 원격 PC 는 SSH 포트 넘김으로 받는다)
            raise ValueError(f'telemetry host={host!r}: loopback(127.x.x.x) 주소에서만 연다')
        self.robots = check_setup(version, robots)
        self.version = version
        self.on_estop = on_estop
        self.heartbeat_idle = float(heartbeat_idle)
        self._stall_clock = stall_clock
        self._log = log or (lambda text: None)
        self._lock = threading.Lock()
        self._clients = set()
        self.max_clients = max_clients
        self.send_timeout = send_timeout
        self._kinds = wire.KINDS if version == 1 else wire.KINDS_V2
        self._robot_codes = tuple(wire.ROBOT_CODES[r] for r in self.robots)
        self._heartbeat = None if version == 1 else wire.encode_v2(wire.KIND_HEARTBEAT)
        self.published = {k: 0 for k in self._kinds if k != wire.KIND_HEARTBEAT}
        self.too_large = 0
        self.invalid = 0                # CTM2: 종류·로봇이 틀리거나 본문이 빈 publish 수
        self.accepted = 0
        self.refused = 0
        self._map = None                # CTM2: 마지막으로 보낸 지도 패킷 (새 손님에게 바로 보냄)
        self._map_oversize = None       # 로그를 남긴 초과 지도 크기 (같은 크기는 다시 적지 않음)
        self.map_unchanged = 0          # 지난 지도와 바이트가 같아 다시 보내지 않은 수
        self.map_replayed = 0           # 새 손님에게 캐시한 지도를 보낸 수
        self._estop_lock = threading.Lock()
        self._estop_note = (None, 0.0)
        # 정지 요청 수: 받음 / on_estop 이 냄 / 대상이 설정에 없어 버림 / on_estop 이 없거나 닫혀 못 넘김 /
        # on_estop 이 예외를 내거나 하나라도 내지 못함 / 읽기 루프가 멈춘 동안 쌓인 해제라 버림
        self.estops = {'received': 0, 'delivered': 0, 'rejected': 0, 'undelivered': 0,
                       'failed': 0, 'late': 0}
        self._stop = threading.Event()
        self._listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._listener.bind((host, port))
        self._listener.listen(max_clients)
        self._listener.settimeout(0.5)
        self.port = self._listener.getsockname()[1]
        self._accept_thread = threading.Thread(target=self._accept_loop,
                                               name='telemetry-accept', daemon=True)
        self._accept_thread.start()

    def client_count(self):
        with self._lock:
            return len(self._clients)

    def publish(self, kind, payload, robot=0):
        """
        직렬화된 본문을 모든 손님에 최신값으로 넘긴다. 보내지 않기로 했으면 False.

        CTM1: robot 은 0(기본) 또는 1(r1)만. 종류·길이가 틀리면 too_large 를 올리고 False.
        CTM2: 종류 1~5 는 robot 이 설정된 로봇(1 r1, 2 r2), 종류 6~8 은 0 이어야 한다. 지도(6)는
        지난 것과 바이트가 같으면 보내지 않고 True (이미 전한 값).
        """
        if self.version == 1:
            return self._publish_v1(kind, payload, robot)
        payload = bytes(payload)
        expected = self._robot_codes if kind in wire.KINDS else (wire.ROBOT_SHARED,)
        if type(kind) is not int or kind not in self.published or \
                type(robot) is not int or robot not in expected or not payload:
            with self._lock:
                self.invalid += 1
            return False
        if len(payload) > wire.MAX_PAYLOAD:
            note = False
            with self._lock:
                self.too_large += 1
                if kind == wire.KIND_MAP:
                    # 지금 지도를 보낼 수 없다. 옛 지도를 지금 것처럼 새 손님에게 주지 않게 캐시를
                    # 비운다 (C 임의, 다른 파트 미합의). 이미 받은 손님의 화면은 바꾸지 못한다.
                    self._map = None
                    note = self._map_oversize != len(payload)
                    self._map_oversize = len(payload)
            if note:
                self._log(f'telemetry map not sent: {len(payload)} bytes exceeds '
                          f'{wire.MAX_PAYLOAD} (cached map dropped)')
            return False
        packet = wire.encode_v2(kind, payload, robot)
        # 손님 목록·지도 캐시와 같은 잠금 안에서 넣는다: 접속과 겹쳐도 옛 지도가 새 지도를 덮지 않는다
        with self._lock:
            if kind == wire.KIND_MAP:
                self._map_oversize = None
                if packet == self._map:
                    self.map_unchanged += 1
                    return True
                self._map = packet
            self.published[kind] += 1
            for c in self._clients:
                c.offer(kind, packet, robot)
        return True

    def _publish_v1(self, kind, payload, robot):
        try:
            if robot not in (0, wire.ROBOT_CODES['r1']):
                raise ValueError(f'CTM1 has no robot {robot!r}')
            packet = wire.encode_packet(kind, payload)
        except ValueError:
            with self._lock:
                self.too_large += 1
            return False
        with self._lock:
            self.published[kind] += 1
            clients = list(self._clients)
        for c in clients:
            c.offer(kind, packet)
        return True

    def _estop(self, client, on, target, late=0.0):
        """
        손님이 보낸 정지 요청 하나를 바로 on_estop 에 넘긴다 (읽기 스레드에서, 한 번에 하나씩).

        값을 바꾸지 않는다: 대상이 설정에 없으면 '전체'로 넓히지 않고 버린다. 켜거나 풀기를 스스로
        만들지 않는다: 손님이 끊기거나 hub 를 닫을 때는 이 함수를 부르지 않는다 (재생·자동 해제 없음).
        """
        with self._estop_lock:
            self.estops['received'] += 1
            if type(on) is not bool or type(target) is not str or \
                    (target and target not in self.robots):
                self.estops['rejected'] += 1
                self._note('rejected', on, target, client,
                           f'target not in robots={self.robots}, not forwarded')
                return
            if late and not on:
                # 중계가 멈춘 동안 쌓인 해제: 관제는 이미 끊긴 것으로 봤을 수 있다. 뒤늦게 풀지 않는다
                self.estops['late'] += 1
                self._note('late', on, target, client,
                           f'late release discarded (read loop stalled {late:.1f} s), '
                           'reconnect and send it again')
                return
            callback = self.on_estop
            if callback is None:
                self.estops['undelivered'] += 1
                self._note('undelivered', on, target, client, 'no on_estop, not forwarded')
                return
            try:
                result = callback(on, target)
            except Exception as exc:  # noqa: B902 - 콜백이 틀려도 읽기 스레드는 다음 요청을 받는다
                self.estops['failed'] += 1
                self._note('failed', on, target, client, f'on_estop raised {exc!r}')
                return
            # 콜백이 내지 못했다고 알리면 delivered 로 세지 않는다 (예전 콜백의 None 은 delivered)
            outcome = ESTOP_DELIVERED if result is None else result
            if not isinstance(outcome, str) or outcome not in ESTOP_MESSAGES:
                outcome = ESTOP_FAILED
            text = ESTOP_MESSAGES[outcome]
            self.estops[outcome] += 1
            self._note(outcome, on, target, client, text)

    def _note(self, outcome, on, target, client, text):
        """정지 요청 로그. 같은 (결과, 값, 대상)이 이어지면 ESTOP_LOG_SEC 에 한 번만 적는다."""
        key, now = (outcome, on, target), time.monotonic()
        if key == self._estop_note[0] and now - self._estop_note[1] < ESTOP_LOG_SEC:
            return
        self._estop_note = (key, now)
        self._log(f'telemetry estop on={on!r} target={target!r} from {client.addr}: {text}')

    def _accept_loop(self):
        while not self._stop.is_set():
            try:
                sock, addr = self._listener.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            try:
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            except OSError:
                sock.close()
                continue
            v2 = self.version == 2
            # 값은 접속한 뒤 publish된 것만 받는다 (예전 값 재전송 경쟁 없음). CTM2 의 지도만 예외로
            # 마지막 지도를 바로 한 번 보낸다. 정지 요청은 어느 쪽으로도 다시 보내지 않는다.
            with self._lock:
                full = len(self._clients) >= self.max_clients
                outside = not loopback_host(addr[0])
                if full or outside:
                    self.refused += 1
                else:
                    client = _Client(sock, addr, self._forget, self.send_timeout,
                                     kinds=self._kinds, heartbeat=self._heartbeat,
                                     heartbeat_idle=self.heartbeat_idle,
                                     on_estop=self._estop if v2 else None,
                                     stall_clock=self._stall_clock)
                    self._clients.add(client)
                    self.accepted += 1
                    if self._map is not None:
                        client.offer(wire.KIND_MAP, self._map)
                        self.map_replayed += 1
            if full or outside:
                sock.close()
                why = 'not loopback' if outside else f'max {self.max_clients}'
                self._log(f'telemetry client refused ({why}) {addr}')
                continue
            client.start()
            self._log(f'telemetry client connected {addr}')

    def _forget(self, client):
        with self._lock:
            known = client in self._clients
            self._clients.discard(client)
        if known:
            problem = f' bad packet: {client.problem}' if client.problem else ''
            self._log(f'telemetry client closed {client.addr} sent={client.sent} '
                      f'replaced={client.replaced}{problem}')

    def close(self):
        self._stop.set()
        try:
            self._listener.close()
        except OSError:
            pass
        self._accept_thread.join(timeout=2.0)
        with self._lock:
            clients = list(self._clients)
        for c in clients:
            c.close()
        for c in clients:
            c.join()


class Pacer:
    """
    목표 주기 격자.

    보낸 시각이 아니라 예정 시각에 주기를 더해 다음 예정을 잡으므로
    인코딩 시간이 쌓여 늦어지지(drift) 않는다. 한 주기 넘게 늦으면 밀린 몫을 몰아 보내지 않고
    지금부터 다시 잡는다. 시각은 단조 시계(초).
    """

    def __init__(self, rate_hz):
        rate_hz = float(rate_hz)
        if not rate_hz > 0:
            raise ValueError(f'rate_hz must be > 0, got {rate_hz!r}')
        self.period = 1.0 / rate_hz
        self.next_due = None
        self.resyncs = 0

    def wait_time(self, now):
        """지금 보내도 되면 0, 아니면 남은 초."""
        return 0.0 if self.next_due is None else max(0.0, self.next_due - now)

    def mark(self, now):
        """now에 한 장을 보냈다."""
        if self.next_due is None or now - self.next_due >= self.period:
            if self.next_due is not None:
                self.resyncs += 1
            self.next_due = now + self.period
        else:
            self.next_due += self.period


def frame_key(image_msg):
    """같은 영상인지 가리는 열쇠 (stamp, frame_id). stamp가 0이면 None (가리지 않음)."""
    try:
        h = image_msg.header
        stamp = (int(h.stamp.sec), int(h.stamp.nanosec))
    except (AttributeError, TypeError, ValueError):
        return None
    if stamp == (0, 0):
        return None
    return stamp + (str(h.frame_id),)


class FrameWorker:
    """
    카메라 영상을 목표 fps 이하로 JPEG 압축해 넘긴다. 그리기(라벨·박스)는 하지 않는다.

    - 최신 1장만 남긴다: 보내기 전에 새 영상이 오면 덮어쓴다 (skipped).
    - 같은 영상(같은 stamp·frame_id)은 다시 보내지 않는다 (duplicates).
    - 예정 시각 전에 온 영상은 버리지 않고 예정 시각까지 기다렸다 보낸다. 그래서 흔들리는
      15 Hz 입력도 15 fps 한도에서 절반으로 줄지 않는다.
    - 압축은 이 작업자 스레드에서만 한다 (ROS 콜백·다른 토픽 전달을 막지 않음).
    """

    def __init__(self, encoder, emit, rate_hz=TARGET_FPS, log=None, clock=time.monotonic):
        self._encoder = encoder               # encoder.encode(image_msg) -> JPEG bytes
        self._emit = emit                     # emit(image_msg, jpeg_bytes)
        self._log = log or (lambda text: None)
        self._clock = clock
        self.pacer = Pacer(rate_hz)
        self._cond = threading.Condition()
        self._image = None
        self._last_key = None
        self._closed = False
        self.received = 0
        self.skipped = 0                      # 보내기 전에 새 영상으로 덮인 수
        self.duplicates = 0                   # 이미 받은 영상과 같아 버린 수
        self.encoded = 0
        self.failed = 0
        self.emit_times = []                  # 최근 보낸 시각 (단조, 최대 STATS_WINDOW개)
        self._thread = threading.Thread(target=self._run, name='telemetry-frames', daemon=True)
        self._thread.start()

    def submit(self, image_msg):
        with self._cond:
            self.received += 1
            key = frame_key(image_msg)
            if key is not None and key == self._last_key:
                self.duplicates += 1
                return
            self._last_key = key
            if self._image is not None:
                self.skipped += 1
            self._image = image_msg
            self._cond.notify()

    def _next(self):
        """보낼 영상 하나, 닫히면 None. 예정 시각까지 기다리는 동안 온 새 영상이 이긴다."""
        with self._cond:
            while not self._closed:
                if self._image is None:
                    self._cond.wait()
                    continue
                wait = self.pacer.wait_time(self._clock())
                if wait <= 0:
                    image, self._image = self._image, None
                    self.pacer.mark(self._clock())
                    return image
                self._cond.wait(wait)
            return None

    def _run(self):
        while True:
            image = self._next()
            if image is None:
                return
            try:
                jpeg = bytes(self._encoder.encode(image))
            except Exception as exc:  # noqa: B902 - 한 장이 실패해도 작업자는 계속
                self.failed += 1
                self._log(f'telemetry jpeg encode failed: {exc!r}')
                continue
            self.encoded += 1
            self.emit_times.append(self._clock())
            del self.emit_times[:-STATS_WINDOW]
            self._emit(image, jpeg)

    def fps(self):
        """Return fps over recent sends (0.0 with fewer than two)."""
        t = list(self.emit_times)
        return 0.0 if len(t) < 2 or t[-1] <= t[0] else (len(t) - 1) / (t[-1] - t[0])

    def close(self):
        with self._cond:
            self._closed = True
            self._cond.notify_all()
        self._thread.join(timeout=2.0)


def jpeg_problem(msg):
    """
    CompressedImage 를 그대로 넘겨도 되면 None, 아니면 버리는 이유.

    format 은 'jpeg' 또는 ROS 표준 'rgb8; jpeg compressed bgr8' 꼴 (D camera_image.is_jpeg_format 과
    같은 규칙). 바이트는 시작·끝 표시만 본다 (뒤에 붙은 0 채움은 무시). 그림을 풀어 보지 않는다.
    """
    fmt = str(msg.format).lower()
    if 'jpeg' not in fmt and 'jpg' not in fmt:
        return f'format {msg.format!r} is not jpeg'
    data = bytes(msg.data)
    if not data:
        return 'empty data'
    if not data.startswith(b'\xff\xd8\xff') or not data.rstrip(b'\x00').endswith(b'\xff\xd9'):
        return f'not a whole jpeg ({len(data)} bytes)'
    return None


class Passthrough:
    """compressed 모드의 '인코더': 받은 JPEG 바이트를 그대로 돌려준다 (다시 압축하지 않음)."""

    def encode(self, image_msg):
        return image_msg.data


def default_encoder():
    """raw 모드에서만 부른다. compressed 모드는 telemetry_image(cv2·numpy)를 들이지 않는다."""
    from robot_mission.telemetry_image import JpegEncoder
    return JpegEncoder(jpeg_quality=JPEG_QUALITY)


def compressed_from(image_msg, jpeg):
    from sensor_msgs.msg import CompressedImage
    out = CompressedImage()
    out.header = image_msg.header
    out.format = 'jpeg'
    out.data = bytes(jpeg)
    return out


def make_node(hub, encoder=None, stats_period=5.0, rate_hz=TARGET_FPS):
    """
    Build the rclpy node. 테스트에서는 hub·encoder를 바꿔 끼운다.

    encoder 는 raw 모드에서만 쓴다 (None 이면 default_encoder()). ROS 파라미터 camera_transport 가
    'raw'(기본)·'compressed' 가 아니면 ValueError.

    hub.version 이 2(CTM2)이면 이 함수는 구독·영상 작업자를 만들지 않고 telemetry_ros2.install 에
    맡긴다 (CTM1 구독과 겹쳐 만들지 않음). version 이 없는 hub 는 CTM1 로 본다.
    """
    v2 = getattr(hub, 'version', 1) == 2
    from nav_msgs.msg import Odometry
    from project_robot_interfaces.msg import RobotStatus, TargetObservationArray
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import CompressedImage, Image
    from std_msgs.msg import UInt8

    observation_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                                 history=HistoryPolicy.KEEP_LAST, depth=10)
    camera_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                            history=HistoryPolicy.KEEP_LAST, depth=1)
    compressed_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                                history=HistoryPolicy.KEEP_LAST, depth=1)

    class TelemetryServer(Node):

        def __init__(self):
            super().__init__('c_telemetry_server')
            log = self.get_logger().info
            self.hub = hub
            self.camera_transport = self.declare_parameter('camera_transport', 'raw').value
            if self.camera_transport not in CAMERA_TRANSPORTS:
                super().destroy_node()
                raise ValueError(f"camera_transport={self.camera_transport!r}: "
                                 "'raw' 또는 'compressed'만 지원한다")
            compressed = self.camera_transport == 'compressed'
            self.rejected = 0                 # compressed 모드에서 JPEG 가 아니어서 버린 수
            self.worker = None
            self.ros2 = None                  # CTM2: telemetry_ros2.install 이 돌려준 것
            self._last = None
            self.create_timer(stats_period, self._stats)
            if v2:
                robots = ','.join(hub.robots)
                virtual = ', 가상 시험 전용 /r1 /r2' if len(hub.robots) > 1 else ', 접두어 없음'
                log(f'C telemetry CTM2 127.0.0.1:{hub.port} (로봇 {robots}{virtual}, '
                    f'카메라 {self.camera_transport}, 정지 요청은 받은 그대로 전달)')
                return
            if compressed:
                source = Passthrough()
            else:
                source = default_encoder() if encoder is None else encoder
            self.worker = FrameWorker(source, self._on_frame, rate_hz=rate_hz,
                                      log=self.get_logger().warning)
            # B 관측은 받은 그대로 전달한다 (C가 고치거나 줄이지 않음)
            self.create_subscription(TargetObservationArray, '/perception/observations',
                                     lambda m: self._send(wire.KIND_OBSERVATIONS, m),
                                     observation_qos)
            if compressed:
                self.create_subscription(CompressedImage, COMPRESSED_TOPIC,
                                         self._on_compressed, compressed_qos)
            else:
                self.create_subscription(Image, '/camera/image_raw', self.worker.submit,
                                         camera_qos)
            self.create_subscription(Odometry, '/odom',
                                     lambda m: self._send(wire.KIND_ODOM, m), 10)
            self.create_subscription(RobotStatus, '/robot/status',
                                     lambda m: self._send(wire.KIND_ROBOT_STATUS, m),
                                     observation_qos)
            self.create_subscription(UInt8, '/safety/stop_reason',
                                     lambda m: self._send(wire.KIND_STOP_REASON, m), 10)
            camera = ('압축 그대로 BEST_EFFORT depth 1' if compressed else 'RELIABLE depth 1')
            log(f'C telemetry 127.0.0.1:{hub.port} (r1, 접두어 없음, 카메라 {camera}, '
                f'영상 최대 {rate_hz:g} fps, 그리기 없음)')

        def _send(self, kind, msg):
            self.hub.publish(kind, serialize_message(msg))

        def _on_compressed(self, msg):
            problem = jpeg_problem(msg)
            if problem is None:
                self.worker.submit(msg)
                return
            self.rejected += 1
            self.get_logger().warning(f'telemetry compressed frame rejected: {problem}',
                                      throttle_duration_sec=5.0)

        def _on_frame(self, image_msg, jpeg):
            self._send(wire.KIND_IMAGE, compressed_from(image_msg, jpeg))

        def _stats(self):
            w, h = self.worker, self.hub
            if w is None:
                self._stats_v2()
                return
            now = (w.received, w.encoded, w.skipped, w.duplicates, w.failed, self.rejected,
                   dict(h.published), h.client_count())
            if now == self._last:
                return
            self._last = now
            published = {wire.KIND_NAMES[k]: v for k, v in h.published.items()}
            self.get_logger().info(
                f'telemetry frames rx={w.received} encoded={w.encoded} skipped={w.skipped} '
                f'duplicates={w.duplicates} failed={w.failed} rejected={self.rejected} '
                f'fps={w.fps():.1f} '
                f'resyncs={w.pacer.resyncs} too_large={h.too_large} '
                f'published={published} '
                f'clients={h.client_count()}')

        def _stats_v2(self):
            h = self.hub
            now = (dict(h.published), h.client_count(), h.too_large,
                   getattr(h, 'invalid', 0), getattr(h, 'map_unchanged', 0),
                   getattr(h, 'map_replayed', 0), dict(getattr(h, 'estops', {})),
                   # 버린 압축 영상 수는 install 이 돌려준 것에 있다 (CTM2 는 node.rejected 를 안 씀)
                   getattr(self.ros2, 'rejected', self.rejected))
            if now == self._last:
                return
            self._last = now
            published = {wire.KIND_NAMES_V2.get(k, str(k)): v for k, v in now[0].items()}
            self.get_logger().info(
                f'telemetry CTM2 published={published} too_large={now[2]} invalid={now[3]} '
                f'map_unchanged={now[4]} map_replayed={now[5]} estop={now[6]} '
                f'rejected={now[7]} clients={now[1]}')

        def destroy_node(self):
            # 정지 콜백을 먼저 뗀다: 없어진 발행기로 정지 요청이 넘어가지 않게 한다
            if self.ros2 is not None and hasattr(self.ros2, 'close'):
                self.ros2.close()
            if v2:
                self.hub.on_estop = None
            if self.worker is not None:
                self.worker.close()
            return super().destroy_node()

    node = TelemetryServer()
    if v2:
        from robot_mission import telemetry_ros2    # telemetry_ros2 가 이 모듈을 들이므로 여기서
        try:
            node.ros2 = telemetry_ros2.install(node, hub, encoder=encoder, rate_hz=rate_hz)
        except BaseException:
            node.destroy_node()
            raise
    return node


def main(args=None):
    import rclpy
    from rclpy.executors import ExternalShutdownException

    port = wire.port_from_env(os.environ)
    version = wire.version_from_env(os.environ)
    robots = check_setup(version, wire.robots_from_env(os.environ))
    rclpy.init(args=args)
    hub = node = None
    try:
        hub = TelemetryHub(port=port, version=version, robots=robots,
                           log=lambda text: print(f'[telemetry] {text}', flush=True))
        node = make_node(hub)
        if node.camera_transport == 'compressed':
            # pi_monitor.launch.py 가 이 줄을 보고 D 화면을 띄운다 (ROS 로그 형식에 기대지 않음).
            # 포트를 잡고 압축 토픽 구독까지 만든 뒤에만 낸다. raw 모드에서는 내지 않는다.
            print(f'PI_TELEMETRY_READY {hub.port}', flush=True)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            if node is not None:
                node.destroy_node()
            if hub is not None:
                hub.close()
            rclpy.try_shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
