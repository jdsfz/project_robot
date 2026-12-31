"""Bound complete pipe frames by a monotonic deadline, including partial transfers."""
# 상대가 일부만 보내고 멈춰도 무한히 기다리지 않도록 파이프 송수신에 기한을 둔다.
# 영상 판단 중계(pi_sight, sight_bridge), Gazebo 통합 진단, Sync 01(CCTV 제외)이 함께 쓴다.
import os
import select
import time


def raw_clock():
    """PC sync trials only. A missing RAW clock must fail before motion."""
    return time.clock_gettime(time.CLOCK_MONOTONIC_RAW)


def _ready(fd, deadline, *, writing=False, clock=time.monotonic):
    while (left := deadline - clock()) > 0:
        # select uses the kernel timer. Recheck RAW in short slices on WSL.
        if clock is raw_clock:
            left = min(left, .005)
        r, w, _ = select.select([] if writing else [fd], [fd] if writing else [], [], left)
        if (r or w) and clock() < deadline:
            return
    raise TimeoutError('Gazebo/Pi stream deadline exceeded')


class Lines:
    def __init__(self, stream, clock=time.monotonic):
        self.clock = clock
        self.fd = stream.fileno()
        self.buf = bytearray()

    def pending(self):
        return b'\n' in self.buf or bool(select.select([self.fd], [], [], 0)[0])

    def read(self, limit, deadline):
        while True:
            end = self.buf.find(b'\n')
            if 0 <= end < limit:
                line = bytes(self.buf[:end+1])
                del self.buf[:end+1]
                return line
            if len(self.buf) >= limit:
                raise ValueError('frame too large')
            _ready(self.fd, deadline, clock=self.clock)
            chunk = os.read(self.fd, min(65536, limit-len(self.buf)))
            if not chunk:
                if self.buf:
                    raise EOFError('incomplete frame')
                return b''
            self.buf.extend(chunk)


def write_frame(stream, data, deadline, clock=time.monotonic):
    fd = stream.fileno()
    blocking = os.get_blocking(fd)
    os.set_blocking(fd, False)
    try:
        remaining = memoryview(data)
        while remaining:
            _ready(fd, deadline, writing=True, clock=clock)
            try:
                count = os.write(fd, remaining)
            except BlockingIOError:
                continue
            if not count:
                raise BrokenPipeError()
            remaining = remaining[count:]
    finally:
        os.set_blocking(fd, blocking)
