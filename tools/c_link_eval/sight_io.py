"""Bound complete pipe frames by a monotonic deadline, including partial transfers."""
import os
import select
import time


def _ready(fd, deadline, *, writing=False):
    left = deadline - time.monotonic()
    if left > 0:
        r, w, _ = select.select([] if writing else [fd], [fd] if writing else [], [], left)
        if r or w:
            return
    raise TimeoutError('Gazebo/Pi stream deadline exceeded')


class Lines:
    def __init__(self, stream):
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
            _ready(self.fd, deadline)
            chunk = os.read(self.fd, min(65536, limit-len(self.buf)))
            if not chunk:
                if self.buf:
                    raise EOFError('incomplete frame')
                return b''
            self.buf.extend(chunk)


def write_frame(stream, data, deadline):
    fd = stream.fileno()
    blocking = os.get_blocking(fd)
    os.set_blocking(fd, False)
    try:
        remaining = memoryview(data)
        while remaining:
            _ready(fd, deadline, writing=True)
            try:
                count = os.write(fd, remaining)
            except BlockingIOError:
                continue
            if not count:
                raise BrokenPipeError()
            remaining = remaining[count:]
    finally:
        os.set_blocking(fd, blocking)
