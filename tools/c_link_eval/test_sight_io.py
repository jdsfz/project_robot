import os
import time

import pytest
from sight_io import Lines, write_frame


def test_partial_packet_cannot_stall_temperature_loop():
    r, w = os.pipe()
    with os.fdopen(r, 'rb') as src, os.fdopen(w, 'wb') as dest:
        lines = Lines(src)
        write_frame(dest, b'one\ntwo\npartial', time.monotonic()+1)
        assert lines.read(32, time.monotonic()+1) == b'one\n'
        assert lines.pending()
        assert lines.read(32, time.monotonic()+1) == b'two\n'
        with pytest.raises(TimeoutError):
            lines.read(32, time.monotonic()+.03)
        dest.close()
        with pytest.raises(EOFError):
            lines.read(32, time.monotonic()+1)


def test_blocked_video_writer_times_out():
    r, w = os.pipe()
    with os.fdopen(r, 'rb'), os.fdopen(w, 'wb') as dest:
        with pytest.raises(TimeoutError):
            write_frame(dest, bytes(4_000_000), time.monotonic()+.05)
        assert os.get_blocking(w)
