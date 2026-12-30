"""Pi-side HIL endpoint. Default is calculation only. One outstanding request per SSH pipe."""
import json
import math
import os
from pathlib import Path
import select
import signal
import sys
import time

ZERO = (0., 0., 0.)
LIMIT = (.08, .08, .35)
LEASE = .25


def validate(packet, seq, elapsed):
    if elapsed >= LEASE or not isinstance(packet, list) or len(packet) != 4:
        raise ValueError('expired or malformed')
    if type(packet[0]) is not int or packet[0] != seq:
        raise ValueError('sequence')
    for v, bound in zip(packet[1:], LIMIT):
        if type(v) not in (int, float) or not math.isfinite(v) or abs(v) > bound:
            raise ValueError('range')
    return tuple(packet[1:])


def wheels(velocity, geometry):
    # Same order as A WHEELS. Check against A wheel_speeds in the PC test.
    x, y, z = velocity
    r, lx, ly = geometry
    turn = (lx + ly) * z
    return [(x-y-turn)/r, (x+y-turn)/r, (x+y+turn)/r, (x-y+turn)/r]


def serve(geometry, output, thermal=None):
    seq = 0
    velocity = ZERO
    try:
        while True:
            start = time.monotonic()
            temp = float(thermal.read_text()) / 1000 if thermal else None
            if temp is not None and not 0 < temp < 65:
                raise ValueError('board temperature')
            print(json.dumps([seq, wheels(velocity, geometry), temp]), flush=True)
            deadline = start + (5 if seq == 0 else LEASE)
            data = bytearray()
            while not data.endswith(b'\n'):
                wait = deadline - time.monotonic()
                if wait <= 0 or not select.select([0], [], [], wait)[0]:
                    raise TimeoutError('no response')
                chunk = os.read(0, 256)
                if not chunk or len(data) + len(chunk) > 256:
                    raise ValueError('EOF or oversized')
                data.extend(chunk)
            if data == b'quit\n':
                return
            velocity = validate(json.loads(data), seq, time.monotonic()-start if seq else 0)
            if seq == 0 and velocity != ZERO:
                raise ValueError('initial target must be zero')
            output(velocity)
            seq += 1
    finally:
        output(ZERO)
        print(json.dumps(['stop', [0]*4, None]), flush=True)


if __name__ == '__main__':
    adapter = AInput('--mock' in sys.argv) if '--a-input' in sys.argv else None
    def terminate(*_):
        raise SystemExit(1)

    signal.signal(signal.SIGTERM, terminate)
    signal.signal(signal.SIGHUP, terminate)
    try:
        serve(json.loads(sys.argv[1]), adapter or (lambda _: None),
              Path('/sys/class/thermal/thermal_zone0/temp') if '--pi' in sys.argv else None)
    finally:
        if adapter:
            adapter.close()
