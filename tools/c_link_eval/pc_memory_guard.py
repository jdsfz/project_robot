"""Supervise a PC simulation inside a dedicated transient systemd user service.

No system-wide swap or memory changes. See GAZEBO_LOOP.md for the launcher.
"""
import argparse
import json
from pathlib import Path
import signal
import subprocess
import time

import sync_resources

# C PC 시험 전용 잠정값. 커널 한도에 닿기 전에 정상 정리 시간을 확보한다.
MIB = 1024**2
HARD = 12288 * MIB
STOP = 10240 * MIB


def current_group():
    for line in Path('/proc/self/cgroup').read_text().splitlines():
        if line.startswith('0::/'):
            return Path('/sys/fs/cgroup') / line[4:]
    raise RuntimeError('cgroup v2 required')


def read_group(group):
    def number(name):
        value = (group / ('memory.' + name)).read_text().strip()
        if not value.isdecimal():
            raise RuntimeError(f'missing finite memory.{name} limit or counter')
        return int(value)

    events = dict(line.split() for line in (group/'memory.events').read_text().splitlines())
    stats = dict(line.split() for line in (group/'memory.stat').read_text().splitlines())
    return dict(anon=int(stats['anon']), file=int(stats['file']),
                limit=number('max'), swap_limit=number('swap.max'),
                current=number('current'), peak=number('peak'),
                swap_peak=number('swap.peak'), oom=int(events['oom']),
                oom_kill=int(events['oom_kill']), hits=int(events['max']))


def check(host, group):
    sync_resources.check(host)
    if host['available_mib'] < 16384 or host['swap_used_mib'] >= 256:
        raise RuntimeError('host headroom too low (16 GiB available, swap below 256 MiB required)')
    if not 0 < group['limit'] <= HARD or group['swap_limit'] != 0:
        raise RuntimeError('require MemoryMax <= 12G and MemorySwapMax=0')
    if group['oom'] or group['oom_kill'] or group['hits'] or group['swap_peak']:
        raise RuntimeError('cgroup limit hit, OOM or swap activity')
    if max(group['current'], group['peak']) >= min(STOP, group['limit'] * 5 // 6):
        raise RuntimeError('trial memory reached stop threshold')


def supervise(command, log, group, interrupted=lambda: None):
    started = time.monotonic()

    def sample(phase):
        host = sync_resources.snapshot()
        counters = read_group(group)
        print(json.dumps(dict(phase=phase, t=time.monotonic()-started,
                              group_bytes=counters, **host)), file=log, flush=True)
        check(host, counters)
        if interrupted():
            raise SystemExit(128 + interrupted())

    sample('before')
    proc = subprocess.Popen(command, stdin=subprocess.DEVNULL)
    try:
        while proc.poll() is None:
            sample('running')
            time.sleep(.5)
        sample('after')
        return proc.returncode
    finally:
        if proc.poll() is None:
            # Let the trial close its own Gazebo, recorder and peer. systemd
            # reaps any remaining sessions in the unit after the main exit.
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=20)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log', type=Path)
    parser.add_argument('command', nargs='+')
    args = parser.parse_args()
    received = None

    def request_stop(signum, frame):
        nonlocal received
        received = signum

    # Defer interruption until the child handle exists. Another signal must
    # not interrupt the finally block while the trial is cleaning up.
    previous = {sig: signal.signal(sig, request_stop)
                for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
    try:
        with args.log.open('x', encoding='utf-8') as log:
            return supervise(args.command, log, current_group(), lambda: received)
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)


if __name__ == '__main__':
    raise SystemExit(main())
