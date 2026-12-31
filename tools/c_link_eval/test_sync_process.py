"""Offline checks for sync_process, using only dummy process groups started here."""
import os
from pathlib import Path
import signal
import subprocess
import sys

import pytest
import sync_process

MIB = 2**20
CHILD = """
import signal, sys, time
if sys.argv[1] == 'stubborn':
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
data = bytearray(b'x') * (int(sys.argv[2]) * 2**20)
print('ready', flush=True)
time.sleep(120)
"""
LEADER = """
import subprocess, sys, time
child = subprocess.Popen([sys.executable, '-c', *sys.argv[2:]], stdout=subprocess.PIPE)
child.stdout.readline()
print(child.pid, flush=True)
if sys.argv[1] == 'stay':
    time.sleep(120)
"""


def members(pgid):
    """Live (non-zombie) pids of one process group."""
    found = set()
    for path in Path('/proc').glob('[0-9]*/stat'):
        try:
            state, _, group = path.read_text().rsplit(')', 1)[1].split()[:3]
        except (FileNotFoundError, ProcessLookupError):
            continue
        if int(group) == pgid and state not in 'ZX':
            found.add(int(path.parent.name))
    return found


def rss(pids):
    pages = sum(int(Path(f'/proc/{pid}/statm').read_text().split()[1]) for pid in pids)
    return pages * os.sysconf('SC_PAGE_SIZE') / MIB


@pytest.fixture
def spawn():
    procs = []

    def start(mode='stay', child='normal', mib=1):
        proc = subprocess.Popen([sys.executable, '-c', LEADER, mode, CHILD, child, str(mib)],
                                stdout=subprocess.PIPE, start_new_session=True)
        procs.append(proc)
        return proc, int(proc.stdout.readline())

    def expired(*_):
        raise TimeoutError('sync_process call hung')

    old = signal.signal(signal.SIGALRM, expired)
    signal.alarm(60)
    try:
        yield start
    finally:
        signal.alarm(0)
        signal.signal(signal.SIGALRM, old)
        for proc in procs:
            if members(proc.pid):
                os.killpg(proc.pid, signal.SIGKILL)
            proc.wait(timeout=5)
            proc.stdout.close()


def orphan(spawn, reaped, **kwargs):
    """Group whose leader has exited; only the child is left."""
    proc, child = spawn('exit', **kwargs)
    # WNOWAIT leaves the leader a zombie, so Popen does not know that it exited.
    os.waitid(os.P_PID, proc.pid, os.WEXITED | os.WNOWAIT)
    if reaped:
        proc.wait(timeout=5)
    assert members(proc.pid) == {child}
    return proc, child


@pytest.mark.parametrize('child', ['normal', 'stubborn'])
def test_stop_kills_whole_group_only(spawn, child):
    other, other_child = spawn()
    proc, pid = spawn(child=child)
    assert members(proc.pid) == {proc.pid, pid}
    sync_process.stop_group(proc)
    assert not members(proc.pid)
    assert proc.returncode is not None  # leader was reaped
    assert members(other.pid) == {other.pid, other_child}


@pytest.mark.parametrize('child', ['normal', 'stubborn'])
@pytest.mark.parametrize('reaped', [False, True])
def test_stop_kills_orphaned_child(spawn, reaped, child):
    proc, _ = orphan(spawn, reaped, child=child)
    sync_process.stop_group(proc)
    assert not members(proc.pid)
    assert proc.returncode == 0


def test_stop_is_repeatable(spawn):
    proc, _ = spawn()
    sync_process.stop_group(proc)
    code = proc.returncode
    sync_process.stop_group(proc)
    assert proc.returncode == code


def test_rss_sums_only_this_group(spawn):
    spawn(mib=96)
    proc, child = spawn(mib=48)
    value = sync_process.group_rss_mib(proc)
    assert value > 48
    assert value == pytest.approx(rss({proc.pid, child}), abs=4)


@pytest.mark.parametrize('reaped', [False, True])
def test_rss_counts_orphaned_child(spawn, reaped):
    proc, child = orphan(spawn, reaped, mib=48)
    value = sync_process.group_rss_mib(proc)
    assert value > 48
    assert value == pytest.approx(rss({child}), abs=4)


def test_rss_is_zero_after_stop(spawn):
    proc, _ = spawn()
    sync_process.stop_group(proc)
    assert sync_process.group_rss_mib(proc) == 0
