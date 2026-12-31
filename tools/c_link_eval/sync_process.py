"""Stop and measure one owned process group: Popen(..., start_new_session=True)."""
# 시험이 끝난 뒤 Gazebo 자식 프로세스가 남아 메모리를 계속 쓰는 일을 막으려고, 리더가 먼저 끝나도 그룹 전체를 정리하고 잰다.
# 마지막에는 강제 종료하므로 실물 드라이버처럼 정지 처리가 필요한 대상에는 기본 단계를 쓰지 않는다.
# RSS 합계는 공유 메모리를 중복해서 세므로 실제 사용량보다 클 수 있다.
import os
from pathlib import Path
import signal
import time

# (signal, seconds to wait for the whole group). C 임의 시험 값, 다른 파트 미합의.
STAGES = (signal.SIGINT, 9.), (signal.SIGTERM, 3.), (signal.SIGKILL, 3.)


def _stat(pid):
    """(state, pgrp, session, rss pages), or None once the process is gone."""
    try:
        # The command name may itself contain spaces and parentheses.
        data = Path(f'/proc/{pid}/stat').read_bytes().rpartition(b')')[2].split()
    except (FileNotFoundError, ProcessLookupError):
        return None
    return data[0], int(data[2]), int(data[3]), int(data[21])


def _members(proc):
    """RSS pages by PID for live (non-zombie) processes in the owned group.

    A PID stays reserved while a group uses it, so orphans remain identifiable
    after the leader is reaped. A process holding that PID again is a stranger.
    """
    leader = _stat(proc.pid)
    if leader and proc.returncode is not None:
        return {}
    if leader and leader[1:3] != (proc.pid, proc.pid):
        raise ValueError(f'PID {proc.pid} was not started with start_new_session=True')
    found = {}
    for name in os.listdir('/proc'):
        info = _stat(name) if name.isdigit() else None
        if info and info[1:3] == (proc.pid, proc.pid) and info[0] not in b'ZX':
            found[int(name)] = info[3]
    return found


def _alive(proc):
    # Scan again when empty: a fork during the first scan can be missed.
    return _members(proc) or _members(proc)


def _reap(proc):
    """Collect the leader, then any group orphans if this is their subreaper."""
    proc.wait(timeout=1.)
    try:
        while os.waitpid(-proc.pid, os.WNOHANG)[0]:
            pass
    except ChildProcessError:
        pass


def stop_group(proc, stages=STAGES):
    """Stop every process in the group and return the leader's exit status.

    Each stage ends as soon as the group is empty. The leader is reaped last so
    its PID cannot be reused meanwhile. Descendants that made their own session
    or process group are not covered.
    """
    for sig, grace in stages:
        if not _alive(proc):
            break
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            break
        until = time.monotonic() + grace
        while _alive(proc) and time.monotonic() < until:
            time.sleep(.02)
    left = _alive(proc)
    if left:
        proc.poll()  # Still reap an exited leader; its orphans hold the PID.
        raise TimeoutError(f'process group {proc.pid} still running: {sorted(left)}')
    _reap(proc)
    return proc.returncode


def group_rss_mib(proc):
    """Summed RSS in MiB, 0 for an empty group. Shared pages count per process."""
    return sum(_members(proc).values()) * os.sysconf('SC_PAGE_SIZE') / 2**20
