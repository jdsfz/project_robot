"""Exercise refusal without consuming RAM or creating swap pressure."""
import io
from unittest.mock import Mock

import pytest

import pc_memory_guard as guard

HOST = dict(available_mib=16384, swap_total_mib=12288, swap_used_mib=0)
GROUP = dict(limit=guard.HARD, swap_limit=0, current=1, peak=1, swap_peak=0,
             oom=0, oom_kill=0, hits=0)


@pytest.mark.parametrize('change', [dict(available_mib=16383), dict(swap_used_mib=256),
                                    dict(available_mib=float('nan'))])
def test_refuse_host(change):
    with pytest.raises(RuntimeError):
        guard.check({**HOST, **change}, GROUP)


@pytest.mark.parametrize('change', [dict(limit=guard.HARD+1), dict(swap_limit=1),
                                    dict(peak=guard.STOP), dict(current=guard.STOP),
                                    dict(oom_kill=1), dict(oom=1), dict(hits=1), dict(swap_peak=1)])
def test_refuse_group(change):
    with pytest.raises(RuntimeError):
        guard.check(HOST, {**GROUP, **change})


def test_no_swap_device():
    guard.check(dict(HOST, swap_total_mib=0), GROUP)


def test_before_and_during(monkeypatch):
    proc = Mock()
    proc.poll.return_value = None
    launch = Mock(return_value=proc)
    monkeypatch.setattr(guard.subprocess, 'Popen', launch)
    monkeypatch.setattr(guard, 'read_group', lambda _: GROUP)
    bad = dict(HOST, swap_used_mib=256)
    monkeypatch.setattr(guard.sync_resources, 'snapshot', Mock(side_effect=[bad, HOST, bad]))
    with pytest.raises(RuntimeError):
        guard.supervise(['unused'], io.StringIO(), None)
    launch.assert_not_called()
    with pytest.raises(RuntimeError):
        guard.supervise(['unused'], io.StringIO(), None)
    proc.send_signal.assert_called_once_with(guard.signal.SIGINT)
    proc.wait.assert_called_once_with(timeout=20)


def test_unlimited_or_unreadable_group(tmp_path):
    with pytest.raises(OSError):
        guard.read_group(tmp_path)
    (tmp_path/'memory.stat').write_text('anon 12\nfile 23\n')
    (tmp_path/'memory.events').write_text('max 0\noom 0\noom_kill 0\n')
    for name in ('swap.max', 'current', 'peak', 'swap.peak'):
        (tmp_path/('memory.' + name)).write_text('0')
    (tmp_path/'memory.max').write_text('max')
    with pytest.raises(RuntimeError):
        guard.read_group(tmp_path)
    (tmp_path/'memory.max').write_text(str(guard.HARD))
    guard.check(HOST, guard.read_group(tmp_path))


def test_counters_checked_after_exit(monkeypatch):
    proc = Mock()
    proc.poll.return_value = 0
    monkeypatch.setattr(guard.subprocess, 'Popen', Mock(return_value=proc))
    monkeypatch.setattr(guard.sync_resources, 'snapshot', lambda: HOST)
    monkeypatch.setattr(guard, 'read_group', Mock(side_effect=[GROUP, dict(GROUP, hits=1)]))
    with pytest.raises(RuntimeError):
        guard.supervise(['unused'], io.StringIO(), None)
    proc.send_signal.assert_not_called()


def test_exit_status(monkeypatch):
    proc = Mock(returncode=7)
    proc.poll.return_value = 7
    monkeypatch.setattr(guard.subprocess, 'Popen', Mock(return_value=proc))
    monkeypatch.setattr(guard.sync_resources, 'snapshot', lambda: HOST)
    monkeypatch.setattr(guard, 'read_group', lambda _: GROUP)
    assert guard.supervise(['unused'], io.StringIO(), None) == 7
    proc.send_signal.assert_not_called()


@pytest.mark.parametrize('limit,current', [(0, 0), (6, 5)])
def test_smaller_limit(limit, current):
    with pytest.raises(RuntimeError):
        guard.check(HOST, dict(GROUP, limit=limit*1024**3, current=current*1024**3))


def test_term_during_launch_and_timeout(monkeypatch, tmp_path):
    import sys
    proc = Mock()
    proc.poll.return_value = None
    proc.wait.side_effect = [guard.subprocess.TimeoutExpired('fake', 20), -9]

    def launch(*args, **kwargs):
        guard.signal.getsignal(guard.signal.SIGTERM)(guard.signal.SIGTERM, None)
        return proc

    path = tmp_path/'guard.jsonl'
    monkeypatch.setattr(sys, 'argv', ['guard', str(path), '--', 'unused'])
    monkeypatch.setattr(guard.subprocess, 'Popen', launch)
    monkeypatch.setattr(guard, 'current_group', lambda: None)
    monkeypatch.setattr(guard.sync_resources, 'snapshot', lambda: HOST)
    monkeypatch.setattr(guard, 'read_group', lambda _: GROUP)
    with pytest.raises(SystemExit) as result:
        guard.main()
    assert result.value.code == 143
    proc.send_signal.assert_called_once_with(guard.signal.SIGINT)
    proc.wait.assert_any_call(timeout=20)
    proc.kill.assert_called_once()
    assert proc.wait.call_count == 2
    with pytest.raises(FileExistsError):
        guard.main()


def test_swap_limit_and_oom_counter(tmp_path):
    for name, value in [('max', guard.HARD), ('swap.max', 123), ('current', 3),
                        ('peak', 4), ('swap.peak', 0)]:
        (tmp_path/('memory.' + name)).write_text(str(value))
    (tmp_path/'memory.stat').write_text('anon 12\nfile 23\n')
    (tmp_path/'memory.events').write_text('max 0\noom 2\noom_kill 0\n')
    assert guard.read_group(tmp_path) == dict(GROUP, anon=12, file=23, current=3, peak=4, swap_limit=123, oom=2)
