"""Local pipes and temporary keys only, no SSH connection."""
import os
import subprocess
import sys
from types import SimpleNamespace

import pytest
import mission_relay as relay


def test_recovery_preserves_limits_and_does_not_open_console(monkeypatch):
    args = relay.command('user@pi', 4)
    assert '-oServerAliveInterval=4' in args
    assert '-oExitOnForwardFailure=yes' in args
    assert [args[i+1] for i, v in enumerate(args) if v == '-R'] == [
        '127.0.0.1:18771:127.0.0.1:18771', '127.0.0.1:18770:127.0.0.1:18770']
    for bad in ('-F', '', 'test arg'):
        with pytest.raises(ValueError):
            relay.command(bad, 4)
    keys, waits = [], []
    server = SimpleNamespace(due=55)
    stop = SimpleNamespace(is_set=lambda: False, wait=waits.append)
    def attempt(cmd, key, event):
        keys.append(key)
        assert cmd == args and event is stop
        return 255 if len(keys) < 3 else 0
    monkeypatch.setattr(relay, 'session', attempt)
    assert relay.supervise(server, args, stop, 2, 4) == 0
    assert len(set(keys)) == 3 and waits == [4, 4] and server.due == 55
    keys.clear()
    assert relay.supervise(server, args, stop, 0, None) == 255
    assert len(keys) == 1
    monkeypatch.setattr(relay, 'session', lambda *args: 1)
    assert relay.supervise(server, args, stop, 2, 4) == 1
    assert waits == [4, 4]


def test_key_cleanup_and_replacement(tmp_path):
    path = tmp_path / 'c-haiku-relay.key'
    def start(key):
        proc = subprocess.Popen([sys.executable, '-B', '-c', relay.REMOTE],
                                env=dict(os.environ, XDG_RUNTIME_DIR=str(tmp_path)),
                                stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        proc.stdin.write((key+'\n').encode())
        proc.stdin.flush()
        assert proc.stdout.readline() == b'Pi relay ready\n'
        assert path.read_text() == key and path.stat().st_mode & 0o777 == 0o600
        return proc
    with start('a'*64) as first, start('b'*64) as second:
        first.stdin.close()
        assert first.wait(timeout=3) == 0 and path.read_text() == 'b'*64
        second.terminate()
        assert second.wait(timeout=3) == 0
    assert not list(tmp_path.iterdir())
