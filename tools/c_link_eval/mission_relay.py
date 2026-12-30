"""PC HTTPS relay. Recovery is explicit, bounded and owns only its own SSH child."""
import argparse
from http.server import HTTPServer
import secrets
import shlex
import signal
import subprocess
import sys
import threading

# Only an ephemeral session token crosses SSH. Serialize generation changes so
# cleanup from a previous session cannot remove a replacement token.
REMOTE = '''
import fcntl, os, pathlib, re, signal, sys, tempfile
directory = pathlib.Path(os.environ['XDG_RUNTIME_DIR'])
path = directory / 'c-haiku-relay.key'
key = sys.stdin.readline().strip()
if not re.fullmatch('[0-9a-f]{64}', key):
    sys.exit(1)
def stop(*_):
    raise SystemExit(0)
for sig in (signal.SIGHUP, signal.SIGTERM):
    signal.signal(sig, stop)
fd = os.open(directory, os.O_RDONLY | os.O_DIRECTORY)
tmp = None
try:
    with tempfile.NamedTemporaryFile(dir=directory, mode='w', delete=False) as tmp:
        tmp.write(key)
    fcntl.flock(fd, fcntl.LOCK_EX)
    os.replace(tmp.name, path)
    fcntl.flock(fd, fcntl.LOCK_UN)
    print('Pi relay ready', flush=True)
    sys.stdin.read()
finally:
    fcntl.flock(fd, fcntl.LOCK_EX)
    if path.exists() and path.read_text() == key:
        path.unlink()
    if tmp is not None:
        pathlib.Path(tmp.name).unlink(missing_ok=True)
    os.close(fd)
'''


def command(target, interval):
    if not target or target.startswith('-') or any(c.isspace() for c in target):
        raise ValueError('expected SSH destination')
    args = ['ssh', '-T', '-oBatchMode=yes', '-oStrictHostKeyChecking=yes',
            '-oUpdateHostKeys=no', '-oExitOnForwardFailure=yes', '-oConnectTimeout=7',
            '-oControlMaster=no', '-oControlPath=none']
    if interval:
        args.append(f'-oServerAliveInterval={interval}')
    return args + ['-R', '127.0.0.1:18771:127.0.0.1:18771',
                   '-R', '127.0.0.1:18770:127.0.0.1:18770', target,
                   'python3 -c ' + shlex.quote(REMOTE)]


def session(args, key, stop):
    with subprocess.Popen(args, stdin=subprocess.PIPE) as ssh:
        try:
            try:
                ssh.stdin.write((key + '\n').encode())
                ssh.stdin.flush()
            except BrokenPipeError:
                return ssh.wait()
            while not stop.is_set():
                try:
                    return ssh.wait(timeout=.25)
                except subprocess.TimeoutExpired:
                    continue
            return 0
        finally:
            try:
                ssh.stdin.close()
            except BrokenPipeError:
                pass
            if ssh.poll() is None:
                try:
                    ssh.wait(timeout=7)
                except subprocess.TimeoutExpired:
                    ssh.terminate()


def supervise(server, args, stop, retries, interval):
    for attempt in range(retries + 1):
        if stop.is_set():
            return 0
        server.key = secrets.token_hex(32)
        result = session(args, server.key, stop)
        # Never replay API requests. Retry only the tunnel, not remote application errors.
        if result != 255 or attempt == retries:
            return result
        print(f'SSH unavailable, retry {attempt+1}/{retries}', file=sys.stderr, flush=True)
        if stop.wait(interval):
            return 0


def main(argv=None):
    from sight_bridge import Relay
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('target')
    parser.add_argument('--retries', type=int, default=0)
    parser.add_argument('--interval', type=int, help='SSH keepalive and retry interval in seconds')
    options = parser.parse_args(argv)
    if (options.retries < 0 or (options.interval is not None and options.interval <= 0)
            or (options.retries and not options.interval)):
        parser.error('recovery requires a positive interval and nonnegative retry count')
    args = command(options.target, options.interval)
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: stop.set())
    with HTTPServer(('127.0.0.1', 18771), Relay) as server:
        server.key = secrets.token_hex(32)
        server.due = 0
        worker = threading.Thread(target=server.serve_forever, daemon=True)
        worker.start()
        try:
            return supervise(server, args, stop, options.retries, options.interval)
        finally:
            server.shutdown()
            worker.join()


if __name__ == '__main__':
    sys.exit(main())
