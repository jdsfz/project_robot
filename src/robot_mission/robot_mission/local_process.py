"""One owned llama.cpp process per exceptional advisory request."""
from contextlib import contextmanager
from http.client import HTTPConnection, HTTPException
import os
from pathlib import Path
import re
import shutil
import socket
import subprocess
import time


def check_files(config):
    """Check the same executable and model the mission would use, without starting either."""
    server = shutil.which(config.get('LLAMA_SERVER') or 'llama-server')
    model = Path(config.get('ONBOARD_MODEL_FILE') or '')
    threads = config.get('ONBOARD_THREADS') or '2'
    if not server or not model.is_file() or not re.fullmatch('[1-9][0-9]{0,2}', threads):
        raise OSError('missing local configuration')
    with model.open('rb') as stream:
        if stream.read(4) != b'GGUF':
            raise OSError('invalid model')
    return server, model, threads


@contextmanager
def local_server(config, port, call):
    server, model, threads = check_files(config)
    host = '127.0.0.1'
    # An existing listener belongs to someone else. Never use or stop it.
    with socket.socket() as check:
        check.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        check.bind((host, port))
    if call.aborted:
        raise TimeoutError
    lib = str(Path(server).resolve().parent)
    env = {'PATH': os.defpath, 'LD_LIBRARY_PATH': lib}
    if os.getenv('LD_LIBRARY_PATH'):
        env['LD_LIBRARY_PATH'] += ':' + os.environ['LD_LIBRARY_PATH']
    args = ['nice', '-n', '10', server, '-m', str(model.resolve()), '-a', 'onboard-local',
            '--host', host, '--port', str(port), '-c', '2048', '-np', '1', '-t', threads,
            '--jinja', '--no-webui']
    with subprocess.Popen(args, env=env, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                          stderr=subprocess.DEVNULL) as proc:
        try:
            while not call.aborted and time.monotonic() < call.deadline:
                if proc.poll() is not None:
                    raise OSError('local process exited')
                conn = HTTPConnection(host, port, timeout=min(.2, call.left()))
                try:
                    conn.request('GET', '/health')
                    ready = conn.getresponse().status == 200
                except (OSError, HTTPException):
                    ready = False
                finally:
                    conn.close()
                if ready and proc.poll() is None and not call.aborted:
                    yield
                    return
                time.sleep(.05)
            raise TimeoutError
        finally:
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=1)
                except subprocess.TimeoutExpired:
                    proc.kill()


if __name__ == '__main__':
    try:
        check_files(os.environ)
    except OSError as error:
        raise SystemExit(f'Local model files unavailable: {error}') from None
    print('Local model executable and GGUF header checked. Inference not tested.')
