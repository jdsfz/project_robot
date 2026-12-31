"""Serve the sync dashboard of one trial directory on 127.0.0.1. Local and read-only.

The trial directory is only read, never created or written: sync_guard creates it,
and it may appear after this server starts. The dashboard is generated in a
temporary directory that reaches the trial records through symlinks.
"""
# 시험을 건드리지 않고 진행 상황을 보려고 화면 생성을 시험 프로세스와 분리했다. 이 서버가 멈춰도 시험은 계속된다.
# 기록 파일이 바뀐 경우에만 다시 만들어 시험 PC의 부하를 줄인다.
# 화면은 기록보다 늦을 수 있고 제어 기능이 없으므로 정지 확인이나 비상정지에 쓰지 않는다.
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import os
from pathlib import Path
import signal
import sys
import tempfile
import threading
import time

import sync_dashboard

HOST = '127.0.0.1'
PORT = 18786
INTERVAL_S = 0.4
SOURCES = ('trace.jsonl', 'run.log', 'advice.jsonl')
HTML = ('index.html', 'text/html; charset=utf-8')
PAGES = {'/': HTML, '/index.html': HTML, '/data.js': ('data.js', 'text/javascript; charset=utf-8')}


class Board:
    """Dashboard files for one trial, regenerated at most every INTERVAL_S."""

    def __init__(self, trial, out):
        trial, self.out = Path(os.path.abspath(trial)), Path(out)
        for name in SOURCES:
            os.symlink(trial / name, self.out / name)  # dangling until the trial writes it
        self.lock = threading.Lock()
        self.error = None
        self.seen = self.stats()
        sync_dashboard.publish(self.out)  # waiting page
        self.due = time.monotonic() + INTERVAL_S

    def stats(self):
        seen = []
        for name in SOURCES:
            try:
                stat = os.stat(self.out / name)
                seen.append((stat.st_mtime_ns, stat.st_size))
            except OSError:
                seen.append(None)
        return seen

    def read(self, name):
        with self.lock:
            if time.monotonic() >= self.due:
                seen = self.stats()  # taken first: a write during publish is picked up next time
                if seen != self.seen:
                    try:
                        sync_dashboard.publish(self.out)
                        self.seen, error = seen, None
                    except (OSError, ValueError) as problem:  # keep the last good page, retry
                        error = f'{type(problem).__name__}: {problem}'
                    if error and error != self.error:
                        print(f'dashboard not updated: {error}', file=sys.stderr, flush=True)
                    self.error = error
                self.due = time.monotonic() + INTERVAL_S
            return (self.out / name).read_bytes()


def handler(board):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            page = PAGES.get(self.path.partition('?')[0])
            if page is None:
                self.send_error(404)
                return
            body = board.read(page[0])
            self.send_response(200)
            self.send_header('Content-Type', page[1])
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.send_header('Cross-Origin-Resource-Policy', 'same-origin')
            self.end_headers()
            if self.command != 'HEAD':
                self.wfile.write(body)

        do_HEAD = do_GET

        def log_message(self, *args):
            pass  # the page polls several times a second

    return Handler


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path, help='trial directory; may not exist yet')
    parser.add_argument('--port', type=int, default=PORT)
    args = parser.parse_args(argv)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))  # remove the temporary directory
    with tempfile.TemporaryDirectory(prefix='sync_live_') as out:
        with ThreadingHTTPServer((HOST, args.port), handler(Board(args.directory, out))) as server:
            print(f'http://{HOST}:{server.server_address[1]}/  <-  {args.directory}', flush=True)
            try:
                server.serve_forever()
            except KeyboardInterrupt:
                pass


if __name__ == '__main__':
    main()
