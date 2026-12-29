"""P1-6: 기록 서버가 멈춘 동안의 로컬 보존, 재전송, 중복 방지. 이 PC 안에서만 돈다 (ROS 없음)."""
import json
from pathlib import Path
import signal
import sqlite3
import subprocess
import sys
import threading
import time

import pytest

from robot_mission import decision_feed as feed_module
from robot_mission import project_logs
from robot_mission.decision_feed import DecisionFeed, FeedStore, make_server

EVENT = {'mission_id': 'm1', 'phase': 'moving', 'api': 'proceed', 'local': 'hold',
         'at_base': False, 'cctv_ok': True, 'internet_ok': True, 'reason': '시험'}
URL = 'http://127.0.0.1:18770'


@pytest.fixture(autouse=True)
def clean_env(monkeypatch):
    for name in ('C_DECISION_URL', 'C_DECISION_TOKEN', 'C_DECISION_SPOOL'):
        monkeypatch.delenv(name, raising=False)


class Server:
    """실제 FeedStore 와 기록 파일. 끄기, 다시 켜기, 응답 유실을 만든다 (소켓 없음)."""

    def __init__(self, root):
        self.root, self.lose_reply = root / 'C', False
        self.restart()

    def restart(self):
        run = project_logs.new_run('real', root=self.root)
        self.store = FeedStore(journal=lambda row: project_logs.append_decision(run, row))
        self.store.remember(feed_module.journaled(self.root / 'real'))
        self.up = True

    def __call__(self, host, port, path, body, token):
        if not self.up:
            raise ConnectionRefusedError
        take = self.store.event if path == '/api/events' else self.store.heartbeat
        take(json.loads(body))
        if self.lose_reply:
            self.lose_reply = False
            raise TimeoutError
        return 204

    def saved(self):
        """모든 실행의 파일에 남은 조치 이름."""
        return sorted(json.loads(line)['action']
                      for path in self.root.glob('real/*/*/events.jsonl') for line in path.open())


class Robot:
    """가짜 시계로 전송 스레드 없이 도는 DecisionFeed. 새로 만들면 프로세스 재시작과 같다."""

    now = 100.0

    def __init__(self, server, spool, **kw):
        self.feed = DecisionFeed(URL, '', post=server, start=False, spool=spool,
                                 clock=lambda: Robot.now, **kw)

    def submit(self, *actions):
        for action in actions:
            assert self.feed.submit({**EVENT, 'action': action})

    def run(self, seconds=70):
        end = Robot.now + seconds
        while Robot.now < end:
            Robot.now += max(self.feed.step(), 0.01)


@pytest.fixture
def server(tmp_path):
    return Server(tmp_path)


@pytest.fixture
def spool(tmp_path):
    return tmp_path / 'robot' / 'outbox.db'


def test_outage_then_robot_restart_resends_everything_once_in_order(server, spool):
    first = Robot(server, spool)
    first.submit('a1')
    first.run(1)
    server.up = False
    first.submit('a2', 'a3')
    first.run(5)
    second = Robot(server, spool)       # 못 보낸 채 로봇 프로그램이 다시 시작됨
    second.submit('b1')
    assert second.feed.pending == 3
    server.up = True
    second.run()
    history = server.store.state()['history'][::-1]
    assert [h['action'] for h in history] == ['a1', 'a2', 'a3', 'b1']
    assert [h['seq'] for h in history] == [1, 2, 3, 1]
    assert history[2]['session'] == first.feed.session != second.feed.session
    assert second.feed.pending == 0 and server.saved() == ['a1', 'a2', 'a3', 'b1']


@pytest.mark.parametrize('robot_restarts', [False, True])
@pytest.mark.parametrize('server_restarts', [False, True])
def test_lost_reply_is_saved_once(server, spool, robot_restarts, server_restarts):
    robot = Robot(server, spool)
    server.lose_reply = True
    robot.submit('a1')
    robot.feed.step()                   # 서버는 적었지만 로봇은 응답을 못 받음
    assert robot.feed.pending == 1 and server.saved() == ['a1']
    if server_restarts:
        server.restart()
    if robot_restarts:
        robot = Robot(server, spool)
    robot.run()
    assert robot.feed.pending == 0 and server.saved() == ['a1']
    assert server.store.state()['latest']['action'] == 'a1'     # 화면에는 되살아난다


def test_heartbeat_after_server_restart_restores_screen_without_new_line(server, spool):
    robot = Robot(server, spool)
    robot.submit('a1')
    robot.run(1)
    server.restart()
    assert server.store.state()['latest'] is None
    robot.run(10)
    assert len(server.store.state()['history']) == 1 and server.saved() == ['a1']
    robot.submit('a2')
    robot.run(1)
    assert server.saved() == ['a1', 'a2']


def test_unfinished_line_of_a_crashed_server_is_not_counted(server, spool):
    robot = Robot(server, spool)
    server.lose_reply = True
    robot.submit('a1')
    robot.feed.step()
    path = next(server.root.glob('real/*/*/events.jsonl'))
    path.write_text(path.read_text()[:40])
    assert feed_module.journaled(server.root / 'real') == {}
    server.restart()
    robot.run()
    assert server.store.state()['latest']['action'] == 'a1' and robot.feed.pending == 0


def test_spool_is_bounded_and_drops_the_oldest(server, spool):
    server.up = False
    robot = Robot(server, spool, queue_max=3)
    robot.submit(*'abcde')
    assert robot.feed.pending == 3 and robot.feed.dropped == 2
    server.up = True
    robot.run()
    assert server.saved() == ['c', 'd', 'e'] and server.store.state()['dropped'] == 2


def test_killed_process_keeps_what_it_could_not_send(server, spool):
    code = ('import os, signal, sys; from robot_mission.decision_feed import DecisionFeed\n'
            'feed = DecisionFeed("http://127.0.0.1:1", "", spool=sys.argv[1])\n'
            'for i in range(20): feed.submit({"action": f"k{i:02}"})\n'
            'os.kill(os.getpid(), signal.SIGKILL)')
    done = subprocess.run([sys.executable, '-B', '-c', code, str(spool)], timeout=20,
                          cwd=Path(feed_module.__file__).parents[1])
    assert done.returncode == -signal.SIGKILL
    robot = Robot(server, spool)
    assert robot.feed.pending == 20
    robot.run()
    assert server.saved() == [f'k{i:02}' for i in range(20)]


def test_unusable_spool_falls_back_to_memory(server, spool, tmp_path):
    spool.parent.mkdir()
    spool.write_text('이것은 데이터베이스가 아님' * 50)
    before = spool.read_bytes()
    for path in (spool, tmp_path):      # 다른 파일, 폴더
        robot = Robot(server, path)
        robot.submit(f'a{path.name}')
        robot.run(1)
        assert robot.feed.pending == 0
    assert spool.read_bytes() == before and len(server.saved()) == 2


def test_write_failure_moves_to_memory_and_leftovers_are_not_taken_for_duplicates(server, spool):
    server.up = False
    robot = Robot(server, spool)
    robot.submit('a1', 'a2')
    old = robot.feed.session
    robot.feed._queue._db.execute('PRAGMA query_only=ON')       # 디스크 쓰기 실패
    robot.submit('m1', 'm2')
    assert robot.feed.session != old and robot.feed.pending == 2
    server.up = True
    robot.run()
    assert server.saved() == ['m1', 'm2']
    Robot(server, spool).run()          # 다음 실행이 파일에 남은 것을 보낸다
    assert server.saved() == ['a1', 'a2', 'm1', 'm2']


def test_failed_removal_does_not_resend_forever(server, spool):
    robot = Robot(server, spool)
    robot.submit('a1')
    robot.feed._queue._db.execute('PRAGMA query_only=ON')
    robot.run(10)
    assert robot.feed.pending == 0 and server.saved() == ['a1']
    Robot(server, spool).run()
    assert server.saved() == ['a1']


def test_submit_does_not_wait_for_a_stuck_server(spool):
    release = threading.Event()
    feed = DecisionFeed(URL, '', post=lambda *a: release.wait(5) and 204, spool=spool)
    start = time.monotonic()
    for i in range(500):
        feed.submit({**EVENT, 'action': str(i)})
    feed.close()
    assert time.monotonic() - start < 1.0 and feed.pending == 500
    release.set()


def test_file_is_made_only_when_asked_and_is_private(server, spool, tmp_path, monkeypatch):
    Robot(server, None).submit('a1')
    monkeypatch.setenv('C_DECISION_SPOOL', str(spool))
    assert not DecisionFeed('off', start=False).enabled and not spool.parent.exists()
    DecisionFeed(URL, '', post=server, start=False).submit(EVENT)
    assert spool.stat().st_mode & 0o777 == 0o600
    with sqlite3.connect(spool) as db:
        assert db.execute('SELECT COUNT(*) FROM outbox').fetchone() == (1,)


def test_real_http_server_stops_and_comes_back(server, spool):
    def serve(port):
        web = make_server(port=port, store=server.store)
        threading.Thread(target=web.serve_forever, daemon=True).start()
        return web

    def wait_empty():
        end = time.monotonic() + 15
        while feed.pending and time.monotonic() < end:
            time.sleep(0.02)
        assert not feed.pending

    web = serve(0)
    port = web.server_address[1]
    feed = DecisionFeed(f'http://127.0.0.1:{port}', '', spool=spool)
    feed.submit({**EVENT, 'action': 'before'})
    wait_empty()
    web.shutdown()
    web.server_close()
    for action in ('down1', 'down2'):
        feed.submit({**EVENT, 'action': action})
    time.sleep(0.2)
    assert feed.pending == 2
    server.restart()
    web = serve(port)
    wait_empty()
    feed.close()
    web.shutdown()
    web.server_close()
    assert server.saved() == ['before', 'down1', 'down2']


def test_http_write_failure_is_retryable_and_does_not_consume_sequence(server, spool, monkeypatch):
    """Run the real request handler in memory without opening a listening socket."""
    from http.client import HTTPMessage
    from io import BytesIO

    def fake_init(self, address, handler):
        self.RequestHandlerClass = handler

    monkeypatch.setattr(feed_module.ThreadingHTTPServer, '__init__', fake_init)
    cls = make_server(store=server.store).RequestHandlerClass
    statuses = []

    def post(host, port, path, body, token):
        handler = object.__new__(cls)
        handler.command, handler.path = 'POST', path
        handler.rfile = BytesIO(body)
        handler.headers = HTTPMessage()
        handler.headers['Host'] = 'localhost'
        handler.headers['Content-Type'] = 'application/json'
        handler.headers['Content-Length'] = str(len(body))
        handler._send = statuses.append
        handler.do_POST()
        return statuses[-1]

    def fail(row):
        raise OSError('out of space')

    robot = Robot(post, spool)
    robot.submit('a1', 'a2')
    save = server.store.journal
    server.store.journal = fail
    robot.run(2)
    assert statuses and set(statuses) == {503}
    assert robot.feed.pending == 2 and server.saved() == []
    assert server.store.state()['history'] == []
    server.store.journal = save
    robot.run()
    assert statuses[-1] == 204 and robot.feed.pending == 0
    assert server.saved() == ['a1', 'a2']
    for row in server.store.state()['history']:
        assert post('', 0, '/api/events', json.dumps(row).encode(), '') == 204
    assert server.saved() == ['a1', 'a2']


def test_cli_does_not_silently_disable_storage(monkeypatch):
    from types import SimpleNamespace

    closed = []
    stub = SimpleNamespace(server_close=lambda: closed.append(True))
    monkeypatch.setattr(feed_module, 'make_server', lambda *args, **kwargs: stub)

    def unavailable(*args):
        raise OSError('read only')

    monkeypatch.setattr(project_logs, 'new_run', unavailable)
    with pytest.raises(SystemExit) as error:
        feed_module.main([])
    assert error.value.code == 2 and closed == [True]
