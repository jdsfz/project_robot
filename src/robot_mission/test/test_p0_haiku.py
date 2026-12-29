"""
P0: ant CLI 로그인(OAuth)으로 Haiku 를 부르는 ask_haiku_cli 시험.

실제 ant·실제 API 를 부르지 않는다. subprocess 는 가짜로 바꾸고(다른 실행 경로는 걸리면 실패),
HTTP 는 127.0.0.1 가짜 서버만 쓴다 (외부 연결은 막아 둔다).

이 시험이 기대하는 것 (C 임의, 다른 파트 미합의)
  oi.ask_haiku_cli(facts, call, connection=None) -> (판단, 공개 문구)   # ask_api 와 같은 반환
  - 토큰은 subprocess.run(['ant', 'auth', 'print-credentials', '--access-token'], ...) 로 받는다.
    shell 을 쓰지 않고, 출력은 잡고(터미널·로그로 흘리지 않음), timeout 을 준다.
  - 요청은 ask_api 와 같고 인증만 'Authorization: Bearer <토큰>' 이다 (x-api-key 를 보내지 않는다).
  - 토큰을 못 받으면 HTTP 를 보내지 않고 oi._Failed 이다. 토큰·ant 출력은 어디에도 남기지 않는다.
  - ANTHROPIC_API_KEY 경로(ask_api, x-api-key)는 그대로다.
"""
from http.client import HTTPConnection
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import logging
import os
import socket
import subprocess
import threading
import time

import pytest

from robot_mission import onboard_inference as oi

KEY = 'sk-test-SECRET'
TOKEN = 'tok-OAUTH-SECRET-1'
ANT = ['ant', 'auth', 'print-credentials', '--access-token']
SECRETS = (TOKEN, 'tok-OAUTH-SECRET-2', 'REFRESH-SECRET', 'STDERR-SECRET')
BASE = {'mission_id': 'm-1', 'phase': 'moving', 'at_base': False, 'cctv_ok': True,
        'candidate_id': 'cam:s1:7'}
FACTS = {'internet_ok': True, 'cctv_ok': True, 'at_base': False, 'has_mission': True,
         'has_candidate': True, 'phase': 'moving'}


class FakeAnt:
    """subprocess.run 자리. 기본은 로그인된 ant: 토큰 한 줄을 내고 0 으로 끝난다."""

    def __init__(self):
        self.calls = []         # (args, kwargs)
        self.spawned = []       # run 이 아닌 경로로 프로세스를 띄우려 한 흔적 (있으면 실패)
        self.stdout, self.stderr, self.code, self.error = TOKEN + '\n', '', 0, None

    def run(self, args, **kwargs):
        self.calls.append((args, kwargs))
        if self.error is not None:
            raise self.error
        text = any(kwargs.get(k) for k in ('text', 'universal_newlines', 'encoding', 'errors'))
        piped = kwargs.get('capture_output') or kwargs.get('stdout') == subprocess.PIPE
        out = (self.stdout if text else self.stdout.encode()) if piped else None
        err = (self.stderr if text else self.stderr.encode()) if piped else None
        if kwargs.get('check') and self.code:
            raise subprocess.CalledProcessError(self.code, args, out, err)
        return subprocess.CompletedProcess(args, self.code, out, err)

    def tripwire(self, name):
        def spawn(*args, **kwargs):
            self.spawned.append((name, args))
            raise AssertionError(f'실제 프로세스 실행 시도: {name} {args!r}')
        return spawn


@pytest.fixture(autouse=True)
def ant(monkeypatch):
    """실제 ant·외부 연결을 막는다. 돌려준 FakeAnt 로 ant 의 답을 바꾼다."""
    fake = FakeAnt()
    monkeypatch.setattr(subprocess, 'run', fake.run)
    for name in ('Popen', 'call', 'check_call', 'check_output', 'getoutput',
                 'getstatusoutput'):
        monkeypatch.setattr(subprocess, name, fake.tripwire(name))
    for name in ('system', 'popen'):
        monkeypatch.setattr(os, name, fake.tripwire('os.' + name))
    real = socket.socket.connect

    def connect(self, address):
        assert address[0] == '127.0.0.1', f'외부 연결 시도: {address}'
        return real(self, address)

    monkeypatch.setattr(socket.socket, 'connect', connect)
    for name in ('ANTHROPIC_API_KEY', 'ANTHROPIC_AUTH_TOKEN'):
        monkeypatch.delenv(name, raising=False)
    yield fake
    assert fake.spawned == []


@pytest.fixture
def server():
    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            body = self.rfile.read(int(self.headers['content-length']))
            httpd.seen.append((self.path, {k.lower(): v for k, v in self.headers.items()},
                               json.loads(body)))
            httpd.answer(self)

        def log_message(self, *_):
            pass
    httpd = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    httpd.daemon_threads, httpd.seen, httpd.port = True, [], httpd.server_address[1]
    httpd.answer = says(200, api_reply())
    httpd.connection = lambda t: HTTPConnection('127.0.0.1', httpd.port, timeout=t)
    threading.Thread(target=httpd.serve_forever, args=(0.01,), daemon=True).start()
    yield httpd
    httpd.shutdown()
    httpd.server_close()


def says(status, body):
    def answer(handler):
        data = json.dumps(body).encode()
        handler.send_response(status)
        handler.send_header('content-length', str(len(data)))
        handler.end_headers()
        handler.wfile.write(data)
    return answer


def api_reply(text='{"choice": "proceed_mission"}', stop='end_turn'):
    return {'stop_reason': stop, 'content': [{'type': 'thinking', 'thinking': ''},
                                             {'type': 'text', 'text': text}]}


def ask_cli(server, facts=FACTS, timeout=None):
    call = oi._Call(oi.API_TIMEOUT_SEC if timeout is None else timeout)
    try:
        return oi.ask_haiku_cli(facts, call, connection=server.connection)
    finally:
        call.finish()


def leaked(*texts):
    """texts 가운데 비밀(토큰·ant 출력)이 들어 있는 것."""
    return [s for s in SECRETS for text in texts if s in str(text)]


def until(judge, check, limit=3.0):
    end = time.monotonic() + limit
    while True:
        out = judge.update(BASE)
        if check(out):
            return out
        assert time.monotonic() < end, out
        time.sleep(0.005)


# ---- ask_haiku_cli 한 번 ----

def test_cli_token_goes_out_as_bearer_and_the_reply_is_read_like_the_key_path(server, ant):
    assert ask_cli(server) == ('proceed', '진행 중인 임무를 계속해도 됨')
    assert len(ant.calls) == 1 and len(server.seen) == 1
    path, headers, body = server.seen[0]
    assert path == '/v1/messages'
    assert headers['authorization'] == f'Bearer {TOKEN}'    # 끝의 줄바꿈은 뗀다
    assert 'x-api-key' not in headers
    assert headers['anthropic-version'] == oi.API_VERSION
    assert body['model'] == oi.API_MODEL == 'claude-haiku-5-5'
    assert body['output_config']['format']['schema'] == oi.SCHEMA
    assert not {'temperature', 'top_p', 'top_k', 'thinking', 'fallbacks'} & set(body)
    assert json.loads(body['messages'][0]['content']) == FACTS
    assert not leaked(json.dumps(body))


def test_ant_is_run_without_a_shell_with_its_output_captured_and_a_time_limit(server, ant):
    budget = oi.API_TIMEOUT_SEC
    ask_cli(server, timeout=budget)
    args, kwargs = ant.calls[0]
    assert isinstance(args, (list, tuple)), '명령은 문자열이 아니라 인자 목록이어야 한다'
    assert os.path.basename(args[0]) == 'ant' and list(args[1:]) == ANT[1:]
    assert not kwargs.get('shell')
    assert kwargs.get('capture_output') or kwargs.get('stdout') == subprocess.PIPE
    # ant 의 오류 출력이 터미널·로그로 흘러가면 안 된다
    assert kwargs.get('capture_output') or kwargs.get('stderr') in (subprocess.PIPE,
                                                                    subprocess.DEVNULL)
    assert isinstance(kwargs.get('timeout'), (int, float)) and 0 < kwargs['timeout'] <= budget


BAD_ANT = {
    'missing': {'error': FileNotFoundError(2, 'No such file or directory', 'ant')},
    'not_allowed': {'error': PermissionError(13, 'Permission denied', 'ant')},
    'logged_out': {'code': 1, 'stdout': '', 'stderr': 'not signed in STDERR-SECRET\n'},
    'failed_with_output': {'code': 2, 'stdout': TOKEN + '\n', 'stderr': 'STDERR-SECRET'},
    'empty': {'stdout': '\n'},
    'json_not_a_token': {'stdout': '{"access_token": "x", "refresh_token": "REFRESH-SECRET"}\n'},
    'two_lines': {'stdout': TOKEN + '\ntok-OAUTH-SECRET-2\n'},
    'header_injection': {'stdout': TOKEN + '\r\nx-evil: 1\n'},
    'inner_space': {'stdout': 'tok OAUTH\n'},
    'not_ascii': {'stdout': 'tök-OAUTH\n'},
}


@pytest.mark.parametrize('case', sorted(BAD_ANT))
def test_without_a_usable_token_nothing_is_sent_and_nothing_secret_is_told(
        server, ant, case, capfd, caplog):
    caplog.set_level(logging.DEBUG)
    for name, value in BAD_ANT[case].items():
        setattr(ant, name, value)
    with pytest.raises(oi._Failed) as caught:
        ask_cli(server)
    assert server.seen == []                                # 토큰 없이 API 를 부르지 않는다
    assert len(ant.calls) == 1                              # 한 번의 요청 안에서 되풀이하지 않는다
    reason = caught.value.reason
    assert isinstance(reason, str) and reason
    assert not leaked(reason, caught.value, caught.value.args)
    # 로그인·설치 문제는 곧 풀리지 않는다: 몇 초마다 ant 를 다시 띄우지 않는다
    assert caught.value.wait is not None and caught.value.wait >= 30
    out, err = capfd.readouterr()
    assert not leaked(out, err, caplog.text)


def test_a_hanging_ant_is_a_failure_not_a_request(server, ant):
    ant.error = subprocess.TimeoutExpired(ANT, 1.0, output=b'STDERR-SECRET')
    with pytest.raises(oi._Failed) as caught:
        ask_cli(server)
    assert server.seen == [] and not leaked(caught.value.reason, caught.value)


@pytest.mark.parametrize('status', [401, 403])
def test_a_refused_token_is_a_failure_and_the_next_ask_fetches_a_new_one(server, ant, status):
    server.answer = says(status, {'type': 'error', 'error': {'type': 'authentication_error'}})
    with pytest.raises(oi._Failed) as caught:
        ask_cli(server)
    assert caught.value.wait is not None and not leaked(caught.value.reason, caught.value)
    ant.stdout = 'tok-OAUTH-SECRET-2\n'                     # 다시 로그인했거나 토큰이 갱신됐다
    server.answer = says(200, api_reply())
    assert ask_cli(server)[0] == 'proceed'
    assert len(ant.calls) == 2                              # 거절된 토큰을 다시 쓰지 않는다
    assert server.seen[-1][1]['authorization'] == 'Bearer tok-OAUTH-SECRET-2'


def test_a_reply_that_contradicts_the_facts_is_dropped_on_the_cli_path_too(server):
    facts = {**FACTS, 'internet_ok': False}
    with pytest.raises(oi._Failed):
        ask_cli(server, facts)                              # 인터넷이 끊겼는데 proceed


def test_success_writes_no_secret_anywhere(server, capfd, caplog):
    caplog.set_level(logging.DEBUG)
    ask_cli(server)
    out, err = capfd.readouterr()
    assert not leaked(out, err, caplog.text)


# ---- API 키 경로는 그대로다 ----

def test_the_key_path_still_sends_x_api_key_and_never_runs_ant(server, ant):
    call = oi._Call(oi.API_TIMEOUT_SEC)
    try:
        assert oi.ask_api(FACTS, call, KEY, server.connection)[0] == 'proceed'
    finally:
        call.finish()
    _, headers, _ = server.seen[0]
    assert headers['x-api-key'] == KEY and 'authorization' not in headers
    assert ant.calls == []


def test_the_default_judge_with_a_key_uses_the_key_and_never_runs_ant(server, ant, monkeypatch):
    monkeypatch.setattr(oi, 'HTTPSConnection', lambda host, timeout: server.connection(timeout))
    judge = oi.OnboardInference(environ={'ANTHROPIC_API_KEY': KEY}, probe=lambda: True,
                                local=lambda facts, call: ('hold', '시험'))
    try:
        assert until(judge, lambda o: o['api'] != oi.UNAVAILABLE)['api'] == 'proceed'
    finally:
        judge.close()
    assert server.seen[0][1]['x-api-key'] == KEY and 'authorization' not in server.seen[0][1]
    assert ant.calls == []


# ---- OnboardInference(api=...) 에 넣었을 때 ----

@pytest.fixture
def judge(server):
    """ask_haiku_cli 를 api 로 넣은 OnboardInference 를 만드는 함수 (가짜 서버로만 간다)."""
    made = []

    def build(probe=lambda: True, **environ):
        made.append(oi.OnboardInference(
            environ=environ, probe=probe,
            api=lambda facts, call: oi.ask_haiku_cli(facts, call, connection=server.connection),
            local=lambda facts, call: ('hold', '시험')))
        return made[-1]

    yield build
    for j in made:
        j.close()


def test_injected_cli_api_gives_its_opinion_through_the_judge(server, ant, judge, capfd):
    # 지금 OnboardInference 는 api 를 넣어도 ANTHROPIC_API_KEY 가 없으면 묻지 않는다. 이 시험은
    # 그 조건을 건드리지 않으려고 값만 채운다 (CLI 경로는 이 값을 보내지 않아야 한다).
    out = until(judge(ANTHROPIC_API_KEY=KEY), lambda o: o['api'] != oi.UNAVAILABLE)
    assert (out['api'], out['local'], out['internet_ok']) == ('proceed', oi.UNAVAILABLE, True)
    _, headers, body = server.seen[0]
    assert headers['authorization'] == f'Bearer {TOKEN}' and 'x-api-key' not in headers
    assert KEY not in json.dumps(headers) + json.dumps(body)
    assert not leaked(json.dumps(out, ensure_ascii=False), *capfd.readouterr())


def test_without_internet_the_injected_cli_api_is_not_asked_and_local_stays_idle(
        server, ant, judge):
    out = until(judge(probe=lambda: False, ANTHROPIC_API_KEY=KEY),
                lambda o: o['api_reason'] == '인터넷 연결 안 됨')
    assert out['local'] == oi.UNAVAILABLE
    time.sleep(0.2)
    assert out['internet_ok'] is False and out['api'] == oi.UNAVAILABLE
    assert out['api_reason'] == '인터넷 연결 안 됨'
    assert ant.calls == [] and server.seen == []            # ant 도 API 도 부르지 않는다


def test_a_logged_out_cli_shows_a_fixed_reason_and_is_not_retried_in_a_loop(server, ant, judge):
    ant.code, ant.stdout, ant.stderr = 1, '', 'not signed in STDERR-SECRET'
    j = judge(ANTHROPIC_API_KEY=KEY)
    out = until(j, lambda o: o['api_reason'] not in ('', '판단을 기다리는 중'))
    assert out['api'] == oi.UNAVAILABLE and out['local'] == oi.UNAVAILABLE
    assert not leaked(json.dumps(out, ensure_ascii=False))
    time.sleep(0.5)
    j.update(BASE)
    assert len(ant.calls) == 1 and server.seen == []
