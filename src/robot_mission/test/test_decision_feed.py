"""
decision_feed 시험. 외부 네트워크를 쓰지 않는다.

로봇 쪽은 가짜 전송(post)으로, 서버 쪽 상태는 FeedStore 로 시험한다. HTTP 처리 시험만 이 PC 안
127.0.0.1 의 임시 포트를 쓴다.
"""

import base64
import http.client
import json
import threading
import time

import pytest

from robot_mission import decision_feed as feed_module
from robot_mission.decision_feed import DecisionFeed, FeedStore, make_server, parse_target

WRITE, VIEW = 'w' * 20, 'v' * 20
EVENT = {'mission_id': 'm1', 'phase': 'to_handover', 'at_base': False, 'cctv_ok': True,
         'candidate_id': 'cctv_0-a-s1-3', 'internet_ok': True, 'api': 'proceed',
         'local': 'hold', 'api_reason': '대상 확인', 'local_reason': '영상 지연',
         'action': 'hold', 'reason': '로컬 판단 우선'}


@pytest.fixture(autouse=True)
def clean_env(monkeypatch):
    for name in ('C_DECISION_URL', 'C_DECISION_TOKEN', 'C_DECISION_VIEW_TOKEN'):
        monkeypatch.delenv(name, raising=False)


class Clock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


class Link:
    """가짜 전송: 서버 상태에 바로 넣는다. down·status 로 장애를 만든다."""

    def __init__(self, store):
        self.store, self.down, self.status, self.lose_reply = store, False, None, False
        self.sent = []

    def __call__(self, host, port, path, body, token):
        if self.down:
            raise OSError('unreachable')
        if self.status:
            return self.status
        self.sent.append((path, json.loads(body)))
        take = self.store.event if path == '/api/events' else self.store.heartbeat
        take(json.loads(body))
        if self.lose_reply:
            self.lose_reply = False
            raise TimeoutError
        return 204


def rig(**kw):
    clock = Clock()
    store = FeedStore(clock=clock, wall=lambda: 1000 + clock.now)
    link = Link(store)
    feed = DecisionFeed(post=link, start=False, clock=clock, wall=lambda: 1000 + clock.now, **kw)
    return clock, store, link, feed


def drain(feed, clock, steps=50):
    for _ in range(steps):
        wait = feed.step()
        if not feed.pending:
            return
        clock.now += wait


def actions(store):
    return [h['action'] for h in reversed(store.state()['history'])]


def test_delivers_in_order_and_suppresses_only_consecutive_repeats():
    clock, store, _, feed = rig()
    for action in ('proceed', 'proceed', 'hold', 'proceed'):
        feed.submit({**EVENT, 'action': action})
    drain(feed, clock)
    assert actions(store) == ['proceed', 'hold', 'proceed']
    latest = store.state()['latest']
    assert latest['seq'] == 3 and latest['session'] == feed.session
    assert store.state()['link'] == 'ok'


def test_outage_queue_is_bounded_and_resent_in_order():
    clock, store, link, feed = rig(queue_max=3)
    link.down = True
    for i in range(5):
        feed.submit({**EVENT, 'action': f'a{i}'})
    for _ in range(20):
        clock.now += feed.step()
    assert feed.pending == 3 and feed.dropped == 2
    link.down = False
    clock.now += feed_module.BACKOFF_MAX_SEC
    drain(feed, clock)
    assert actions(store) == ['a2', 'a3', 'a4']
    clock.now += feed_module.HEARTBEAT_SEC
    feed.step()
    assert store.state()['dropped'] == 2


def test_lost_reply_does_not_duplicate():
    clock, store, link, feed = rig()
    link.lose_reply = True
    feed.submit(EVENT)
    drain(feed, clock)
    assert len(link.sent) == 2 and len(store.state()['history']) == 1


@pytest.mark.parametrize('status,kept', [(400, 0), (413, 0), (401, 1), (403, 1), (500, 1),
                                         (302, 1)])
def test_status_handling(status, kept):
    clock, _, link, feed = rig()
    link.status = status
    feed.submit(EVENT)
    wait = feed.step()
    assert feed.pending == kept and feed.rejected == 1 - kept
    if status in (401, 403):
        assert wait == feed_module.BACKOFF_MAX_SEC


def test_heartbeat_restores_latest_and_reports_disconnect_and_stale():
    clock, store, link, feed = rig()
    assert store.state()['link'] == 'never'
    feed.submit(EVENT)
    drain(feed, clock)
    restarted = FeedStore(clock=clock)
    link.store = restarted
    clock.now += feed_module.HEARTBEAT_SEC
    feed.step()
    assert restarted.state()['latest']['action'] == 'hold'
    assert restarted.state()['link'] == 'ok'
    clock.now += feed_module.DECISION_STALE_SEC + 1      # 임무 노드가 submit 을 멈춤
    feed.step()
    assert restarted.state()['link'] == 'stale'
    assert len(restarted.state()['history']) == 1
    clock.now += feed_module.LINK_LOST_SEC + 1
    assert restarted.state()['link'] == 'lost'


def test_repeated_submit_keeps_decision_fresh_without_new_history():
    clock, store, _, feed = rig()
    for _ in range(6):
        feed.submit(EVENT)
        drain(feed, clock)
        clock.now += feed_module.HEARTBEAT_SEC
        feed.submit(EVENT)
        feed.step()
    assert store.state()['link'] == 'ok' and len(store.state()['history']) == 1


def test_only_contract_fields_leave_and_secrets_are_masked():
    secret = 'sk-ant-api03-' + 'A' * 60
    clock, store, link, feed = rig()
    feed.submit({**EVENT, 'thinking': '내부 사고', 'raw': secret, 'api': 'drive_forward',
                 'api_reason': f'키 {secret} token=abc123 Bearer zzz', 'cctv_ok': 'yes',
                 'reason': '가' * 150 + ' ' + secret})
    drain(feed, clock)
    sent = json.dumps(link.sent, ensure_ascii=False)
    assert secret not in sent and 'sk-ant' not in sent and 'abc123' not in sent
    assert 'zzz' not in sent and '내부 사고' not in sent
    latest = store.state()['latest']
    assert latest['api'] == 'unavailable' and latest['cctv_ok'] is None
    assert len(latest['reason']) <= 200
    assert latest['candidate_id'] == EVENT['candidate_id']


def test_submit_never_raises_and_close_stops():
    _, _, _, feed = rig()
    assert feed.submit(None) is True and feed.submit('x') is False
    feed.close()
    assert feed.submit(EVENT) is False


def test_blocked_transport_does_not_block_submit_or_close():
    release = threading.Event()

    def stuck(*args):
        release.wait(5)
        return 204

    feed = DecisionFeed(post=stuck)
    started = time.monotonic()
    for i in range(1000):
        feed.submit({**EVENT, 'action': str(i)})
    feed.close()
    assert time.monotonic() - started < 1.0
    assert feed.pending <= feed_module.QUEUE_MAX
    release.set()


@pytest.mark.parametrize('url,token', [
    ('http://192.168.0.10:18770', WRITE), ('http://example.com', WRITE),
    ('https://127.0.0.1', ''), ('http://100.64.0.1', 'short'), ('http://u:p@127.0.0.1', ''),
    ('http://127.0.0.1/api', ''), ('http://127.0.0.1:notaport', '')])
def test_robot_refuses_other_destinations(url, token):
    with pytest.raises(ValueError):
        parse_target(url, token)
    feed = DecisionFeed(url, token, start=False)
    assert not feed.enabled and feed.submit(EVENT) is False


@pytest.mark.parametrize('found,picked', [
    (['fd7a:115c:a1e0::1', '100.100.1.2'], '100.100.1.2'),
    (['192.168.0.9', 'fd7a:115c:a1e0::1'], 'fd7a:115c:a1e0::1'), (['8.8.8.8'], None)])
def test_tailnet_name_resolution(monkeypatch, found, picked):
    used = []

    class Fake:
        def __init__(self, host, port, timeout):
            used.append(host)

        def request(self, *args):
            pass

        def getresponse(self):
            return type('Reply', (), {'status': 204})()

        def close(self):
            pass

    monkeypatch.setattr(feed_module.socket, 'getaddrinfo',
                        lambda *a, **k: [(0, 0, 0, '', (ip, 1)) for ip in found])
    monkeypatch.setattr(feed_module.http.client, 'HTTPConnection', Fake)
    if picked is None:
        with pytest.raises(OSError):
            feed_module.http_post('pc.t.ts.net', 1, '/', b'{}', WRITE)
    else:
        assert feed_module.http_post('pc.t.ts.net', 1, '/', b'{}', WRITE) == 204
    assert used == ([picked] if picked else [])


def test_allowed_destinations_and_off(monkeypatch):
    assert parse_target('http://127.0.0.1', '') == ('127.0.0.1', feed_module.DEFAULT_PORT)
    assert parse_target('http://100.100.1.2:9', WRITE) == ('100.100.1.2', 9)
    assert parse_target('http://pc.tail1.ts.net', WRITE)[0] == 'pc.tail1.ts.net'
    monkeypatch.setenv('C_DECISION_URL', 'off')
    assert not DecisionFeed(start=False).enabled


@pytest.mark.parametrize('host,token,view', [
    ('0.0.0.0', WRITE, VIEW), ('192.168.0.5', WRITE, VIEW), ('::', WRITE, VIEW),
    ('100.64.0.1', '', ''), ('100.64.0.1', WRITE, ''), ('100.64.0.1', WRITE, WRITE)])
def test_server_refuses_to_open(host, token, view):
    with pytest.raises(ValueError):
        make_server(host, 0, token=token, view_token=view)


@pytest.mark.parametrize('d_url', ['javascript:alert(1)', 'http://a/"><script>', 'file:///x',
                                   'http://u:p@h/', "http://h/;script-src 'x'"])
def test_server_refuses_bad_dashboard_address(d_url):
    with pytest.raises(ValueError):
        make_server(port=0, d_url=d_url)


@pytest.fixture
def server():
    running = []

    def start(**kw):
        instance = make_server(port=0, **kw)
        threading.Thread(target=instance.serve_forever, args=(0.05,), daemon=True).start()
        running.append(instance)
        return instance

    yield start
    for instance in running:
        instance.shutdown()
        instance.server_close()


def call(instance, method, path, body=None, headers=None):
    connection = http.client.HTTPConnection('127.0.0.1', instance.server_address[1], timeout=3)
    try:
        connection.request(method, path, body, headers or {})
        reply = connection.getresponse()
        return reply.status, dict(reply.getheaders()), reply.read().decode()
    finally:
        connection.close()


def basic(password):
    return {'Authorization': 'Basic ' + base64.b64encode(f'c:{password}'.encode()).decode()}


def record(**more):
    return json.dumps({**EVENT, 'session': 'a' * 32, 'seq': 1, 'time': 1.0, **more})


JSON = {'Content-Type': 'application/json', 'Authorization': f'Bearer {WRITE}'}


def test_http_auth_and_no_control_surface(server):
    instance = server(token=WRITE, view_token=VIEW)
    assert call(instance, 'GET', '/')[0] == 401
    assert call(instance, 'GET', '/api/state', headers=basic(WRITE))[0] == 401
    assert call(instance, 'GET', '/api/state', headers={'Authorization': 'Basic !!'})[0] == 401
    assert call(instance, 'POST', '/api/events', record(),
                {'Content-Type': 'application/json'})[0] == 401
    assert call(instance, 'POST', '/api/events', record(), {**JSON, **basic(VIEW)})[0] == 401
    assert call(instance, 'GET', '/', headers={**basic(VIEW), 'Host': 'evil.example'})[0] == 403
    status, _, body = call(instance, 'POST', '/api/events', record(), JSON)
    assert (status, body) == (204, '')
    for method in ('PUT', 'DELETE', 'PATCH', 'OPTIONS'):
        assert call(instance, method, '/api/state', headers=basic(VIEW))[0] == 501
    assert call(instance, 'POST', '/api/estop', '{}', JSON)[0] == 404
    state = call(instance, 'GET', '/api/state', headers=basic(VIEW))
    assert state[0] == 200 and WRITE not in state[2] and VIEW not in state[2]


def test_http_rejects_bad_bodies(server):
    instance = server(token=WRITE, view_token=VIEW)
    assert call(instance, 'POST', '/api/events', record(),
                {**JSON, 'Content-Type': 'text/plain'})[0] == 415
    assert call(instance, 'POST', '/api/events', 'x' * 9000, JSON)[0] == 413
    for body in ('{', '[1]', record(seq=0), record(session='<b>'), record(time='now'),
                 '[' * 5000, '{"latest": 1}'):
        assert call(instance, 'POST', '/api/events', body, JSON)[0] == 400, body[:30]
    assert call(instance, 'POST', '/api/heartbeat', '[]', JSON)[0] == 400
    assert instance.store.state()['history'] == []


def test_page_never_injects_event_text_and_dashboard_is_opt_in(server):
    plain = server()
    attack = '<script>alert(1)</script>'
    call(plain, 'POST', '/api/events', record(reason=attack), {'Content-Type': 'application/json'})
    status, headers, page = call(plain, 'GET', '/')
    assert status == 200 and attack not in page and '<iframe' not in page
    assert "script-src 'self'" in headers['Content-Security-Policy']
    assert "frame-src 'none'" in headers['Content-Security-Policy']
    script = call(plain, 'GET', '/app.js')[2]
    assert 'textContent' in script and 'innerHTML' not in script
    assert 'POST' not in script
    both = server(d_url='http://127.0.0.1:8080/?a=1&b=2')
    _, headers, page = call(both, 'GET', '/')
    assert '<iframe' not in page and '제어 가능' in page
    assert '<a href="http://127.0.0.1:8080/?a=1&amp;b=2"' in page
    assert 'target="_blank" rel="noopener noreferrer"' in page
    assert "frame-src 'none'" in headers['Content-Security-Policy']


def test_end_to_end_on_loopback_ignores_reply(server):
    instance = server(token=WRITE, view_token=VIEW)
    url = f'http://127.0.0.1:{instance.server_address[1]}'
    feed = DecisionFeed(url, WRITE)
    try:
        feed.submit(EVENT)
        deadline = time.monotonic() + 5
        while not instance.store.state()['history'] and time.monotonic() < deadline:
            time.sleep(0.02)
        assert instance.store.state()['latest']['action'] == 'hold'
    finally:
        feed.close()


@pytest.mark.parametrize('reason', ['Authorization: Bearer uniqueValue', '{"api_key": "uniqueValue"}',
                                    "token='long uniqueValue with spaces'"])
def test_secret_in_diagnostic_text(reason):
    assert 'uniqueValue' not in feed_module.sanitize({'reason': reason})['reason']


@pytest.mark.parametrize('args, expected', [([], 'real'), (['--log-env', 'gazebo'], 'gazebo')])
def test_project_log_profile(tmp_path, monkeypatch, args, expected):
    from robot_mission import project_logs
    from types import SimpleNamespace

    monkeypatch.setattr(project_logs, 'log_root', lambda: tmp_path)
    server = SimpleNamespace(server_address=('127.0.0.1', 0), store=FeedStore(),
                             serve_forever=lambda: None, server_close=lambda: None)
    monkeypatch.setattr(feed_module, 'make_server', lambda *a, **kw: server)
    feed_module.main(args)
    assert [path.name for path in tmp_path.iterdir()] == [expected]
    assert len(list(tmp_path.glob(f'{expected}/*/*/.c-log-complete'))) == 1
