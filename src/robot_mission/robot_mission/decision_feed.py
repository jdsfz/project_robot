"""
로봇 → 서버 단방향 판단 기록 전송과 읽기 전용 대시보드.

C 임의, 다른 파트 미합의 (필드·포트·주기·상한 모두). 서버는 받은 것을 보여 주기만 한다.
로봇에 명령하거나 판단을 바꾸는 경로가 없고, 로봇은 서버의 응답 본문을 읽지 않는다.
표준 라이브러리만 쓴다. 사용법은 src/robot_mission/DECISION_FEED.md.

로봇 쪽:  feed = DecisionFeed(); feed.submit(event); feed.close()   (모두 기다리지 않음)
서버:     python3 -m robot_mission.decision_feed [--host 127.0.0.1] [--port 18770]
"""

import argparse
import base64
from collections import deque
from collections import OrderedDict
import hmac
import http.client
from http.server import BaseHTTPRequestHandler
from http.server import ThreadingHTTPServer
import ipaddress
import json
import logging
import os
from pathlib import Path
import re
import socket
import sqlite3
import threading
import time
from urllib.parse import urlsplit
import uuid

DEFAULT_PORT = 18770
DEFAULT_URL = f'http://127.0.0.1:{DEFAULT_PORT}'
QUEUE_MAX = 200             # 로봇이 보내지 못하고 쌓아 두는 판단 수. 넘으면 오래된 것부터 버림
SPOOL_MAX = 10000           # 보존 파일을 쓸 때의 같은 상한
HISTORY_MAX = 500           # 서버가 메모리에 두는 이력 수
SESSIONS_MAX = 16           # 멱등 처리용으로 기억하는 로봇 실행 수
RUNS_MAX = 20               # 서버를 켤 때 받은 번호를 되살리려고 읽는 이전 실행 수
BODY_MAX = 8192
HEARTBEAT_SEC = 2.0
HTTP_TIMEOUT_SEC = 3.0
BACKOFF_MIN_SEC, BACKOFF_MAX_SEC = 0.5, 30.0
LINK_LOST_SEC = 6.0         # 서버가 이 시간 동안 아무것도 못 받으면 '연결 끊김'
DECISION_STALE_SEC = 5.0    # 임무 노드의 submit 이 이 시간 끊기면 '판단 갱신 없음'
TOKEN_MIN = 16
CONNECTIONS_MAX = 16

CHOICES = ('proceed', 'hold', 'return_base', 'unavailable')
ID_KEYS = ('mission_id', 'phase', 'candidate_id', 'action')
TEXT_KEYS = ('api_reason', 'local_reason', 'reason')
BOOL_KEYS = ('at_base', 'cctv_ok', 'internet_ok')
JUDGE_KEYS = ('api', 'local')
ID_MAX, TEXT_MAX = 96, 200
TAILSCALE_NETS = (ipaddress.ip_network('100.64.0.0/10'),
                  ipaddress.ip_network('fd7a:115c:a1e0::/48'))
SECRET = re.compile(
    r'(?i)(sk-[A-Za-z0-9_\-]{8,}|tskey-[A-Za-z0-9_\-]+|bearer\s+\S+|basic\s+[A-Za-z0-9+/=]{8,}'
    r'|(?:api[_-]?key|token|secret|password|authorization)["\x27]?\s*[=:]\s*'
    r'(?:"[^"]*"|\x27[^\x27]*\x27|(?:(?:bearer|basic)\s+)?\S+)'
    r'|[a-z][a-z0-9+.\-]*://[^\s/@]+@\S+|[A-Za-z0-9_+/=]{40,})')

log = logging.getLogger('decision_feed')


def _clean(value, limit):
    if not isinstance(value, str):
        return ''
    head = value[:limit * 4]
    return ''.join(c if c.isprintable() else ' ' for c in head)[:limit]


def sanitize(event):
    """계약에 있는 필드만 골라 길이를 제한한다. 설명의 비밀처럼 보이는 조각은 가린다."""
    event = event if isinstance(event, dict) else {}
    out = {k: _clean(event.get(k), ID_MAX) for k in ID_KEYS}
    out['action'] = SECRET.sub('[가림]', out['action'])[:ID_MAX]
    for k in TEXT_KEYS:
        # 먼저 가린 뒤 자른다: 잘린 비밀 조각이 남지 않게
        out[k] = _clean(SECRET.sub('[가림]', _clean(event.get(k), TEXT_MAX * 4)), TEXT_MAX)
    for k in BOOL_KEYS:
        out[k] = event.get(k) if isinstance(event.get(k), bool) else None
    for k in JUDGE_KEYS:
        out[k] = event.get(k) if event.get(k) in CHOICES else 'unavailable'
    return out


def is_tailscale(host):
    """Tailscale 대역의 IP 문자열인가."""
    try:
        ip = ipaddress.ip_address(host)
    except ValueError:
        return False
    return any(ip in net for net in TAILSCALE_NETS)


def is_loopback(host):
    """이 PC 안 주소인가."""
    if host == 'localhost':
        return True
    try:
        return ipaddress.ip_address(host).is_loopback
    except ValueError:
        return False


def parse_target(url, token):
    """(host, port). 이 PC 나 Tailscale 주소가 아니면 ValueError. 주소 밖으로는 보내지 않는다."""
    parts = urlsplit(url)
    host, port = parts.hostname, parts.port or DEFAULT_PORT
    if parts.scheme != 'http' or not host or parts.username or parts.password:
        raise ValueError('주소는 http://호스트[:포트] 형식이어야 함')
    if parts.path not in ('', '/') or parts.query or parts.fragment:
        raise ValueError('주소에 경로·질의를 붙이지 않음')
    if is_loopback(host):
        return host, port
    if not (is_tailscale(host) or host.endswith('.ts.net')):
        raise ValueError('이 PC 또는 Tailscale 주소(100.64/10, *.ts.net)만 허용')
    if len(token) < TOKEN_MIN:
        raise ValueError(f'다른 PC 로 보낼 때는 {TOKEN_MIN}자 이상의 토큰이 필요함')
    return host, port


def http_post(host, port, path, body, token, timeout=HTTP_TIMEOUT_SEC):
    """상태 코드만 돌려준다. 응답 본문은 읽지 않고, 리다이렉트·프록시를 따르지 않는다."""
    if host.endswith('.ts.net'):
        found = [a[4][0] for a in socket.getaddrinfo(host, port, type=socket.SOCK_STREAM)]
        # IPv4 를 먼저: 서버는 보통 Tailscale IPv4 에 연다
        address = next(iter(sorted(filter(is_tailscale, found), key=lambda a: ':' in a)), None)
        if address is None:
            raise OSError('이름이 Tailscale 주소로 풀리지 않음')
        host = address
    headers = {'Content-Type': 'application/json', 'Connection': 'close'}
    if token:
        headers['Authorization'] = f'Bearer {token}'
    connection = http.client.HTTPConnection(host, port, timeout=timeout)
    try:
        connection.request('POST', path, body, headers)
        return connection.getresponse().status
    finally:
        connection.close()


class _Memory:
    """못 보낸 판단의 메모리 큐. 프로세스가 끝나면 사라진다."""

    def __init__(self, limit):
        self._items, self._limit = deque(), limit

    def __len__(self):
        return len(self._items)

    def push(self, event):
        """넣고, 상한을 넘어 버린 수를 돌려준다."""
        self._items.append(event)
        if len(self._items) <= self._limit:
            return 0
        self._items.popleft()
        return 1

    def first(self):
        return self._items[0] if self._items else None

    def remove(self, event):
        if self._items and self._items[0] is event:     # 그 사이 넘쳐서 밀려났을 수 있다
            self._items.popleft()


class _Spool:
    """같은 큐를 SQLite 파일에 둔다. 다음 프로세스가 이어서 보낸다. 실패하면 sqlite3.Error."""

    def __init__(self, path, limit):
        path.parent.mkdir(parents=True, exist_ok=True)
        os.close(os.open(path, os.O_CREAT | os.O_RDWR, 0o600))
        self._limit = limit
        self._db = sqlite3.connect(path, timeout=0.2, check_same_thread=False)
        # WAL + NORMAL: 넣을 때마다 디스크 동기화를 기다리지 않으면서, 전원이 나가도 파일은 깨지지 않는다
        self._db.execute('PRAGMA journal_mode=WAL')
        self._db.execute('PRAGMA synchronous=NORMAL')
        with self._db:
            self._db.execute(
                'CREATE TABLE IF NOT EXISTS outbox (id INTEGER PRIMARY KEY, session TEXT NOT NULL,'
                ' seq INTEGER NOT NULL, event TEXT NOT NULL, UNIQUE (session, seq))')

    def __len__(self):
        return self._db.execute('SELECT COUNT(*) FROM outbox').fetchone()[0]

    def push(self, event):
        with self._db:
            self._db.execute('INSERT INTO outbox (session, seq, event) VALUES (?, ?, ?)',
                             (event['session'], event['seq'], json.dumps(event)))
            return self._db.execute(
                'DELETE FROM outbox WHERE id <= (SELECT MAX(id) FROM outbox) - ?',
                (self._limit,)).rowcount

    def first(self):
        row = self._db.execute('SELECT event FROM outbox ORDER BY id LIMIT 1').fetchone()
        return json.loads(row[0]) if row else None

    def remove(self, event):
        with self._db:
            self._db.execute('DELETE FROM outbox WHERE session = ? AND seq = ?',
                             (event['session'], event['seq']))


class DecisionFeed:
    """
    판단을 큐에 넣고 뒤에서 순서대로 보낸다. 어떤 호출도 네트워크를 기다리거나 예외를 내지 않는다.

    환경 변수: C_DECISION_URL (기본 http://127.0.0.1:18770, 'off' 면 끔), C_DECISION_TOKEN,
    C_DECISION_SPOOL (못 보낸 판단을 둘 파일. 비우면 메모리에만 둔다).
    보존 파일이 있으면 서버나 이 프로세스가 멈춰도 남은 판단을 원래 session·seq 로 다시 보내고,
    서버가 그 번호로 중복을 거른다. 파일을 못 쓰게 되면 메모리로 바꾸고 계속한다.
    """

    def __init__(self, url=None, token=None, *, post=http_post, start=True, queue_max=None,
                 spool=None, clock=time.monotonic, wall=time.time):
        """설정이 틀려도 예외 없이 만들어지고 전송만 끈다."""
        url = url if url is not None else os.environ.get('C_DECISION_URL', DEFAULT_URL)
        self._token = token if token is not None else os.environ.get('C_DECISION_TOKEN', '')
        self._post, self._clock, self._wall = post, clock, wall
        self._memory_max = max(1, queue_max or QUEUE_MAX)
        self._queue = _Memory(self._memory_max)
        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._closed = False
        self._target = None
        self.session = uuid.uuid4().hex
        self.seq = 0
        self.dropped = 0            # 큐가 넘쳐 버린 수
        self.rejected = 0           # 서버가 형식 오류로 거절해 버린 수
        self._last_content = None
        self._last_submit = None
        self._delivered = None      # 마지막으로 전달된 판단 (서버 재시작 복구용)
        self._next_beat = 0.0
        self._backoff = BACKOFF_MIN_SEC
        self._not_before = 0.0
        if url.strip().lower() != 'off':
            try:
                self._target = parse_target(url.strip(), self._token)
            except ValueError as error:
                log.warning('판단 전송을 끔: %s', error)
        spool = str(os.environ.get('C_DECISION_SPOOL', '') if spool is None else spool).strip()
        if spool and self._target:
            try:
                self._queue = _Spool(Path(spool).expanduser(), max(1, queue_max or SPOOL_MAX))
            except (OSError, RuntimeError, sqlite3.Error) as error:
                log.warning('판단 보존 파일을 열 수 없어 메모리에만 둠: %s', error)
        self._thread = None
        if start and self._target:
            self._thread = threading.Thread(target=self._run, name='decision-feed', daemon=True)
            self._thread.start()

    @property
    def enabled(self):
        """보낼 수 있는 상태인가."""
        return self._target is not None and not self._closed

    @property
    def pending(self):
        """아직 못 보낸 판단 수."""
        with self._lock:
            return self._use('__len__') or 0

    def _use(self, call, *args):
        """큐를 쓴다(_lock 안에서). 파일이 고장 나면 메모리 큐로 바꾸고 None 을 돌려준다."""
        try:
            return getattr(self._queue, call)(*args)
        except sqlite3.Error as error:
            log.warning('판단 보존 파일 오류로 메모리에만 둠: %s', error)
            self._queue = _Memory(self._memory_max)
            # 파일에 남은 앞 번호를 다음 실행이 보낼 때 서버가 중복으로 버리지 않게 session 을 바꾼다
            self.session, self.seq = uuid.uuid4().hex, 0
            return None

    def submit(self, event):
        """바로 앞과 내용이 같으면 넣지 않는다. 넣었으면 True."""
        try:
            content = sanitize(event)
            if not self.enabled:
                return False
            with self._lock:
                self._last_submit = self._clock()
                if content == self._last_content:
                    return False
                self._last_content = content
                dropped = None
                while dropped is None:      # 파일에 못 넣었으면 메모리 큐에 다시 넣는다
                    self.seq += 1
                    dropped = self._use('push', {**content, 'session': self.session,
                                                 'seq': self.seq, 'time': self._wall()})
                self.dropped += dropped
            self._wake.set()
            return True
        except Exception:   # noqa: BLE001 — 기록 실패가 임무 노드를 멈추면 안 된다
            log.warning('판단 기록 실패', exc_info=False)
            return False

    def close(self):
        """신호만 주고 바로 돌아온다. 아직 못 보낸 것은 보존 파일에만 남는다."""
        self._closed = True
        self._wake.set()

    def step(self):
        """보낼 것 하나를 처리하고, 다음 처리까지 기다릴 초를 돌려준다. 전송 스레드와 시험이 쓴다."""
        now = self._clock()
        if now < self._not_before:
            return self._not_before - now
        with self._lock:
            event = self._use('first')
            age = None if self._last_submit is None else round(now - self._last_submit, 1)
            counts = {'dropped': self.dropped, 'rejected': self.rejected}
        if event is None:
            if now < self._next_beat:
                return self._next_beat - now
            path, payload = '/api/heartbeat', {
                'session': self.session, 'last_submit_age': age, 'latest': self._delivered,
                **counts}
        else:
            path, payload = '/api/events', event
        try:
            body = json.dumps(payload).encode()
            status = self._post(*self._target, path, body, self._token)
        except Exception:   # noqa: BLE001 — 연결 실패 종류와 관계없이 나중에 다시
            status = None
        if status is not None and 200 <= status < 300:
            self._backoff = BACKOFF_MIN_SEC
            self._next_beat = now + HEARTBEAT_SEC
            if event is None:
                return HEARTBEAT_SEC
            self._delivered = event
            self._discard(event)
            return 0.0
        if status in (400, 413, 415) and event is not None:
            # 다시 보내도 같은 결과인 한 건이 뒤를 영원히 막지 않게 버린다
            self.rejected += 1
            self._discard(event)
            return 0.0
        wait = BACKOFF_MAX_SEC if status in (401, 403) else self._backoff
        self._backoff = min(self._backoff * 2, BACKOFF_MAX_SEC)
        self._not_before = now + wait
        return wait

    def _discard(self, event):
        with self._lock:
            self._use('remove', event)

    def _run(self):
        while not self._closed:
            try:
                wait = self.step()
            except Exception:   # noqa: BLE001
                wait = BACKOFF_MAX_SEC
            if wait > 0:
                self._wake.wait(wait)
                self._wake.clear()


def journaled(root):
    """이전 서버 실행들이 root/날짜/실행/events.jsonl 에 남긴 session 별 마지막 seq."""
    seen = OrderedDict()
    for path in sorted(root.glob('*/*/events.jsonl'))[-RUNS_MAX:]:
        try:
            lines = path.read_text(encoding='utf-8', errors='replace').splitlines()
        except OSError:
            continue
        for line in lines:
            try:
                record = FeedStore._record(json.loads(line))
            except (ValueError, RecursionError):    # 쓰다 만 줄은 받은 것으로 치지 않는다
                continue
            session = record['session']
            seen[session] = max(record['seq'], seen.get(session, 0))
            seen.move_to_end(session)
    return seen


class FeedStore:
    """서버의 최근 상태와 선택적 프로젝트 기록."""

    def __init__(self, clock=time.monotonic, wall=time.time, *, journal=None):
        self.journal = journal
        self._clock, self._wall = clock, wall
        self._lock = threading.Lock()
        self._history = deque(maxlen=HISTORY_MAX)
        self._last_seq = OrderedDict()      # session -> 받은 마지막 seq
        self._latest = None
        self._heard = None                  # (단조, 벽) 마지막 수신
        self._submit_at = None              # 임무 노드가 마지막으로 submit 한 단조 시각
        self._dropped = self._rejected = 0

    @staticmethod
    def _record(data):
        """받은 판단을 다시 거른다. 형식이 틀리면 ValueError."""
        if not isinstance(data, dict):
            raise ValueError('객체가 아님')
        session, seq, stamp = data.get('session'), data.get('seq'), data.get('time')
        if not (isinstance(session, str) and re.fullmatch(r'[0-9a-f]{32}', session)):
            raise ValueError('session')
        if type(seq) is not int or not 0 < seq < 2 ** 53:
            raise ValueError('seq')
        if type(stamp) not in (int, float) or not 0 <= stamp < 1e11:
            raise ValueError('time')
        return {**sanitize(data), 'session': session, 'seq': seq, 'time': stamp}

    def remember(self, seen):
        """앞선 서버 실행이 이미 파일에 남긴 session 별 마지막 seq 를 알려 준다."""
        with self._lock:
            for session, seq in list(seen.items())[-SESSIONS_MAX:]:
                self._last_seq[session] = max(seq, self._last_seq.get(session, 0))

    def _add(self, record, strict):
        session = record['session']
        if record['seq'] <= self._last_seq.get(session, 0):
            if self._latest is None:        # 서버 재시작: 파일에는 이미 있으니 화면에만 되살린다
                self._latest = {**record, 'received': self._wall()}
                self._history.append(self._latest)
            return False
        received = {**record, 'received': self._wall()}
        if self.journal is not None:
            # Write only accepted, deduplicated payload fields. No headers or credentials.
            safe = {key: SECRET.sub('[가림]', value) if isinstance(value, str) else value
                    for key, value in received.items()}
            try:
                self.journal(safe)
            except OSError:
                # Keep the local preview available, but do not commit the sequence
                # or acknowledge an HTTP submission until the write succeeds.
                log.warning('판단 파일 기록 실패. 송신기의 재전송이 필요합니다.')
                if strict:
                    raise
                self._latest = received
                return True
        self._last_seq[session] = record['seq']
        self._last_seq.move_to_end(session)
        while len(self._last_seq) > SESSIONS_MAX:
            self._last_seq.popitem(last=False)
        self._latest = received
        self._history.append(received)
        return True

    def event(self, data, *, strict=False):
        """판단 하나를 받는다. 새것이면 True."""
        record = self._record(data)
        with self._lock:
            self._heard = (self._clock(), self._wall())
            self._submit_at = self._clock()
            return self._add(record, strict)

    def heartbeat(self, data, *, strict=False):
        """생존 신호를 받는다."""
        if not isinstance(data, dict):
            raise ValueError('객체가 아님')
        latest = None if data.get('latest') is None else self._record(data['latest'])
        age = data.get('last_submit_age')
        counts = [data.get(k) for k in ('dropped', 'rejected')]
        with self._lock:
            now = self._clock()
            self._heard = (now, self._wall())
            self._submit_at = (now - age) if type(age) in (int, float) and 0 <= age < 1e9 else None
            self._dropped, self._rejected = [
                c if type(c) is int and 0 <= c < 2 ** 53 else 0 for c in counts]
            if latest:
                self._add(latest, strict)

    def state(self):
        """화면에 줄 상태."""
        with self._lock:
            now = self._clock()
            silent = None if self._heard is None else now - self._heard[0]
            idle = None if self._submit_at is None else now - self._submit_at
            if silent is None:
                link = 'never'
            elif silent > LINK_LOST_SEC:
                link = 'lost'
            elif idle is None or idle > DECISION_STALE_SEC:
                link = 'stale'
            else:
                link = 'ok'
            return {'link': link,
                    'silent_sec': None if silent is None else round(silent, 1),
                    'heard': None if self._heard is None else self._heard[1],
                    'latest': self._latest, 'dropped': self._dropped,
                    'rejected': self._rejected, 'history': list(self._history)[::-1]}


PAGE = """<!doctype html>
<html lang="ko"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>C 판단 기록 (읽기 전용)</title><link rel="stylesheet" href="/style.css"></head><body>
<h1>C 판단 기록 <small>읽기 전용 · 서버는 로봇을 조작하지 않습니다</small></h1>
<p id="link" class="bar">불러오는 중</p>
<div class="cards">
 <section><h2>API(Haiku) 판단</h2><p class="big" id="api">-</p><p id="api_reason"></p></section>
 <section><h2>로컬 판단</h2><p class="big" id="local">-</p><p id="local_reason"></p></section>
 <section><h2>실제 적용 조치</h2><p class="big" id="action">-</p><p id="reason"></p></section>
 <section><h2>상태</h2><p id="status">-</p><p id="times"></p></section>
</div>
<h2>이력 (새 것부터)</h2>
<table><thead><tr><th>로봇 시각</th><th>수신 시각</th><th>임무</th><th>단계</th><th>API</th>
<th>로컬</th><th>적용</th><th>이유</th><th>CCTV</th><th>인터넷</th></tr></thead>
<tbody id="history"></tbody></table>
__DASHBOARD__
<script src="/app.js"></script></body></html>
"""

APP_JS = """'use strict';
const byId = (id) => document.getElementById(id);
const put = (id, text) => { byId(id).textContent = text; };
const when = (s) => (s ? new Date(s * 1000).toLocaleString('ko-KR') : '-');
const onOff = (v) => (v === true ? '정상' : v === false ? '끊김' : '모름');
const LINK = {never: '아직 받은 것 없음', lost: '연결 끊김 — 아래는 마지막으로 받은 값',
  stale: '연결됨, 판단 갱신 없음 — 아래는 마지막 판단', ok: '연결됨'};
function show(state) {
  const bar = byId('link');
  bar.textContent = LINK[state.link] + (state.silent_sec === null ? '' :
    ` (마지막 수신 ${state.silent_sec}초 전)`) +
    (state.dropped || state.rejected ?
      ` · 로봇에서 버린 기록 ${state.dropped}, 거절 ${state.rejected}` : '');
  bar.className = 'bar ' + state.link;
  const e = state.latest;
  if (e) {
    for (const k of ['api', 'api_reason', 'local', 'local_reason', 'action', 'reason']) {
      put(k, e[k] || '-');
    }
    put('status', `임무 ${e.mission_id || '-'} · 단계 ${e.phase || '-'}` +
      ` · 대상 ${e.candidate_id || '-'}` +
      ` · CCTV ${onOff(e.cctv_ok)} · 로봇 인터넷 ${onOff(e.internet_ok)}` +
      ` · 대기점 ${e.at_base === true ? '예' : e.at_base === false ? '아니오' : '모름'}`);
    put('times', `판단 ${when(e.time)} · 수신 ${when(e.received)}`);
  }
  byId('history').replaceChildren(...state.history.slice(0, 100).map((h) => {
    const row = document.createElement('tr');
    for (const text of [when(h.time), when(h.received), h.mission_id, h.phase, h.api, h.local,
      h.action, h.reason, onOff(h.cctv_ok), onOff(h.internet_ok)]) {
      const cell = document.createElement('td');
      cell.textContent = text || '-';
      row.appendChild(cell);
    }
    return row;
  }));
}
async function poll() {
  try {
    const reply = await fetch('/api/state', {cache: 'no-store',
      signal: AbortSignal.timeout(3000)});
    if (!reply.ok) throw new Error(reply.status);
    show(await reply.json());
  } catch (error) {
    const bar = byId('link');
    bar.textContent = '이 화면이 기록 서버에 연결되지 않음 — 표시 값은 오래된 것';
    bar.className = 'bar lost';
  }
  setTimeout(poll, 1000);
}
poll();
"""

STYLE = """body{font-family:sans-serif;margin:16px}small{color:#666;font-weight:normal}
.bar{padding:8px;border-radius:4px;background:#eee}.ok{background:#d9f2d9}
.stale{background:#fff2c2}.lost,.never{background:#f8d0d0}
.cards{display:flex;flex-wrap:wrap;gap:12px}
section{border:1px solid #ccc;border-radius:6px;padding:0 12px;flex:1 1 220px}
.big{font-size:1.6em;margin:4px 0}table{border-collapse:collapse;width:100%;font-size:.9em}
td,th{border:1px solid #ddd;padding:3px 6px;text-align:left;overflow-wrap:anywhere}
"""


def make_server(host='127.0.0.1', port=DEFAULT_PORT, *, token='', view_token='', d_url='',
                allow_hosts=(), store=None):
    """
    서버를 만든다(serve_forever 는 부르는 쪽). 조건이 맞지 않으면 ValueError.

    token 은 로봇의 쓰기용(Bearer), view_token 은 브라우저의 읽기용(Basic, 사용자 이름은 아무거나).
    127.0.0.1 밖은 Tailscale 주소에만 열 수 있고 두 토큰이 모두 필요하다.
    """
    if not (is_loopback(host) or is_tailscale(host)):
        raise ValueError('127.0.0.1 또는 Tailscale 주소(100.64/10, fd7a:115c:a1e0::/48)에만 열 수 있음')
    if not is_loopback(host):
        if min(len(token), len(view_token)) < TOKEN_MIN or token == view_token:
            raise ValueError(f'Tailscale 로 열 때는 서로 다른 {TOKEN_MIN}자 이상의 쓰기·보기 토큰이 필요함')
    if d_url:
        parts = urlsplit(d_url)
        if (parts.scheme not in ('http', 'https') or not parts.hostname or parts.username
                or parts.password or not re.fullmatch(r'[\x21\x23-\x26\x28-\x3a\x3d\x3f-\x7e]+',
                                                      d_url)):
            raise ValueError('D 화면 주소는 http(s)://호스트[:포트][/경로] 형식이어야 함')
    store = store or FeedStore()
    names = {host, 'localhost', '127.0.0.1', '::1', *allow_hosts}
    dashboard = ''
    if d_url:
        dashboard = (f'<p><a href="{d_url.replace("&", "&amp;")}" target="_blank" '
                     'rel="noopener noreferrer">D 운영 대시보드 열기 (새 탭, 로봇 제어 가능)</a></p>')
    page = PAGE.replace('__DASHBOARD__', dashboard).encode()
    csp = ("default-src 'none'; script-src 'self'; style-src 'self'; connect-src 'self'; "
           "frame-src 'none'; frame-ancestors 'none'; "
           "base-uri 'none'; form-action 'none'")
    slots = threading.BoundedSemaphore(CONNECTIONS_MAX)

    class Handler(BaseHTTPRequestHandler):
        timeout = 5
        server_version, sys_version = 'decision-feed', ''

        def log_message(self, *args):       # 요청 줄·헤더를 로그에 남기지 않는다
            pass

        def _send(self, status, body=b'', ctype='text/plain; charset=utf-8', **headers):
            self.send_response(status)
            for key, value in (('Content-Type', ctype), ('Content-Length', str(len(body))),
                               ('Cache-Control', 'no-store'), ('Content-Security-Policy', csp),
                               ('X-Content-Type-Options', 'nosniff'),
                               ('Referrer-Policy', 'no-referrer'), *headers.items()):
                self.send_header(key, value)
            self.end_headers()
            if body:
                self.wfile.write(body)

        def _host_ok(self):
            # DNS 재바인딩 방지: 아는 이름으로 온 요청만 받는다
            value = self.headers.get('Host', '')
            return urlsplit('//' + value).hostname in names

        def _authorized(self):
            header = self.headers.get('Authorization', '')
            kind, _, value = header.partition(' ')
            if self.command == 'POST':
                expected, given = token, value if kind == 'Bearer' else ''
            else:
                expected, given = view_token, ''
                if kind == 'Basic':
                    try:
                        given = base64.b64decode(value, validate=True).decode().partition(':')[2]
                    except ValueError:
                        given = ''
            return not expected or hmac.compare_digest(given.encode(), expected.encode())

        def do_GET(self):
            if not self._host_ok():
                return self._send(403)
            if not self._authorized():
                return self._send(401, **{'WWW-Authenticate': 'Basic realm="C decision feed"'})
            path = self.path.partition('?')[0]
            if path == '/':
                return self._send(200, page, 'text/html; charset=utf-8')
            if path == '/app.js':
                return self._send(200, APP_JS.encode(), 'text/javascript; charset=utf-8')
            if path == '/style.css':
                return self._send(200, STYLE.encode(), 'text/css; charset=utf-8')
            if path == '/api/state':
                return self._send(200, json.dumps(store.state()).encode(), 'application/json')
            return self._send(404)

        def do_POST(self):
            if not self._host_ok():
                return self._send(403)
            if not self._authorized():
                return self._send(401)
            take = {'/api/events': store.event, '/api/heartbeat': store.heartbeat}.get(self.path)
            if take is None:
                return self._send(404)
            if self.headers.get_content_type() != 'application/json':
                return self._send(415)
            try:
                length = int(self.headers.get('Content-Length', ''))
            except ValueError:
                return self._send(400)
            if not 0 < length <= BODY_MAX:
                return self._send(413)
            try:
                data = json.loads(self.rfile.read(length))
                take(data, strict=True)
            except (ValueError, RecursionError):
                return self._send(400)
            except OSError:
                return self._send(503)
            return self._send(204)

    class Server(ThreadingHTTPServer):
        daemon_threads = True
        address_family = socket.AF_INET6 if ':' in host else socket.AF_INET

        def process_request(self, request, client_address):
            if not slots.acquire(blocking=False):
                return self.shutdown_request(request)
            super().process_request(request, client_address)

        def process_request_thread(self, request, client_address):
            try:
                super().process_request_thread(request, client_address)
            finally:
                slots.release()

    server = Server((host, port), Handler)
    server.store = store
    return server


def main(argv=None):
    parser = argparse.ArgumentParser(
        description='C 판단 기록 서버 (읽기 전용 화면). 토큰은 환경 변수 '
                    'C_DECISION_TOKEN(쓰기), C_DECISION_VIEW_TOKEN(보기)로만 받는다.')
    parser.add_argument('--host', default='127.0.0.1', help='127.0.0.1 또는 이 PC 의 Tailscale IP')
    parser.add_argument('--port', type=int, default=DEFAULT_PORT)
    parser.add_argument('--allow-host', action='append', default=[],
                        help='브라우저가 쓰는 다른 이름 (예: MagicDNS 이름)')
    parser.add_argument('--d-url', default='', help='새 탭에서 열 D 운영 화면 주소 (기본: 링크 없음)')
    parser.add_argument('--log-env', choices=('real', 'gazebo'), default='real',
                        help='판단 기록을 분리할 환경 (기본 real)')
    parser.add_argument('--no-project-log', action='store_true', help='메모리에만 보관')
    args = parser.parse_args(argv)
    try:
        server = make_server(args.host, args.port, token=os.environ.get('C_DECISION_TOKEN', ''),
                             view_token=os.environ.get('C_DECISION_VIEW_TOKEN', ''),
                             d_url=args.d_url, allow_hosts=args.allow_host)
    except (ValueError, OSError) as error:
        parser.exit(2, f'시작할 수 없음: {error}\n')
    run = None
    if not args.no_project_log:
        from robot_mission import project_logs
        try:
            run = project_logs.new_run(args.log_env)
            server.store.remember(journaled(run.parents[1]))
            server.store.journal = lambda row: project_logs.append_decision(run, row)
            print(f'C logs: {run}', flush=True)
        except (ValueError, OSError):
            server.server_close()
            parser.exit(2, '프로젝트 기록을 열 수 없습니다. 저장소에서 실행하거나 '
                        '메모리 전용 실행 시 --no-project-log를 사용하세요.\n')
    shown = f'[{args.host}]' if ':' in args.host else args.host
    print(f'판단 기록 화면: http://{shown}:{server.server_address[1]}/  (Ctrl+C 로 종료)',
          flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        if run is not None:
            try:
                project_logs.finish(run)
            except OSError:
                log.warning('판단 기록 종료 표시 실패')


if __name__ == '__main__':
    main()
