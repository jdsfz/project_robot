"""
관제 HTTP 처리 시험: 요청 헤더·본문 판정과 응답 코드 (ROS 불필요).

기대 상태 코드의 출처: r1 수정 지시(_workspace/01_reviewer_report_console_skeleton_r1.md
결함 3·4·7, R15)와 패키지 README 「HTTP API」 응답 코드 표.
"""
from http.client import HTTPConnection
from http.server import ThreadingHTTPServer
import json
from pathlib import Path
import re
import socket
import threading

import pytest

from robot_console.console_state import check_request_target, RequestTracker
from robot_console.mission_protocol import check_args, request_message
from robot_console.web_api import (
    check_request_headers, HttpError, make_handler, PAGE_CONFIG_MARK, parse_request_body,
    render_page)

MAX = 4096
JSON_CT = 'application/json'


class FakeLogger:
    """오류 기록을 모은다."""

    def __init__(self):
        self.errors = []

    def error(self, text):
        """오류 한 줄을 기록한다."""
        self.errors.append(text)


class FakeNode:
    """make_handler가 쓰는 노드 속성만 흉내 낸다."""

    def __init__(self):
        self.page = b'<html></html>'
        self.max_body_bytes = MAX
        self.body_read_timeout = 0.5
        self.submitted = []
        self.hold_ids = []
        self.messages = []   # 실제 함수로 만든 C 전문 (args가 전문까지 가는지 확인용)
        self.tracker = RequestTracker(5.0, 30.0)
        self.logger = FakeLogger()
        self.fail_state = False

    def get_logger(self):
        """가짜 로거를 돌려준다."""
        return self.logger

    def state(self):
        """상태 조회. fail_state면 예상 밖 예외를 낸다."""
        if self.fail_state:
            raise RuntimeError('일부러 낸 오류')
        return {'ok': True}

    def camera_jpeg(self, robot_id):
        """r1은 영상 없음, 그 밖의 로봇은 모르는 로봇(KeyError)."""
        if robot_id != 'r1':
            raise KeyError(robot_id)
        return None

    def submit(self, kind, mission_id, operator, robot_id=None, hold_id=None, args=None):
        """실제 노드와 같은 판정 함수(대상 로봇·args)로 확인하고 요청과 C 전문을 기록한다."""
        self.hold_ids.append(hold_id)
        if kind not in ('approve', 'cancel', 'auto_on', 'close_on_site', 'recover'):
            raise ValueError(f'알 수 없는 요청 종류: {kind}')
        robot_id = check_request_target(kind, robot_id, ['r1', 'r2'])
        args = check_args(kind, args)
        self.submitted.append((kind, mission_id, operator, robot_id))
        req = self.tracker.new(kind, mission_id, operator, 0.0, 0.0, robot_id, hold_id, args)
        self.messages.append(request_message(req))
        return {'request_id': 'R1', 'kind': kind, 'robot_id': robot_id}


@pytest.fixture
def server():
    """가짜 노드로 임시 포트에 HTTP 서버를 띄운다."""
    node = FakeNode()
    srv = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(node))
    srv.daemon_threads = True
    thread = threading.Thread(target=srv.serve_forever, daemon=True)
    thread.start()
    yield node, srv.server_address[1]
    srv.shutdown()
    srv.server_close()


def post(port, body, headers):
    """원하는 헤더를 그대로 붙여 POST하고 (상태, JSON 본문)을 돌려준다."""
    conn = HTTPConnection('127.0.0.1', port, timeout=3)
    try:
        conn.putrequest('POST', '/api/request', skip_accept_encoding=True)
        for k, v in headers.items():
            conn.putheader(k, v)
        conn.endheaders(body)
        resp = conn.getresponse()
        return resp.status, json.loads(resp.read() or b'null')
    finally:
        conn.close()


def json_headers(body):
    """정상 헤더(application/json, 정확한 길이)를 만든다."""
    return {'Content-Type': JSON_CT, 'Content-Length': str(len(body))}


# --- 헤더 판정 (결함 4·7) ---

@pytest.mark.parametrize('ctype', [
    'application/json', 'application/json; charset=utf-8', 'Application/JSON'])
def test_json_content_type_is_accepted(ctype):
    """application/json(매개변수·대소문자 무관)은 받아들인다."""
    assert check_request_headers(ctype, '10', MAX) == 10


@pytest.mark.parametrize('ctype', [
    None, '', 'text/plain', 'application/x-www-form-urlencoded', 'multipart/form-data',
    'application/jsonp'])
def test_non_json_content_type_is_415(ctype):
    """교차 출처 단순 요청 형식을 포함해 JSON이 아니면 415 (결함 7)."""
    with pytest.raises(HttpError) as e:
        check_request_headers(ctype, '10', MAX)
    assert e.value.code == 415


def test_missing_content_length_is_411():
    """Content-Length가 없으면 411 (결함 4)."""
    with pytest.raises(HttpError) as e:
        check_request_headers(JSON_CT, None, MAX)
    assert e.value.code == 411


@pytest.mark.parametrize('length', ['-1', 'abc', '', '1.5', '+5', '1_0', '0x10', '٣'])
def test_bad_content_length_is_400(length):
    """음수·숫자 아님·int()가 관대하게 받는 형식은 400 (결함 4)."""
    with pytest.raises(HttpError) as e:
        check_request_headers(JSON_CT, length, MAX)
    assert e.value.code == 400


def test_content_length_over_limit_is_413():
    """상한을 넘으면 413, 상한과 같으면 받는다 (결함 4)."""
    assert check_request_headers(JSON_CT, str(MAX), MAX) == MAX
    with pytest.raises(HttpError) as e:
        check_request_headers(JSON_CT, str(MAX + 1), MAX)
    assert e.value.code == 413


# --- 본문 판정 (결함 3) ---

@pytest.mark.parametrize('raw', [b'[1]', b'"x"', b'3', b'null', b'true'])
def test_non_object_json_is_400(raw):
    """JSON이지만 객체가 아니면 400."""
    with pytest.raises(HttpError) as e:
        parse_request_body(raw)
    assert e.value.code == 400


@pytest.mark.parametrize('raw', [b'', b'{', b'{"kind":', b'\xff\xfe', b'{"kind": "\xff"}'])
def test_broken_json_or_utf8_is_400(raw):
    """빈 본문·깨진 JSON·깨진 UTF-8은 400."""
    with pytest.raises(HttpError) as e:
        parse_request_body(raw)
    assert e.value.code == 400


def test_object_body_is_returned():
    """JSON 객체는 그대로 돌려준다."""
    assert parse_request_body('{"kind": "취소"}'.encode()) == {'kind': '취소'}


# --- 화면 설정 주입 (결함 2: 제한 시간을 화면에 박지 않음) ---

def test_render_page_injects_config_and_escapes_lt():
    """자리표시자를 설정 JSON으로 바꾸고 '<'를 이스케이프한다."""
    html = f'<script type="application/json">{PAGE_CONFIG_MARK}</script>'
    out = render_page(html, {'fetch_timeout_ms': 2000, 'x': '</script>'}).decode()
    assert PAGE_CONFIG_MARK not in out
    payload = out.split('>', 1)[1].rsplit('</script>', 1)[0]
    assert '</' not in payload
    assert json.loads(payload) == {'fetch_timeout_ms': 2000, 'x': '</script>'}


def test_render_page_requires_mark():
    """자리표시자가 없으면 조용히 넘어가지 않고 실패한다."""
    with pytest.raises(ValueError):
        render_page('<html></html>', {})


def test_shipped_page_has_config_mark_and_no_set_interval():
    """설치되는 index.html이 설정 자리표시자를 갖고, 겹치는 setInterval 조회를 쓰지 않는다."""
    html = (Path(__file__).resolve().parents[1] / 'web' / 'index.html').read_text('utf-8')
    assert PAGE_CONFIG_MARK in html
    assert 'setInterval' not in html
    assert 'AbortController' in html


# --- 핸들러 통합: 임시 포트 (결함 3·4·7) ---

def test_valid_request_is_200(server):
    """정상 요청은 200이고 노드에 전달된다."""
    node, port = server
    body = b'{"kind": "cancel", "robot_id": "r1", "mission_id": "M1", "operator": "D"}'
    status, data = post(port, body, json_headers(body))
    assert status == 200 and data['kind'] == 'cancel' and data['robot_id'] == 'r1'
    assert node.submitted == [('cancel', 'M1', 'D', 'r1')]


@pytest.mark.parametrize('body', [b'[1]', b'"x"', b'3', b'{', b'\xff\xfe'])
def test_handler_non_object_body_is_400_with_reason(server, body):
    """객체가 아닌 본문은 연결을 끊지 않고 400과 사유를 돌려준다 (결함 3)."""
    node, port = server
    status, data = post(port, body, json_headers(body))
    assert status == 400 and data['error']
    assert node.submitted == []
    assert node.logger.errors == []


def test_handler_unknown_kind_is_400(server):
    """잘못된 요청 종류는 400 (README HTTP API)."""
    node, port = server
    body = b'{"kind": "fly"}'
    status, data = post(port, body, json_headers(body))
    assert status == 400 and 'fly' in data['error']


def test_handler_text_plain_is_415(server):
    """text/plain 본문은 415로 거부하고 요청을 만들지 않는다 (결함 7)."""
    node, port = server
    body = b'{"kind": "approve"}'
    status, _ = post(port, body, {'Content-Type': 'text/plain',
                                  'Content-Length': str(len(body))})
    assert status == 415 and node.submitted == []


@pytest.mark.parametrize('length,code', [('-1', 400), ('abc', 400), (str(MAX + 1), 413)])
def test_handler_bad_length_answers_without_reading(server, length, code):
    """잘못된 길이는 본문을 기다리지 않고 바로 응답한다 (결함 4, 이전에는 -1에서 멈춤)."""
    node, port = server
    status, _ = post(port, b'{"kind": "cancel"}', {'Content-Type': JSON_CT,
                                                   'Content-Length': length})
    assert status == code and node.submitted == []


def test_handler_missing_length_is_411(server):
    """Content-Length가 없으면 411 (결함 4)."""
    node, port = server
    status, _ = post(port, b'', {'Content-Type': JSON_CT})
    assert status == 411


def test_handler_short_body_times_out_with_408(server):
    """선언 길이보다 본문이 적게 오면 읽기 제한 시간 뒤 408로 끝난다 (결함 4)."""
    node, port = server
    with socket.create_connection(('127.0.0.1', port), timeout=3) as s:
        s.sendall(b'POST /api/request HTTP/1.1\r\nHost: x\r\n'
                  b'Content-Type: application/json\r\nContent-Length: 100\r\n\r\n{"kind"')
        head = s.recv(4096).decode('latin-1')
    assert head.startswith('HTTP/1.0 408')
    assert node.submitted == []


def test_handler_unexpected_error_is_logged_and_500(server):
    """핸들러 안의 예상 밖 예외는 기록하고 500으로 응답한다 (conventions §10)."""
    node, port = server
    node.fail_state = True
    conn = HTTPConnection('127.0.0.1', port, timeout=3)
    try:
        conn.request('GET', '/api/state')
        resp = conn.getresponse()
        assert resp.status == 500
        assert json.loads(resp.read())['error']
    finally:
        conn.close()
    assert len(node.logger.errors) == 1 and 'RuntimeError' in node.logger.errors[0]


# --- F4: robot_id 판정과 로봇별 카메라 (brief 04) ---

@pytest.mark.parametrize('body', [
    b'{"kind": "cancel"}', b'{"kind": "cancel", "robot_id": "r9"}',
    b'{"kind": "cancel", "robot_id": 1}', b'{"kind": "auto_on", "robot_id": "r1"}'])
def test_handler_bad_robot_id_is_400(server, body):
    """robot_id가 없거나 목록 밖이거나, 전체 요청에 robot_id가 있으면 400과 사유 (F4)."""
    node, port = server
    status, data = post(port, body, json_headers(body))
    assert status == 400 and 'robot_id' in data['error']
    assert node.submitted == []


def test_handler_fleet_request_without_robot_is_200(server):
    """자동 켜기는 robot_id 없이 받는다 (brief 04 충돌·모호점)."""
    node, port = server
    body = b'{"kind": "auto_on"}'
    status, data = post(port, body, json_headers(body))
    assert status == 200 and data['robot_id'] is None


@pytest.mark.parametrize('query,error', [('?robot=r1', '영상 없음'), ('?robot=r9', '알 수 없는 로봇'),
                                         ('', '알 수 없는 로봇')])
def test_handler_camera_per_robot(server, query, error):
    """카메라는 robot 쿼리로 로봇을 고르고, 없거나 모르는 로봇이면 404와 사유 (F13)."""
    node, port = server
    conn = HTTPConnection('127.0.0.1', port, timeout=3)
    try:
        conn.request('GET', '/api/camera.jpg' + query)
        resp = conn.getresponse()
        assert resp.status == 404 and error in json.loads(resp.read())['error']
    finally:
        conn.close()


def test_shipped_page_has_no_external_resources_and_required_notes():
    """배포 페이지에 외부 글꼴·CDN이 없고, 취소·확인 안 됨 문구가 있다 (F14·F15·F17)."""
    html = (Path(__file__).resolve().parents[1] / 'web' / 'index.html').read_text('utf-8')
    assert re.search(r'(src|href)\s*=\s*["\']?(https?:)?//', html) is None
    assert '@import' not in html and 'url(http' not in html
    assert '취소는 비상 정지가 아닙니다' in html
    assert '확인 안 됨 · 완료 아님' in html
    # 선택 로봇이 바뀌면 확인 창을 닫는다 (F14, M4)
    assert re.search(r'function selectRobot[\s\S]*?closeDialog\(\)', html)


# ---- 작업 10 R3: 현장 종료 확인값 ----

@pytest.mark.parametrize('args', [
    None,                               # args 없음
    {},                                 # 확인값 없음
    {'on_site_confirmed': 'true'},      # 문자열은 bool 아님
    {'on_site_confirmed': 1},           # 1은 bool 아님
    {'on_site_confirmed': None},
])
def test_close_on_site_without_bool_confirm_is_400(server, args):
    """현장 종료에 on_site_confirmed(bool)가 없으면 C에 보내지 않고 400 (작업 10 R3)."""
    node, port = server
    req = {'kind': 'close_on_site', 'robot_id': 'r1', 'mission_id': 'M1'}
    if args is not None:
        req['args'] = args
    body = json.dumps(req).encode()
    status, data = post(port, body, json_headers(body))
    assert status == 400 and 'on_site_confirmed' in data['error']
    assert node.messages == []


def test_close_on_site_confirmed_true_reaches_message(server):
    """확인값 true면 200이고 C 전문 args에 on_site_confirmed: true와 사유가 그대로 실린다."""
    node, port = server
    body = json.dumps({'kind': 'close_on_site', 'robot_id': 'r1', 'mission_id': 'M1',
                       'args': {'on_site_confirmed': True, 'reason': '현장 확인'}}).encode()
    status, _ = post(port, body, json_headers(body))
    assert status == 200
    msg = node.messages[-1]
    assert msg['kind'] == 'close_on_site' and msg['mission_id'] == 'M1'
    assert msg['args'] == {'on_site_confirmed': True, 'reason': '현장 확인'}


def test_close_on_site_confirmed_false_is_sent(server):
    """false는 운영자가 확인하지 않았다는 값으로 그대로 보낸다(판단은 C, C-D1.6 4절)."""
    node, port = server
    body = json.dumps({'kind': 'close_on_site', 'robot_id': 'r1', 'mission_id': 'M1',
                       'args': {'on_site_confirmed': False}}).encode()
    status, _ = post(port, body, json_headers(body))
    assert status == 200 and node.messages[-1]['args'] == {'on_site_confirmed': False}


@pytest.mark.parametrize('args', [{'on_site_confirmed': True}, {'force': 1}, ['reason']])
def test_recover_rejects_unknown_args(server, args):
    """recover는 reason만 받는다. 모르는 인자·객체 아닌 args는 400 (C d_link ARGS와 같음)."""
    node, port = server
    body = json.dumps({'kind': 'recover', 'robot_id': 'r1', 'args': args}).encode()
    status, _ = post(port, body, json_headers(body))
    assert status == 400 and node.messages == []
