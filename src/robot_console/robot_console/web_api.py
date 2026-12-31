"""
관제 화면 HTTP 처리 (ROS 불필요).

요청 본문 판정(parse_request_body)과 핸들러(make_handler)를 노드에서 떼어 두어
ROS 없이 가짜 node 객체로 시험할 수 있게 한다. 핸들러가 쓰는 node 속성:
  page, state(), camera_jpeg(robot_id)(모르는 로봇이면 KeyError),
  submit(kind, mission_id, operator, robot_id), set_estop(on, operator, t_recv, robot),
  map_png(seq)(번호, PNG 또는 None, 지도가 없으면 None),
  camera_wait(robot_id, after)(번호, JPEG 또는 None)·없으면 None·모르는 로봇이면 KeyError,
  cctv_jpeg()·cctv_wait(after)(CCTV판, 꺼져 있으면 KeyError),
  history_missions(query, limit, since_ms, until_ms)·history_mission(mid)(임무 이력 dict, 작업 18)·
  history_stats()(작업 20), track_query(**인자)(위치 기록 dict, 범위가 너무 넓으면 ValueError, 작업 49),
  track_index(**인자)(로봇별 임무 기록 목록 dict, 작업 49 R13),
  robot_figure(로봇 모형 그림 PNG 바이트 또는 None. 속성이 없어도 None으로 본다, 작업 55),
  max_body_bytes, body_read_timeout, get_logger()

POST /api/request 응답 코드 (패키지 README HTTP API 표와 같다)
  200 요청 생성
  POST /api/estop {"on": bool, "operator", "robot"}: 200 즉시 A에 냄, on이 bool이 아니면 400 (작업 12).
    robot이 없거나 null이면 전부, 설정된 로봇 ID면 그 로봇만, 그 밖의 값은 400 (작업 31)
  400 본문이 JSON 객체가 아님, 깨진 JSON·UTF-8, 길이 값이 숫자가 아님, 잘못된 요청 종류,
      robot_id 없음·목록 밖 (자동 켜기·끄기는 robot_id를 받지 않음),
      종류별 args 위반 (모르는 인자, 현장 종료의 on_site_confirmed가 true/false가 아님)
  408 선언한 길이만큼 본문이 오지 않음 (읽기 제한 시간 초과)
  411 Content-Length 없음
  413 Content-Length가 상한(max_body_bytes) 초과
  415 Content-Type이 application/json이 아님 (교차 출처 단순 요청 차단)
  500 예상 밖 예외 (로그에 기록)
"""
from http.server import BaseHTTPRequestHandler
import json
import re
import time
from urllib.parse import parse_qs

from robot_console.camera_frames import parse_after
from robot_console.mission_history import check_mid, check_range, parse_limit, parse_ms
from robot_console.track_record import parse_index_query, parse_query

JSON_TYPE = 'application/json'
_DIGITS = re.compile(r'[0-9]+')
PAGE_CONFIG_MARK = '__CONSOLE_UI_CONFIG__'


def render_page(html, ui_config):
    """화면 HTML의 설정 자리표시자를 서버 설정 JSON으로 바꾼다 (화면에 기한을 박지 않는다)."""
    if PAGE_CONFIG_MARK not in html:
        raise ValueError(f'index.html에 {PAGE_CONFIG_MARK} 자리표시자가 없습니다')
    # <script> 안에 들어가므로 '<'를 이스케이프해 태그가 닫히지 않게 한다.
    config = json.dumps(ui_config).replace('<', '\\u003c')
    return html.replace(PAGE_CONFIG_MARK, config).encode('utf-8')


class HttpError(Exception):
    """상태 코드와 사유를 담은 요청 거부."""

    def __init__(self, code, reason):
        super().__init__(reason)
        self.code = code
        self.reason = reason


def check_request_headers(content_type, content_length, max_bytes):
    """
    본문을 읽기 전에 헤더를 판정해 읽을 바이트 수를 돌려준다.

    content_type, content_length는 헤더 문자열(없으면 None)이다.
    거부할 때는 HttpError를 던지며, 이때 본문은 읽지 않는다.
    """
    media = (content_type or '').split(';', 1)[0].strip().lower()
    if media != JSON_TYPE:
        raise HttpError(415, f'Content-Type은 {JSON_TYPE}이어야 합니다 (받음: {content_type!r})')
    if content_length is None:
        raise HttpError(411, 'Content-Length가 없습니다')
    text = content_length.strip()
    # int()는 '-1', '+5', ' 5', '1_0'도 받아들이므로 숫자만으로 된 값만 허용한다.
    if not _DIGITS.fullmatch(text):
        raise HttpError(400, f'Content-Length가 0 이상의 정수가 아닙니다: {content_length!r}')
    length = int(text)
    if length > max_bytes:
        raise HttpError(413, f'본문이 너무 깁니다 ({length} > {max_bytes} 바이트)')
    return length


def parse_request_body(raw):
    """본문 바이트를 JSON 객체(dict)로 읽는다. 아니면 HttpError(400)."""
    try:
        body = json.loads(raw.decode('utf-8'))
    except UnicodeDecodeError as e:
        raise HttpError(400, f'본문이 UTF-8이 아닙니다: {e}') from e
    except json.JSONDecodeError as e:
        raise HttpError(400, f'본문이 JSON이 아닙니다: {e}') from e
    if not isinstance(body, dict):
        raise HttpError(400, f'본문은 JSON 객체여야 합니다 (받음: {type(body).__name__})')
    return body


def make_handler(node):
    """node를 감싼 HTTP 요청 처리 클래스를 만든다."""

    class Handler(BaseHTTPRequestHandler):

        # 선언한 길이보다 본문이 짧을 때 스레드가 무한히 묶이지 않게 한다.
        timeout = node.body_read_timeout

        def _send(self, code, body, ctype='application/json; charset=utf-8', extra=None,
                  cache='no-store'):
            if isinstance(body, (dict, list)):
                body = json.dumps(body, ensure_ascii=False).encode()
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', cache)
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            if self.close_connection:
                self.send_header('Connection', 'close')
            self.end_headers()
            self.wfile.write(body)

        def _fail(self, code, reason):
            # 읽지 않은 본문이 남아 있을 수 있으므로 연결을 닫는다.
            self.close_connection = True
            self._send(code, {'error': reason})

        def _guarded(self, handler):
            try:
                handler()
            except (BrokenPipeError, ConnectionResetError):
                pass   # 클라이언트가 먼저 끊었다. 보낼 곳이 없으므로 무시한다.
            except Exception as e:   # HTTP 핸들러 최상단 (conventions §10)
                node.get_logger().error(f'HTTP {self.command} {self.path} 처리 실패: {e!r}')
                try:
                    self._fail(500, '관제 서버 내부 오류')
                except OSError:
                    pass   # 응답 도중 연결이 끊겼다. 이미 기록했다.

        def do_GET(self):
            self._guarded(self._get)

        def do_POST(self):
            self._guarded(self._post)

        def _get(self):
            path, _, query = self.path.partition('?')
            if path in ('/', '/index.html'):
                self._send(200, node.page, 'text/html; charset=utf-8')
            elif path == '/robot_figure.png':
                # 작업 55: 미리 뽑아 둔 로봇 모형 그림. 주소에 내용 지문(v=)이 붙으므로 오래 보관해도 된다
                figure = getattr(node, 'robot_figure', None)
                if figure is None:
                    self._send(404, {'error': '로봇 모형 그림 없음'})
                else:
                    self._send(200, figure, 'image/png', cache='max-age=86400, immutable')
            elif path == '/api/state':
                self._send(200, node.state())
            elif path == '/api/map.png':
                self._map_png(query)
            elif path == '/api/history/stats':
                self._send(200, node.history_stats())
            elif path in ('/api/history/missions', '/api/history/mission'):
                self._history(path, query)
            elif path == '/api/track':
                self._track(query)
            elif path == '/api/track/index':
                self._track_index(query)
            elif path == '/api/cctv.jpg':
                self._cctv(query)
            elif path == '/api/camera.jpg':
                params = parse_qs(query, keep_blank_values=True)
                robot = params.get('robot', [''])[0]
                if 'after' in params:
                    self._camera_after(robot, params['after'][0])
                    return
                try:
                    jpg = node.camera_jpeg(robot)
                except KeyError:
                    self._send(404, {'error': f'알 수 없는 로봇: {robot!r}'})
                    return
                if jpg is None:
                    self._send(404, {'error': '영상 없음'})
                else:
                    self._send(200, jpg, 'image/jpeg')
            else:
                self._send(404, {'error': 'not found'})

        def _track(self, query):
            """
            로봇 위치 기록 조회 (작업 49 R7).

            GET /api/track?robot=&since_ms=&until_ms=&mission=&source=&max_points=

            인자가 잘못됐거나 범위가 너무 넓으면 400과 사유. 모르는 로봇·기록 없음은 200과 빈 구간 목록이다.
            robot 없이 mission만 주면 그 임무 ID가 적힌 모든 로봇의 결과를 robots 목록으로 묶어 준다 (R13 e).
            """
            try:
                result = node.track_query(**parse_query(parse_qs(query, keep_blank_values=True)))
            except ValueError as e:
                self._send(400, {'error': str(e)})
                return
            self._send(200, result)

        def _track_index(self, query):
            """
            로봇별로 기록이 있는 임무 목록 (작업 49 R13 d).

            GET /api/track/index?robot=&since_ms=&until_ms= (모두 선택). 인자가 잘못됐으면 400과 사유.
            """
            try:
                args = parse_index_query(parse_qs(query, keep_blank_values=True))
            except ValueError as e:
                self._send(400, {'error': str(e)})
                return
            self._send(200, node.track_index(**args))

        def _history(self, path, query):
            """
            임무 이력 조회 (작업 18 H4, 작업 21).

            GET /api/history/missions?q=&limit=&since_ms=&until_ms= 와
            GET /api/history/mission?mid=.

            DB가 없거나 꺼졌거나 잠겨 있으면 200 + status(ok가 아님)·message: 화면이 그 문구를 그대로 보인다
            (장애가 아니라 읽는 쪽 상태이므로 503으로 하지 않는다). limit·mid가 잘못되면 400,
            DB는 읽혔는데 그 임무가 없으면 404. 상태 폴링(/api/state)에는 싣지 않는다.
            """
            params = parse_qs(query, keep_blank_values=True)
            try:
                if path.endswith('/missions'):
                    limit = parse_limit(params.get('limit', [''])[0])
                    since = parse_ms(params.get('since_ms', [''])[0], 'since_ms')
                    until = parse_ms(params.get('until_ms', [''])[0], 'until_ms')
                    check_range(since, until)
                    self._send(200, node.history_missions(params.get('q', [''])[0], limit,
                                                          since, until))
                    return
                mid = check_mid(params.get('mid', [''])[0])
            except ValueError as e:
                self._send(400, {'error': str(e)})
                return
            result = node.history_mission(mid)
            if result.get('not_found'):
                self._send(404, {'error': f'그 임무가 없습니다: {mid!r}', **result})
            else:
                self._send(200, result)

        def _map_png(self, query):
            """
            GET /api/map.png?seq=N (작업 17 M3). 지도 그림.

            지도가 없거나 그릴 수 없으면 404. seq가 지금 번호와 다르면 404 + X-Map-Seq(지금 번호).
            seq가 숫자가 아니면 400. 같은 번호의 그림은 바뀌지 않으므로 오래 캐시해도 된다.
            """
            seq = None
            params = parse_qs(query, keep_blank_values=True)
            if 'seq' in params:
                try:
                    seq = parse_after(params['seq'][0])
                except ValueError as e:
                    self._send(400, {'error': str(e).replace('after', 'seq')})
                    return
            result = node.map_png(seq)
            if result is None:
                self._send(404, {'error': '지도 수신 전이거나 그릴 수 없음'})
            elif result[1] is None:
                self._send(404, {'error': '지도가 바뀜: 상태를 다시 읽으세요'},
                           extra={'X-Map-Seq': str(result[0])})
            else:
                self._send(200, result[1], 'image/png', extra={'X-Map-Seq': str(result[0])},
                           cache='public, max-age=31536000, immutable')

        def _cctv(self, query):
            """
            GET /api/cctv.jpg[?after=N] (작업 19 V3). 카메라 /api/camera.jpg와 같은 규칙·응답 코드.

            robot 인자는 없다 (공통 입력). cctv_topic이 빈 값(꺼짐)이면 404. after는 먼저 검사해 400,
            새 프레임이 있으면 200 JPEG + X-Frame-Seq, 기한 안에 없으면 204, 변환 실패는 404 + X-Frame-Seq.
            after 없이 부르면 마지막 프레임을 바로(없으면 404).
            """
            params = parse_qs(query, keep_blank_values=True)
            if 'after' in params:
                self._camera_after('', params['after'][0], lambda _r, a: node.cctv_wait(a),
                                   'CCTV 꺼짐 (cctv_topic 설정 없음)')
                return
            try:
                jpg = node.cctv_jpeg()
            except KeyError:
                self._send(404, {'error': 'CCTV 꺼짐 (cctv_topic 설정 없음)'})
                return
            if jpg is None:
                self._send(404, {'error': '영상 없음'})
            else:
                self._send(200, jpg, 'image/jpeg')

        def _camera_after(self, robot, after_text, wait=None, unknown=None):
            """
            GET /api/camera.jpg?robot=&after=N (작업 15 R3, C-D2 표 3·4).

            after는 먼저 검사해 400. 새 프레임이 있으면 200 JPEG + X-Frame-Seq, 기한 안에 없으면 204,
            모르는 로봇은 404(헤더 없음), JPEG 변환 실패는 404 + X-Frame-Seq.
            """
            try:
                after = parse_after(after_text)
            except ValueError as e:
                self._send(400, {'error': str(e)})
                return
            try:
                result = (wait or node.camera_wait)(robot, after)
            except KeyError:
                self._send(404, {'error': unknown or f'알 수 없는 로봇: {robot!r}'})
                return
            if result is None:
                self.send_response(204)
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                return
            seq, jpg = result
            if jpg is None:
                self._send(404, {'error': '영상 변환 실패'}, extra={'X-Frame-Seq': str(seq)})
            else:
                self._send(200, jpg, 'image/jpeg', extra={'X-Frame-Seq': str(seq)})

        def _post(self):
            t_recv = time.monotonic()   # 비상 정지 지연 측정의 시작 (작업 12 R11)
            if self.path not in ('/api/request', '/api/estop'):
                self._fail(404, 'not found')
                return
            try:
                length = check_request_headers(self.headers.get('Content-Type'),
                                               self.headers.get('Content-Length'),
                                               node.max_body_bytes)
                try:
                    raw = self.rfile.read(length)
                except TimeoutError as e:
                    raise HttpError(408, '본문을 제한 시간 안에 다 받지 못했습니다') from e
                if len(raw) != length:
                    raise HttpError(400, f'본문이 선언한 길이보다 짧습니다 ({len(raw)} < {length})')
                body = parse_request_body(raw)
                if self.path == '/api/estop':
                    # on은 bool만 받는다. 해제 확인은 화면 쪽 확인 창이 맡는다 (R9)
                    if not isinstance(body.get('on'), bool):
                        raise HttpError(400, f'on은 true 또는 false여야 합니다: {body.get("on")!r}')
                    # robot이 없거나 null이면 전부. 모르는 ID·문자열 아닌 값은 노드가 ValueError로
                    # 거부한다 (아무것도 내지 않음, 작업 31 R1)
                    self._send(200, node.set_estop(body['on'], body.get('operator'), t_recv,
                                                   robot=body.get('robot')))
                    return
                req = node.submit(body.get('kind', ''), body.get('mission_id', ''),
                                  body.get('operator', ''), body.get('robot_id'),
                                  body.get('hold_id'), body.get('args'))
            except HttpError as e:
                self._fail(e.code, e.reason)
                return
            except (ValueError, TypeError) as e:
                self._fail(400, str(e))
                return
            self._send(200, req)

        def log_message(self, fmt, *args):
            pass   # 주기 조회 로그로 터미널을 채우지 않는다

    return Handler
