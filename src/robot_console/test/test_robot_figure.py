"""
작업 55 로봇 모형 그림 시험: 낡음 검사(지문), 그림 싣기(서버 경로·화면 설정), 화면 함수(상태 표시).

기대값은 작업 55 지시의 R1~R7에서 가져온다. 화면 함수는 index.html에서 꺼내 node로 돌린다
(test_estop_per_robot과 같은 방식). 주행 담당의 형상 파일(simulation/)은 읽기만 한다.
"""
import ast
from http.client import HTTPConnection
from http.server import ThreadingHTTPServer
import json
import pathlib
import shutil
import subprocess
import threading

import pytest
from raspbot_bringup import safety_monitor

from robot_console import robot_figure
from robot_console.robot_status import STOP_CODE_ESTOP
from robot_console.web_api import make_handler

PKG = pathlib.Path(__file__).resolve().parents[1]
WEB = PKG / 'web'
HTML = WEB / 'index.html'
MODEL = robot_figure.model_dir_of(PKG.parents[1])
NO_MODEL = ('로봇 형상 파일이 없어 그림 낡음 검사를 하지 못했습니다 '
            f'(찾은 자리: {MODEL}). 저장소 전체를 받은 곳에서 다시 돌리세요')
needs_model = pytest.mark.skipif(not (MODEL / 'model.sdf').is_file(), reason=NO_MODEL)
needs_node = pytest.mark.skipif(shutil.which('node') is None, reason='node 없음')


def _record():
    return json.loads((WEB / robot_figure.RECORD_NAME).read_text(encoding='utf-8'))


def _copy_model(tmp_path):
    """형상 폴더에서 지문에 쓰는 파일만 임시 폴더로 복사한다 (원본은 건드리지 않는다)."""
    out = tmp_path / 'raspbot'
    (out / 'meshes').mkdir(parents=True)
    shutil.copy(MODEL / 'model.sdf', out / 'model.sdf')
    for name in robot_figure.MESHES:
        shutil.copy(MODEL / 'meshes' / f'{name}.glb', out / 'meshes' / f'{name}.glb')
    return out


# --- R3 낡음 검사 ------------------------------------------------------------

@needs_model
def test_figure_matches_current_model_files():
    """R3: 실어 둔 그림의 기록이 지금 형상 파일 5개·바퀴 자리와 맞는다. 다르면 다시 뽑는 명령을 보인다."""
    reasons = robot_figure.stale_reasons(_record(), MODEL, WEB / robot_figure.FIGURE_NAME)
    assert reasons == [], '로봇 모형 그림이 낡았습니다.\n' + '\n'.join(reasons)


@needs_model
@pytest.mark.parametrize('name', robot_figure.MESHES)
def test_one_changed_byte_in_a_mesh_is_reported(tmp_path, name):
    """R3: 형상 파일 사본의 한 바이트만 달라도 그 파일 이름과 다시 뽑는 명령이 나온다."""
    model = _copy_model(tmp_path)
    assert robot_figure.stale_reasons(_record(), model) == []      # 사본은 원본과 같다
    path = model / 'meshes' / f'{name}.glb'
    data = bytearray(path.read_bytes())
    data[len(data) // 2] ^= 0x01
    path.write_bytes(bytes(data))
    reasons = robot_figure.stale_reasons(_record(), model)
    assert reasons[0] == f'형상 파일이 그림을 뽑을 때와 다릅니다: meshes/{name}.glb'
    assert reasons[-1] == f'그림을 다시 뽑으세요: {robot_figure.REGENERATE}'
    assert len(reasons) == 2                                       # 다른 파일은 걸리지 않는다


@needs_model
def test_moved_wheel_is_reported(tmp_path):
    """R3: 바퀴 link의 자리가 바뀌면 그 바퀴 이름과 다시 뽑는 명령이 나온다."""
    model = _copy_model(tmp_path)
    sdf = (model / 'model.sdf').read_text(encoding='utf-8')
    old = robot_figure.wheel_poses(sdf)['rear_left_wheel']['link']
    head, sep, tail = sdf.partition('<link name="rear_left_wheel">')
    assert sep
    moved = tail.replace('<pose', '<pose', 1)
    start = moved.index('>', moved.index('<pose')) + 1
    end = moved.index('</pose>')
    moved = moved[:start] + '9 9 9 0 0 0' + moved[end:]
    (model / 'model.sdf').write_text(head + sep + moved, encoding='utf-8')
    reasons = robot_figure.stale_reasons(_record(), model)
    assert len(reasons) == 2
    assert reasons[0].startswith('바퀴 자리가 그림을 뽑을 때와 다릅니다: rear_left_wheel')
    assert old in reasons[0] and '9 9 9 0 0 0' in reasons[0]
    assert robot_figure.REGENERATE in reasons[-1]


@needs_model
def test_changed_figure_file_is_reported(tmp_path):
    """R3: 그림 파일이 기록된 것과 다르면(손으로 바꿈) 드러난다."""
    fake = tmp_path / robot_figure.FIGURE_NAME
    fake.write_bytes((WEB / robot_figure.FIGURE_NAME).read_bytes() + b'\x00')
    reasons = robot_figure.stale_reasons(_record(), MODEL, fake)
    assert reasons == [f'그림 파일이 기록된 것과 다릅니다: {robot_figure.FIGURE_NAME}',
                       f'그림을 다시 뽑으세요: {robot_figure.REGENERATE}']


@needs_model
def test_record_without_source_is_stale():
    """R3: 기록에 지문이 없으면 맞는 것으로 넘기지 않는다."""
    for record in ({}, {'source': None}, None, []):
        reasons = robot_figure.stale_reasons(record, MODEL)
        assert reasons[0] == '기록에 형상 지문(source)이 없습니다'
        assert robot_figure.REGENERATE in reasons[-1]


def test_missing_model_files_raise(tmp_path):
    """R3: 형상 파일이 없으면 지문 계산이 FileNotFoundError를 낸다 (없는 것을 맞다고 하지 않는다)."""
    with pytest.raises(FileNotFoundError):
        robot_figure.fingerprint(tmp_path)
    with pytest.raises(FileNotFoundError):
        robot_figure.stale_reasons(_record(), tmp_path)


def test_skip_reason_names_what_was_not_checked():
    """R3: 형상 파일이 없는 환경의 건너뜀 사유에 무엇을 못 했는지와 찾은 자리가 적힌다."""
    assert '낡음 검사를 하지 못했습니다' in NO_MODEL and str(MODEL) in NO_MODEL


def test_wheel_poses_reads_link_and_visual_pose():
    """바퀴 자리 읽기: link pose와 visual pose를 빈칸을 줄여 돌려주고, visual pose가 없으면 0으로 둔다."""
    links = ''.join(
        f'<link name="{n}">\n <pose>0.1   {i} 0  0 0 0</pose>\n'
        + ('<visual name="v"><pose>0 0 0 0 0 3.14</pose></visual>' if i else '<visual name="v"/>')
        + '</link>' for i, n in enumerate(robot_figure.WHEELS))
    poses = robot_figure.wheel_poses(f'<sdf><model><gz:x/>{links}</model></sdf>')
    assert list(poses) == list(robot_figure.WHEELS)
    assert poses['front_left_wheel'] == {'link': '0.1 0 0 0 0 0', 'visual': '0 0 0 0 0 0'}
    assert poses['rear_right_wheel'] == {'link': '0.1 3 0 0 0 0', 'visual': '0 0 0 0 0 3.14'}


def test_wheel_poses_rejects_missing_link_or_pose():
    """바퀴 자리 읽기: 바퀴 link나 pose가 없으면 ValueError로 이름을 알린다."""
    with pytest.raises(ValueError, match='front_left_wheel'):
        robot_figure.wheel_poses('<sdf/>')
    full = ''.join(f'<link name="{n}"><pose>0 0 0 0 0 0</pose></link>'
                   for n in robot_figure.WHEELS[:-1])
    with pytest.raises(ValueError, match='pose가 없습니다: rear_right_wheel'):
        robot_figure.wheel_poses(full + '<link name="rear_right_wheel"><pose> </pose></link>')


# --- R1·R2 그림 파일과 싣기 ---------------------------------------------------

def test_record_describes_the_shipped_figure():
    """R1·R2: 기록의 그림 지문·크기가 실어 둔 PNG와 같고, 그림은 작다(카드 크기의 2배 안팎)."""
    record = _record()
    png = (WEB / robot_figure.FIGURE_NAME).read_bytes()
    assert png[:8] == b'\x89PNG\r\n\x1a\n'
    width, height = int.from_bytes(png[16:20], 'big'), int.from_bytes(png[20:24], 'big')
    assert png[25] == 6                                         # RGBA: 투명 배경
    assert record['figure'] == {'file': robot_figure.FIGURE_NAME, 'width': width, 'height': height,
                                'sha256': robot_figure.sha256_of(WEB / robot_figure.FIGURE_NAME)}
    assert (width, height) == (144, 108) and len(png) < 40_000
    assert record['regenerate'] == robot_figure.REGENERATE
    assert set(record['source']['meshes']) == set(robot_figure.MESHES)
    assert set(record['source']['wheel_poses']) == set(robot_figure.WHEELS)


def test_figure_and_record_are_installed_with_the_page():
    """R2: 그림과 기록이 화면과 같은 폴더(web/)에 있어 setup.py의 web/* 설치에 함께 실린다."""
    setup = (PKG / 'setup.py').read_text(encoding='utf-8')
    assert "glob('web/*')" in setup
    assert (WEB / robot_figure.FIGURE_NAME).is_file()
    assert (WEB / robot_figure.RECORD_NAME).is_file()


def test_load_figure_gives_bytes_and_versioned_address(tmp_path):
    """R2: 그림이 있으면 내용과 지문 붙은 주소를, 없으면 (None, None)을 준다. 내용이 바뀌면 주소도 바뀐다."""
    assert robot_figure.load_figure(tmp_path) == (None, None)
    (tmp_path / robot_figure.FIGURE_NAME).write_bytes(b'one')
    data, url = robot_figure.load_figure(tmp_path)
    assert data == b'one' and url.startswith('robot_figure.png?v=') and len(url) == 31
    (tmp_path / robot_figure.FIGURE_NAME).write_bytes(b'two')
    assert robot_figure.load_figure(tmp_path)[1] != url
    shipped, _ = robot_figure.load_figure(WEB)
    assert shipped == (WEB / robot_figure.FIGURE_NAME).read_bytes()


def _imports(path):
    tree = ast.parse(path.read_text(encoding='utf-8'))
    names = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            names |= {a.name.split('.')[0] for a in node.names}
        elif isinstance(node, ast.ImportFrom) and node.module:
            names.add(node.module.split('.')[0])
    return names


def test_runtime_and_tests_do_not_need_pillow():
    """R1: 패키지 모듈·시험·그림 스크립트 어디에도 PIL import가 없고, 낡음 검사 모듈은 표준 라이브러리만 쓴다."""
    files = sorted((PKG / 'robot_console').glob('*.py')) + sorted((PKG / 'test').glob('*.py'))
    files.append(PKG / 'tools' / 'render_robot_figure.py')
    assert [str(f) for f in files if 'PIL' in _imports(f)] == []
    pure = _imports(PKG / 'robot_console' / 'robot_figure.py')
    assert pure == {'hashlib', 'json', 'pathlib', 're'}
    # 그림 스크립트만 numpy·cv2를 쓴다(둘 다 이미 이 패키지의 실행 의존이다). 스크립트는 설치되지 않는다
    setup = (PKG / 'setup.py').read_text(encoding='utf-8')
    assert "'tools" not in setup and 'render_robot_figure' not in setup


def test_page_and_server_do_not_read_model_files():
    """R2: 화면·서버 코드에 형상 폴더 이름이 없다 (실행 중에 형상 파일을 읽지 않는다)."""
    for name in ('console_node.py', 'web_api.py'):
        text = (PKG / 'robot_console' / name).read_text(encoding='utf-8')
        assert 'simulation' not in text and '.glb' not in text and 'model_dir_of' not in text
    assert '.glb' not in HTML.read_text(encoding='utf-8')


class _Node:
    """make_handler가 그림 경로에서 쓰는 속성만 흉내 낸다."""

    page = b'<html></html>'
    max_body_bytes = 1000
    body_read_timeout = 0.5

    def __init__(self, figure):
        if figure is not _Node:
            self.robot_figure = figure


def _get(node, path):
    srv = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(node))
    th = threading.Thread(target=srv.serve_forever, daemon=True)
    th.start()
    try:
        conn = HTTPConnection('127.0.0.1', srv.server_address[1], timeout=3)
        conn.request('GET', path)
        res = conn.getresponse()
        return res.status, dict(res.getheaders()), res.read()
    finally:
        srv.shutdown()
        srv.server_close()
        th.join(2.0)


def test_http_serves_the_figure_with_long_cache():
    """R2: /robot_figure.png는 그림 바이트를 image/png로 주고 오래 보관하게 한다 (지문 붙은 주소도 같다)."""
    png = (WEB / robot_figure.FIGURE_NAME).read_bytes()
    for path in ('/robot_figure.png', '/robot_figure.png?v=0123456789ab'):
        status, headers, body = _get(_Node(png), path)
        assert status == 200 and body == png
        assert headers['Content-Type'] == 'image/png'
        assert headers['Cache-Control'] == 'max-age=86400, immutable'


@pytest.mark.parametrize('figure', [None, _Node])
def test_http_figure_missing_is_404(figure):
    """R2: 그림이 없으면(값이 None이거나 속성이 없음) 404와 사유를 준다."""
    status, _, body = _get(_Node(figure), '/robot_figure.png')
    assert status == 404 and json.loads(body) == {'error': '로봇 모형 그림 없음'}


def test_estop_code_comes_from_safety_monitor():
    """R6: 화면에 주는 비상 정지 코드는 주행 쪽 safety_monitor의 값이다 (숫자를 다시 정하지 않는다)."""
    assert STOP_CODE_ESTOP == int(safety_monitor.REASON_ESTOP)
    text = (PKG / 'robot_console' / 'console_node.py').read_text(encoding='utf-8')
    assert "ui_config['stop_code_estop'] = STOP_CODE_ESTOP" in text
    assert "ui_config['robot_figure'] = figure_url" in text


# --- R4·R6·R7 화면 함수 -------------------------------------------------------

JS = r"""
const src = require('fs').readFileSync(process.argv[1], 'utf8');
const cases = JSON.parse(process.argv[2]);
const pick = (name) => {
  const i = src.indexOf('function ' + name + '(');
  if (i < 0) throw new Error('함수 없음: ' + name);
  let d = 0, j = src.indexOf('{', i);
  for (let k = j; ; k++) {
    if (src[k] === '{') d++;
    if (src[k] === '}' && --d === 0) { j = k + 1; break; }
  }
  return src.slice(i, j);
};
const ENT = {'&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;'};
const esc = (v) => String(v).replace(/[&<>"]/g, (c) => ENT[c]);
const robotColor = (s, rid) => 'var(--' + rid + ')';
eval(pick('robotFigureState') + pick('robotFigureHtml'));
console.log(JSON.stringify(cases.map((c) => ({
  state: robotFigureState(c.inputs, c.cfg ? c.cfg.stop_code_estop : null),
  html: robotFigureHtml({robots: {r1: {inputs: c.inputs}}}, 'r1', c.cfg)}))));
"""
ESTOP = int(safety_monitor.REASON_ESTOP)
CFG = {'robot_figure': 'robot_figure.png?v=abc', 'stop_code_estop': ESTOP}


def _inputs(default='ok', **over):
    """입력 6가지를 같은 상태로 만들고 일부만 바꾼다. 값은 {status, value} 꼴 (/api/state의 inputs)."""
    names = ('odom', 'robot_status', 'stop_reason', 'camera', 'battery', 'observations')
    out = {n: {'status': default} for n in names}
    out['stop_reason']['value'] = None if default == 'never' else {'code': 0, 'label': '없음'}
    for name, value in over.items():
        out[name] = value if isinstance(value, dict) else {'status': value}
    return out


def _stop(code, status='ok', **more):
    return dict({'status': status, 'value': {'code': code, 'label': 'x'}}, **more)


def _run(cases):
    out = subprocess.run(['node', '-e', JS, str(HTML), json.dumps(cases)],
                         capture_output=True, text=True, timeout=30)
    assert out.returncode == 0, out.stderr
    return json.loads(out.stdout)


@needs_node
def test_figure_states_are_told_apart_by_shape():
    """R6: 상태 6가지가 서로 다른 class·표·글을 낸다 (정상, 전체 단절, 수신 전, 카메라 단절·수신 전, 비상 정지)."""
    cases = [
        {'cfg': CFG, 'inputs': _inputs()},                                      # 0 정상
        {'cfg': CFG, 'inputs': _inputs('stale', stop_reason=_stop(0, 'stale'))},  # 1 전체 단절
        {'cfg': CFG, 'inputs': _inputs('never')},                               # 2 수신 전
        {'cfg': CFG, 'inputs': _inputs(camera='stale')},                        # 3 카메라 단절
        {'cfg': CFG, 'inputs': _inputs(camera='never')},                        # 4 카메라 수신 전
        {'cfg': CFG, 'inputs': _inputs(stop_reason=_stop(ESTOP))},              # 5 비상 정지
    ]
    got = [r['state'] for r in _run(cases)]
    assert got[0] == {'cls': '', 'marks': [], 'notes': []}
    assert got[1]['cls'] == 'st-lost'
    assert got[1]['marks'] == [['rmk-x rmk-corner', '✕', '로봇 입력 전체 단절']]
    assert got[2] == {'cls': 'st-never', 'marks': [], 'notes': ['수신 전 (받은 입력 없음)']}
    assert got[3] == {'cls': '', 'marks': [['rmk-x rmk-cam', '✕', '카메라 입력 단절']],
                      'notes': ['카메라 입력 단절']}
    assert got[4] == {'cls': '', 'marks': [['rmk-n rmk-cam', '–', '카메라 수신 전 (단절 아님)']],
                      'notes': ['카메라 수신 전']}
    assert got[5] == {'cls': 'st-estop', 'marks': [['rmk-sq rmk-corner', '', '로봇이 알린 비상 정지']],
                      'notes': ['로봇이 알린 비상 정지']}
    # 수신 전은 단절과 같은 모양을 쓰지 않는다: ✕(rmk-x)가 없다
    assert 'rmk-x' not in json.dumps(got[2]) + json.dumps(got[4])
    shapes = [json.dumps([g['cls'], [m[0] for m in g['marks']]]) for g in got]
    assert len(set(shapes)) == 6


@needs_node
def test_estop_mark_only_for_a_current_value():
    """R6: 비상 정지 표는 지금 받은 값일 때만 그린다. 끊긴 값·중계가 묵은 값·다른 사유·코드 없음이면 안 그린다."""
    no_code = {'robot_figure': 'x.png'}
    cases = [
        {'cfg': CFG, 'inputs': _inputs(stop_reason=_stop(ESTOP, 'stale'))},
        {'cfg': CFG, 'inputs': _inputs(stop_reason=_stop(ESTOP, relay_stale=True))},
        {'cfg': CFG, 'inputs': _inputs(stop_reason=_stop(3))},
        {'cfg': CFG, 'inputs': _inputs(stop_reason={'status': 'never', 'value': None})},
        {'cfg': no_code, 'inputs': _inputs(stop_reason=_stop(ESTOP))},
        {'cfg': CFG, 'inputs': _inputs(stop_reason=_stop(ESTOP), camera='stale')},
    ]
    got = [r['state'] for r in _run(cases)]
    for state in got[:5]:
        assert state['cls'] == '' and state['marks'] == []
    # 비상 정지와 카메라 단절이 함께면 표 둘이 모두 나온다
    assert got[5]['cls'] == 'st-estop'
    assert [m[0] for m in got[5]['marks']] == ['rmk-x rmk-cam', 'rmk-sq rmk-corner']


@needs_node
def test_partly_lost_robot_is_not_drawn_as_fully_lost():
    """R6: 입력 하나라도 정상이면 「전체 단절」로 그리지 않는다. 정상이 없고 끊긴 것이 있으면 전체 단절이다."""
    mixed = _inputs('stale', stop_reason=_stop(0, 'stale'), odom='ok')
    none_ok = _inputs('never', camera='stale')
    got = [r['state'] for r in _run([{'cfg': CFG, 'inputs': mixed},
                                     {'cfg': CFG, 'inputs': none_ok}])]
    assert got[0]['cls'] == '' and [m[0] for m in got[0]['marks']] == ['rmk-x rmk-cam']
    assert got[1]['cls'] == 'st-lost'


@needs_node
def test_figure_html_has_alt_text_and_one_element():
    """R4·R7: 그림은 대체 글(role=img, aria-label)과 title을 가진 요소 하나이고, 상태 표마다 뜻이 title로 붙는다."""
    cases = [{'cfg': CFG, 'inputs': _inputs()},
             {'cfg': CFG, 'inputs': _inputs(stop_reason=_stop(ESTOP), camera='never')}]
    plain, both = [r['html'] for r in _run(cases)]
    image = '<i class="rfig-im" style="background-image:url(&quot;robot_figure.png?v=abc&quot;)">'
    assert plain == ('<span class="rfig" role="img" aria-label="로봇 모형" title="로봇 모형" '
                     f'style="border-bottom-color:var(--r1)">{image}</i></span>')
    assert both.startswith('<span class="rfig st-estop" role="img" '
                           'aria-label="로봇 모형 · 카메라 수신 전 · 로봇이 알린 비상 정지" ')
    assert (image + '<b class="rmk rmk-n rmk-cam" title="카메라 수신 전 (단절 아님)">–</b></i>') in both
    assert '<b class="rmk rmk-sq rmk-corner" title="로봇이 알린 비상 정지"></b></span>' in both
    assert both.count('<span') == 1 and '<img' not in both and '<button' not in both


@needs_node
def test_no_figure_when_server_gives_no_address():
    """R2: 서버가 그림 주소를 주지 않으면(그림 파일 없음·설정 없음) 카드에 아무것도 더하지 않는다."""
    cases = [{'cfg': None, 'inputs': _inputs()},
             {'cfg': {'robot_figure': None}, 'inputs': _inputs()},
             {'cfg': {'stop_code_estop': ESTOP}, 'inputs': _inputs()}]
    assert [r['html'] for r in _run(cases)] == ['', '', '']


def test_card_markup_adds_only_the_figure_element():
    """R4·R7: 카드 마크업에는 그림 요소 하나만 번호 표 앞에 더해지고, 그림 자리 맞춤은 다시 그린 뒤에 한 번 부른다."""
    text = HTML.read_text(encoding='utf-8')
    # 이름 칸의 다른 속성(작업 54의 title)과 무관하게 본다: 카드 여는 태그 바로 다음 줄 맨 앞에 그림, 곧바로 번호 표
    card = ('data-select="${esc(rid)}">` +\n'
            '    `${robotFigureHtml(s, rid, figureConfig())}${badge(s, rid)}<span class="nm"')
    assert text.count(card) == 1
    assert text.count('robotFigureHtml(') == 2                  # 정의 + 카드에서 한 번
    assert "renderFleet(s);\n  fitRobotFigures($('fleet'));" in text


def test_figure_css_is_one_section_and_hidden_by_default():
    """R5: 그림 규칙은 구역 하나에만 있고, #fleet에 .figs가 붙기 전에는 그림이 자리를 차지하지 않는다."""
    text = HTML.read_text(encoding='utf-8')
    style = text[:text.index('</style>')]
    start = style.index('/* ---- 로봇 모형 그림 (작업 55) ----')
    assert 'rfig' not in style[:start] and '.figs' not in style[:start]
    section = style[start:]
    assert '\n  .rfig { display:none; }' in section
    assert '.fleet.figs .rfig { display:grid;' in section and 'position:absolute;' in section
    # 테마 시험(작업 47)의 규칙을 지킨다: 구역 안에 색 값·새 토큰 이름을 두지 않는다
    assert '#' not in section.split('*/', 1)[1].replace('#fleet', '')
    assert 'var(--fig' not in section
    # 받지 않는 값(초음파 거리·적재 여부)은 그리지 않는다
    script = text[text.index('// ---- 로봇 모형 그림 (작업 55) ----'):
                  text.index('function robotCardHtml(')]
    assert 'ultrasonic' not in script and 'payload' not in script and 'range' not in script


@needs_node
def test_figure_is_shown_only_when_cards_do_not_grow():
    """R5: 그림을 넣어 카드가 커지거나 이름·입력 점 줄이 새로 잘리면 작은 크기로, 그래도 안 되면 숨긴다."""
    js = r"""
const src = require('fs').readFileSync(process.argv[1], 'utf8');
const pick = (name) => {
  const i = src.indexOf('function ' + name + '(');
  let d = 0, j = src.indexOf('{', i);
  for (let k = j; ; k++) {
    if (src[k] === '{') d++;
    if (src[k] === '}' && --d === 0) { j = k + 1; break; }
  }
  return src.slice(i, j);
};
let CONFIG = {robot_figure: 'robot_figure.png?v=abc'};
const figFit = {key: null};
eval(pick('figureConfig') + pick('fitRobotFigures'));
// 흉내 카드: 높이와 잘림이 #fleet의 class(없음·figs·figs figs-s)에 따라 달라진다
const fleetOf = (heights, cuts, text) => {
  const cls = new Set();
  const mode = () => cls.has('figs-s') ? 2 : cls.has('figs') ? 1 : 0;
  let measured = 0;
  const part = (q) => ({textContent: text || q, clientWidth: 10,
    get scrollWidth() { return q === '.nm' && cuts[mode()] ? 20 : 10; }});
  const card = () => ({className: 'rc', querySelector: (q) => part(q),
    get offsetHeight() { measured++; return heights[mode()]; }});
  const cards = [card(), card()];
  return {clientWidth: 500, querySelectorAll: () => cards,
    classList: {add: (...c) => c.forEach((x) => cls.add(x)),
      remove: (...c) => c.forEach((x) => cls.delete(x))},
    shown: () => [...cls].sort().join(' '), measured: () => measured};
};
const out = [];
const tries = [[[70, 70, 70], [0, 0, 0]], [[70, 88, 70], [0, 0, 0]], [[70, 88, 88], [0, 0, 0]],
               [[70, 70, 70], [0, 1, 0]], [[70, 70, 70], [0, 1, 1]], [[70, 70, 70], [1, 1, 1]]];
for (const [heights, cuts] of tries) {
  figFit.key = null;
  const f = fleetOf(heights, cuts);
  fitRobotFigures(f);
  out.push(f.shown());
}
// 같은 글·같은 폭이면 다시 재지 않는다 (0.5초마다 재지 않음). 글이 달라지면 다시 잰다
figFit.key = null;
const f = fleetOf([70, 70, 70], [0, 0, 0]);
fitRobotFigures(f); const first = f.measured();
fitRobotFigures(f); const again = f.measured() - first;
const g = fleetOf([70, 70, 70], [0, 0, 0], '다른 글');
fitRobotFigures(g);
CONFIG = {robot_figure: null}; figFit.key = null;
const h = fleetOf([70, 70, 70], [0, 0, 0]);
fitRobotFigures(h);
console.log(JSON.stringify({out, first: first > 0, again, changed: g.measured() > 0,
  none: h.shown()}));
"""
    out = subprocess.run(['node', '-e', js, str(HTML)], capture_output=True, text=True, timeout=30)
    assert out.returncode == 0, out.stderr
    got = json.loads(out.stdout)
    # 순서: 그대로 들어감 / 보통 크기는 커짐 → 작은 크기 / 둘 다 커짐 → 숨김 /
    #       보통 크기에서 이름 잘림 → 작은 크기 / 둘 다 잘림 → 숨김 / 원래 잘려 있었음 → 보통 크기
    assert got['out'] == ['figs', 'figs figs-s', '', 'figs figs-s', '', 'figs']
    assert got['first'] is True and got['again'] == 0 and got['changed'] is True
    assert got['none'] == ''                                    # 그림 주소가 없으면 손대지 않는다
