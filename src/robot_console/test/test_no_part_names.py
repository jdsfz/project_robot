"""작업 16 R8: 화면에 보이는 글자에 파트 이름 A·B·C·D가 단어로 남지 않았는지 검사한다."""
import io
import pathlib
import re
import tokenize

from robot_console import console_state, estop, mission_tcp, robot_status

ROOT = pathlib.Path(__file__).resolve().parents[1]
# 한 글자 파트 이름이 단어로 쓰인 곳 (R1·odom·map 같은 식별자·코드·URL의 일부는 제외)
PART = re.compile(r'(?<![A-Za-z0-9_\-.#$/])[ABCD](?![A-Za-z0-9_\-])')


def _texts(obj, out):
    if isinstance(obj, str):
        out.append(obj)
    elif isinstance(obj, dict):
        for k, v in obj.items():
            _texts(k, out)
            _texts(v, out)
    elif isinstance(obj, (list, tuple, set, frozenset)):
        for v in obj:
            _texts(v, out)


def test_page_has_no_part_names_in_visible_text():
    """index.html에서 주석을 뺀 모든 줄 (코드 안 글자 포함)."""
    bad = []
    for n, line in enumerate((ROOT / 'web' / 'index.html').read_text('utf-8').split('\n'), 1):
        st = line.strip()
        if st.startswith(('//', '/*', '<!--', '*')):
            continue
        m = re.search(r'\s//\s', line)
        code = line[:m.start()] if m else line
        if PART.search(code):
            bad.append((n, code.strip()[:100]))
    assert bad == []


def test_server_screen_texts_have_no_part_names():
    texts = []
    for table in (console_state.REASON_LABELS, console_state.KIND_LABELS,
                  console_state.KIND_HINTS, console_state.SHARED_INPUTS,
                  console_state.ROBOT_INPUTS, estop.KIND_LABELS, mission_tcp.STATUS_LABELS,
                  robot_status.STOP_REASONS):
        _texts(table, texts)
    for kind in console_state.KIND_LABELS:
        for stage in (console_state.STAGE_REQUESTED, console_state.STAGE_C_ACCEPTED,
                      console_state.STAGE_C_REJECTED, console_state.STAGE_C_DONE,
                      console_state.STAGE_A_CONFIRMED, console_state.STAGE_A_FAILED,
                      console_state.STAGE_A_ENDED_EARLY, console_state.STAGE_NO_C_REPLY,
                      console_state.STAGE_NO_A_REPLY, console_state.STAGE_NOT_SENT,
                      console_state.STAGE_C_RESTARTED):
            texts.append(console_state.stage_label(kind, stage, '사유', '원인'))
    texts.append(console_state.stage_label('approve', console_state.STAGE_NO_A_REPLY, '', 'x'))
    bad = [t for t in texts if PART.search(t)]
    assert bad == []


def test_all_korean_string_literals_in_screen_modules_checked():
    """화면 문구가 들어 있는 서버 모듈의 한글 문자열 중 파트 이름이 남은 것은 로그뿐이다."""
    allowed_log_fragments = ('C 연결 없음, 보내지 않음', 'C 임무 연결', 'C 전문 버림', 'C 재시작 감지',
                             'C 오류', 'C가 연결을 닫음', 'A 직접', 'C 재시작으로 결과 모름',
                             '(A 직접, C 거치지 않음)')
    found = []
    for name in ('console_state.py', 'estop.py', 'mission_tcp.py', 'console_node.py',
                 'robot_status.py', 'mission_link.py', 'mission_history.py',
                 'mission_stats.py', 'telemetry_link.py'):
        src = (ROOT / 'robot_console' / name).read_text('utf-8')
        for t in tokenize.generate_tokens(io.StringIO(src).readline):
            if (t.type in (tokenize.STRING, tokenize.FSTRING_MIDDLE) and PART.search(t.string)
                    and re.search('[가-힣]', t.string)
                    and not t.string.lstrip('rbfRBF').startswith(('"""', "'''"))):
                found.append((name, t.string))
    leftovers = [(n, s) for n, s in found if not any(f in s for f in allowed_log_fragments)]
    assert leftovers == []
