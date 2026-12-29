"""
P0 시험 한 건의 폴더에서 읽기 쉬운 로그 세 개를 만든다. 오프라인, 표준 라이브러리만.

    python3 tools/c_link_eval/p0_log_views.py /tmp/c-p0/final/link_up-moving

입력 (p0_suite.sh 가 남긴 것)
  events.jsonl   p0_trial.py 의 줄마다 JSON 하나. decision 은 /p0/decision 의 마지막 값
  mission.log    mission.launch.py 의 출력
출력 (같은 폴더)
  llm.log        API·로컬 모델 의견이 바뀐 줄만 (api, local, 이유, model, backend, 요청 수)
  network.log    연결 상태가 바뀐 시점의 적용 조치 (internet_ok, cctv_ok, camera, link_ok, action, reason)
  errors.log     mission.log 의 WARN·ERROR·FATAL 줄과 Traceback 묶음 (원래 줄 번호와 함께)

C 임의, 다른 파트 미합의 (파일 이름·열·'바뀐 줄' 기준 모두). 모델·ROS·네트워크를 쓰지 않는다.
- 비밀 값은 옮기지 않는다: events 는 정해진 항목만 꺼내 쓰고, 모든 글은 redact() 를 거친다 (키·토큰처럼
  보이는 값은 '***' 로 바꾼다). 원본 파일은 고치지 않는다.
- 틀린 줄(JSON 이 아님, 객체가 아님, decision 이 객체가 아님)은 건너뛰고 첫 줄에 수를 적는다.
  파일이 없으면 그 사실만 적은 로그를 만든다.
- 같은 입력이면 같은 바이트를 낸다 (만든 시각을 적지 않는다). 임시 파일에 쓴 뒤 os.replace 로 바꾸고,
  내용이 이미 같으면 쓰지 않는다. 여러 번 돌려도 된다.
"""
import json
import math
import os
from pathlib import Path
import re
import sys
import tempfile

LLM_FIELDS = ('api', 'api_reason', 'local', 'local_reason', 'model', 'local_backend',
              'local_requests')
NETWORK_FIELDS = ('internet_ok', 'cctv_ok', 'camera', 'link_ok')
OUTPUTS = ('llm.log', 'network.log', 'errors.log')
MAX_TEXT = 300          # 값 하나의 최대 글자 수 (errors.log 는 줄 하나에 MAX_LINE)
MAX_LINE = 2000
MASK = '***'

_ANSI = re.compile(r'\x1b\[[0-9;?]*[ -/]*[@-~]')
_CONTROL = re.compile(r'[\x00-\x1f\x7f]+')
_LEVEL = re.compile(r'\[(WARN|WARNING|ERROR|FATAL)\]')
_TRACE = re.compile(r'Traceback \(most recent call last\)')
_SECRETS = (
    # 이름: 값 / 이름=값 (값만 가린다). JSON·환경 변수·HTTP 머리글 모양
    (re.compile(r'''(?ix) ( ["']? [\w.-]* (?: api[_-]?key | token | secret | password | passwd
                    | credential | authorization ) [\w.-]* ["']? \s* [:=] \s* )
                    (?: bearer \s+ )? ["']? [^\s"',;]+ ["']?'''), r'\1' + MASK),
    (re.compile(r'(?i)\bbearer\s+[A-Za-z0-9._~+/=-]{8,}'), 'Bearer ' + MASK),
    (re.compile(r'\bsk-[A-Za-z0-9_-]{8,}'), MASK),
    # 주소에 든 사용자:암호
    (re.compile(r'(?i)\b([a-z][a-z0-9+.-]*://)[^\s/@:]+:[^\s/@]+@'), r'\1' + MASK + '@'),
)
_LONG = re.compile(r'[A-Za-z0-9+/_.-]{40,}={0,2}')
_PIECE = 24             # 구분 문자 없이 이만큼 이어진 조각이 있어야 토큰으로 본다


def _long_token(match):
    """
    긴 덩어리 가운데 토큰처럼 보이는 것만 가린다.

    구분 문자(- / _ . + =)로 나눈 조각 하나가 _PIECE 자 이상이고 글자와 숫자가 섞여 있으며
    16진수만은 아닐 때다. 경로, 'demo-<16진수>/handover' 같은 목표·임무 ID, sha256 은 그대로 둔다
    (이름 없이 적힌 16진수 토큰은 가리지 못한다).
    """
    text = match.group(0)
    for piece in re.split(r'[-/_.+=]', text):
        if len(piece) < _PIECE or re.fullmatch(r'[0-9a-fA-F]+', piece):
            continue
        if re.search(r'[0-9]', piece) and re.search(r'[A-Za-z]', piece):
            return MASK
    return text


def redact(text):
    """키·토큰처럼 보이는 값을 가린 글."""
    for pattern, replacement in _SECRETS:
        text = pattern.sub(replacement, text)
    return _LONG.sub(_long_token, text)


def clean(text, limit=MAX_TEXT):
    """한 줄로 만들고 (제어 문자·색 코드 제거) 비밀 값을 가린 뒤 길이를 줄인다."""
    text = _CONTROL.sub(' ', _ANSI.sub('', text)).strip()
    text = redact(text)
    return text if len(text) <= limit else text[:limit] + '…'


def show(value):
    """항목 값 하나를 로그에 적을 글로. 없는 값은 '-'."""
    if value is None or value == '':
        return '-'
    if isinstance(value, bool):
        return 'true' if value else 'false'
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float):
        return f'{value:.3f}' if math.isfinite(value) else '-'
    if isinstance(value, str):
        return clean(value)
    return clean(json.dumps(value, ensure_ascii=False, sort_keys=True, default=str))


def read_events(path):
    """(줄 목록, 틀린 줄 수). 줄: (줄 번호, row, decision). decision 이 비면 {}."""
    rows, invalid = [], 0
    with open(path, encoding='utf-8', errors='replace') as stream:
        for number, line in enumerate(stream, 1):
            if not line.strip():
                continue
            try:
                row = json.loads(line)
            except (ValueError, RecursionError):
                invalid += 1
                continue
            decision = row.get('decision', {}) if isinstance(row, dict) else None
            if decision is None:
                decision = {}
            if not isinstance(row, dict) or not isinstance(decision, dict):
                invalid += 1
                continue
            rows.append((number, row, decision))
    return rows, invalid


def transitions(rows, fields):
    """decision 의 fields 값이 앞 줄과 달라진 줄만. 빈 decision 은 상태가 없어 건너뛴다."""
    last, out = None, []
    for number, row, decision in rows:
        if not decision:
            continue
        try:
            key = json.dumps([decision.get(name) for name in fields], sort_keys=True,
                             default=str)
        except (TypeError, ValueError, RecursionError):
            key = repr(number)
        if key != last:
            last = key
            out.append((number, row, decision))
    return out


def _stamp(number, row):
    return (f'L{number} sim={show(row.get("sim"))} mono={show(row.get("mono"))} '
            f'event={show(row.get("event"))} phase={show(row.get("phase"))} '
            f'mid={show(row.get("mid"))}')


def llm_line(number, row, decision):
    d = decision
    return (f'{_stamp(number, row)} api={show(d.get("api"))} ({show(d.get("api_reason"))}) '
            f'local={show(d.get("local"))} ({show(d.get("local_reason"))}) '
            f'model={show(d.get("model"))} backend={show(d.get("local_backend"))} '
            f'local_requests={show(d.get("local_requests"))}')


def network_line(number, row, decision):
    d = decision
    return (f'{_stamp(number, row)} internet_ok={show(d.get("internet_ok"))} '
            f'cctv_ok={show(d.get("cctv_ok"))} camera={show(d.get("camera"))} '
            f'link_ok={show(d.get("link_ok"))} action={show(d.get("action"))} '
            f'reason={show(d.get("reason"))}')


def error_lines(path):
    """(적을 줄 목록, 전체 줄 수). WARN 이상과 Traceback 묶음(예외 줄까지)."""
    out, total, tracing = [], 0, False
    with open(path, encoding='utf-8', errors='replace') as stream:
        for total, line in enumerate(stream, 1):
            text = _ANSI.sub('', line.rstrip('\r\n'))
            if _LEVEL.search(text) or _TRACE.search(text):
                tracing = bool(_TRACE.search(text))
            elif tracing:
                # 묶음은 들여쓴 줄이 끝나고 나오는 첫 줄(예외 이름)까지다
                body = re.sub(r'^\[[^\]]*\]\s?', '', text)
                tracing = body.startswith((' ', '\t')) or not body.strip()
            else:
                continue
            out.append(f'L{total} {clean(text, MAX_LINE)}')
    return out, total


def write_atomic(path, text):
    """내용이 다를 때만 임시 파일을 거쳐 바꾼다. 썼으면 True."""
    data = text.encode('utf-8')
    try:
        if path.read_bytes() == data:
            return False
    except OSError:
        pass
    fd, temp = tempfile.mkstemp(dir=path.parent, prefix='.' + path.name + '.', suffix='.tmp')
    try:
        with os.fdopen(fd, 'wb') as stream:
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temp, path)
    except BaseException:
        try:
            os.unlink(temp)
        except OSError:
            pass
        raise
    return True


def _text(head, lines):
    return '\n'.join([head, *lines]) + '\n'


def generate(case):
    """
    case 폴더의 events.jsonl·mission.log 로 llm.log·network.log·errors.log 를 만든다.

    반환: {'llm.log': 줄 수, 'network.log': 줄 수, 'errors.log': 줄 수, 'invalid': 틀린 줄 수,
           'written': [새로 쓴 파일 이름]}. case 가 폴더가 아니면 NotADirectoryError.
    """
    case = Path(case)
    if not case.is_dir():
        raise NotADirectoryError(str(case))
    texts, counts = {}, {'invalid': 0}
    try:
        rows, invalid = read_events(case / 'events.jsonl')
        counts['invalid'] = invalid
        for name, fields, line in (('llm.log', LLM_FIELDS, llm_line),
                                   ('network.log', NETWORK_FIELDS, network_line)):
            lines = [line(*item) for item in transitions(rows, fields)]
            counts[name] = len(lines)
            texts[name] = _text(
                f'# {name}: events.jsonl rows={len(rows)} invalid={invalid} '
                f'changes={len(lines)} (fields: {", ".join(fields)})', lines)
    except OSError as error:
        for name in ('llm.log', 'network.log'):
            counts[name] = 0
            texts[name] = _text(f'# {name}: events.jsonl not readable '
                                f'({type(error).__name__})', [])
    try:
        lines, total = error_lines(case / 'mission.log')
        counts['errors.log'] = len(lines)
        texts['errors.log'] = _text(
            f'# errors.log: mission.log lines={total} kept={len(lines)} '
            '(WARN, ERROR, FATAL, Traceback)', lines)
    except OSError as error:
        counts['errors.log'] = 0
        texts['errors.log'] = _text(f'# errors.log: mission.log not readable '
                                    f'({type(error).__name__})', [])
    counts['written'] = [name for name in OUTPUTS if write_atomic(case / name, texts[name])]
    return counts


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 1 or argv[0].startswith('-'):
        print('사용법: p0_log_views.py <events.jsonl 과 mission.log 가 있는 폴더>',
              file=sys.stderr)
        return 2
    try:
        counts = generate(Path(argv[0]))
    except NotADirectoryError:
        print(f'폴더가 아님: {argv[0]}', file=sys.stderr)
        return 2
    except OSError as error:
        print(f'쓰지 못함: {type(error).__name__}: {error}', file=sys.stderr)
        return 1
    summary = [f'{name}={counts[name]}' for name in OUTPUTS]
    summary += [f'invalid={counts["invalid"]}',
                f'written={",".join(counts["written"]) or "-"}']
    print(' '.join(summary))
    return 0


if __name__ == '__main__':
    sys.exit(main())
