"""
D ↔ C TCP 전문 처리 (ROS·소켓 없음).

근거: docs/parts/C_임무_운영_통합/협업요청.md C-D1.6 2·3·13·14절(12-19 C 구현 기준),
D 협업요청 「C 회신(12-20 …)에 대한 D 답」. 전문은 C와 최종 합의 전이다.

  줄 단위 JSON, UTF-8, 한 줄 MAX_LINE 바이트 상한(줄바꿈 제외).
  보내는 전문에는 늘 v·type·sent_ms(벽시계 UTC 밀리초)를 넣는다.
  받은 줄이 상한 초과·UTF-8 아님·JSON 아님·객체 아님·v 불일치면 그 줄만 버린다.
  모르는 type·모르는 필드는 무시한다(C-D1.6 2절 「모르는 필드는 무시」).

이 모듈은 시각을 인자(sent_ms)로 받고 안에서 시계를 읽지 않는다.
"""
import json

# TODO(미확정: C-D1.6 2절, C 제안·D 미합의) 아래 값은 12-19 C 구현과 같게 둔 것이다.
PROTOCOL_VERSION = 1
MAX_LINE = 64 * 1024        # 한 줄 바이트 상한 (줄바꿈 제외)
MAX_ID_CHARS = 128          # request_id·mission_id·hold_id·robot_id·operator (13절 #16)

# 받은 줄을 버린 이유 (로그·오류 수 집계용 코드)
DROP_OVERSIZE = 'oversize'
DROP_NOT_UTF8 = 'not_utf8'
DROP_NOT_JSON = 'not_json'
DROP_NOT_OBJECT = 'not_object'
DROP_VERSION = 'version'
DROP_NO_TYPE = 'no_type'

DROP_LABELS = {
    DROP_OVERSIZE: f'한 줄이 {MAX_LINE} 바이트를 넘음',
    DROP_NOT_UTF8: 'UTF-8이 아님',
    DROP_NOT_JSON: 'JSON이 아님',
    DROP_NOT_OBJECT: 'JSON 객체가 아님',
    DROP_VERSION: f'v가 {PROTOCOL_VERSION}이 아님',
    DROP_NO_TYPE: 'type이 문자열이 아님',
}

# D가 받는 type. 이 밖의 type은 버리지 않고 무시한다(사건을 만들지 않음).
TYPES_FROM_C = ('hello', 'state', 'holds', 'c_reply', 'a_result', 'error')

# 요청 종류별로 mission_id를 어떻게 싣는지 (C-D1.6 3절, 13절 #1·#25).
APPROVE = 'approve'
NO_MISSION_KINDS = frozenset({'auto_on', 'auto_off'})   # mission_id 없이 보냄

# 종류별로 받는 args (C d_link.py ARGS, C-D1.6 3·4절). 표에 없는 종류는 reason만.
# C는 모르는 인자를 무시하지 않고 거부한다(오타 난 확인값이 통과하지 않게).
ARGS = {'close_on_site': ('on_site_confirmed', 'reason')}
DEFAULT_ARGS = ('reason',)
MAX_REASON_CHARS = 512      # args.reason 자유 입력 상한 (C d_link.py MAX_REASON_CHARS)
CLOSE_ON_SITE = 'close_on_site'


def encode(msg, sent_ms):
    """전문 사전에 v·sent_ms를 넣어 한 줄 바이트로 만든다. msg에는 type이 있어야 한다."""
    if not isinstance(msg.get('type'), str):
        raise ValueError('보낼 전문에 type이 없습니다')
    out = dict(msg, v=PROTOCOL_VERSION, sent_ms=int(sent_ms))
    # ensure_ascii=False여도 json.dumps 출력에는 줄바꿈이 없다(문자열 안 줄바꿈은 \n으로 이스케이프).
    # 짝 없는 대리 문자는 UTF-8로 바꿀 수 없으므로 encode에서 ValueError(UnicodeEncodeError)가 난다.
    line = json.dumps(out, ensure_ascii=False, separators=(',', ':')).encode('utf-8')
    if len(line) > MAX_LINE:
        raise ValueError(f'보낼 전문이 {MAX_LINE} 바이트를 넘습니다 ({len(line)})')
    return line + b'\n'


def decode(line):
    """
    받은 한 줄(줄바꿈 뺀 bytes)을 판정한다.

    돌려주는 값: (전문 사전, None) 또는 (None, 버린 이유 코드).
    모르는 type도 사전으로 돌려준다. 무시할지는 부르는 쪽이 TYPES_FROM_C로 정한다.
    """
    if len(line) > MAX_LINE:
        return None, DROP_OVERSIZE
    try:
        text = line.decode('utf-8')
    except UnicodeDecodeError:
        return None, DROP_NOT_UTF8
    try:
        msg = json.loads(text)
    except (ValueError, RecursionError):
        return None, DROP_NOT_JSON
    if not isinstance(msg, dict):
        return None, DROP_NOT_OBJECT
    v = msg.get('v')
    # True == 1 이므로 bool을 따로 거부한다.
    if isinstance(v, bool) or not isinstance(v, int) or v != PROTOCOL_VERSION:
        return None, DROP_VERSION
    if not isinstance(msg.get('type'), str):
        return None, DROP_NO_TYPE
    return msg, None


def check_id_text(name, value):
    """
    ID 문자열(hold_id 등)을 판정해 저장할 값을 돌려준다. 빈 값·None은 None. 잘못되면 ValueError.

    C 13절 #16(128자)·#27(줄바꿈·탭·보이지 않는 문자 거부)과 같은 규칙이다.
    str.isprintable()은 U+00A0·U+3000(Zs)과 U+200B·U+200D·U+FEFF·U+00AD(Cf)를 거짓으로 본다.
    """
    if value is None or value == '':
        return None
    if not isinstance(value, str):
        raise ValueError(f'{name}는 문자열이어야 합니다: {value!r}')
    if len(value) > MAX_ID_CHARS:
        raise ValueError(f'{name}가 {MAX_ID_CHARS}자를 넘습니다 ({len(value)}자)')
    if not value.isprintable():
        raise ValueError(f'{name}에 줄바꿈·탭·보이지 않는 문자가 있습니다: {value!r}')
    return value


def check_args(kind, args):
    """
    요청 종류별 args를 C와 같은 규칙으로 판정해 보낼 사전을 돌려준다. 잘못되면 ValueError.

    C d_link.py parse와 같다: 허용 표(ARGS) 밖 인자는 거부, reason은 MAX_REASON_CHARS 이하 문자열,
    close_on_site는 on_site_confirmed가 bool이어야 한다(없거나 bool 아니면 거부, R3).
    C의 missing_field에 기대지 않고 D가 보내기 전에 막는다. None은 빈 인자.
    """
    if args is None:
        args = {}
    if not isinstance(args, dict):
        raise ValueError(f'args는 JSON 객체여야 합니다: {args!r}')
    allowed = ARGS.get(kind, DEFAULT_ARGS)
    unknown = sorted(set(args) - set(allowed))
    if unknown:
        raise ValueError(f'{kind}에 보낼 수 없는 인자: {unknown} (받는 인자: {list(allowed)})')
    out = dict(args)
    reason = out.get('reason')
    if reason is not None:
        if not isinstance(reason, str) or len(reason) > MAX_REASON_CHARS:
            raise ValueError(f'args.reason은 {MAX_REASON_CHARS}자 이하 문자열이어야 합니다')
        try:
            reason.encode('utf-8')
        except UnicodeEncodeError as e:
            raise ValueError(f'args.reason을 UTF-8로 바꿀 수 없습니다: {e}') from e
        if reason == '':
            out.pop('reason')   # 빈 사유는 사유 없음과 같다
    if kind == CLOSE_ON_SITE and not isinstance(out.get('on_site_confirmed'), bool):
        # 1·0·"true"를 확인으로 받지 않는다 (bool만, 사용자 결정 12-19 현장 확인)
        raise ValueError('현장 종료에는 args.on_site_confirmed(true/false)가 필요합니다')
    return out


def request_message(request, args=None):
    """
    console_state.Request 하나를 request 전문 사전으로 만든다(v·sent_ms는 encode가 넣음).

    approve: hold_id와 mission_id ""(C holds의 mission_id는 늘 ""), 14절 5.
    auto_on·auto_off: mission_id 없음(13절 #25). 그 밖: 요청의 mission_id(13절 #1).
    args: 주지 않으면 요청에 저장된 args. 종류별 허용 인자만(check_args).
    """
    if args is None:
        args = getattr(request, 'args', None)
    args = check_args(request.kind, args)
    msg = {
        'type': 'request',
        'request_id': request.request_id,
        'kind': request.kind,
        'operator': request.operator,
        'robot_id': request.robot_id,
        'args': args,
    }
    if request.kind == APPROVE:
        msg['hold_id'] = request.hold_id
        msg['mission_id'] = ''
    elif request.kind not in NO_MISSION_KINDS:
        msg['mission_id'] = request.mission_id
    return msg


def ping_message():
    """요청이 없을 때 보내는 ping 전문 사전 (C는 5 s 무수신이면 닫음, 14절 4)."""
    return {'type': 'ping'}


def text_or_empty(value):
    """C가 준 사유·문구 필드를 문자열로. 문자열이 아니면 JSON 표기로 바꿔 그대로 보인다."""
    if value is None:
        return ''
    return value if isinstance(value, str) else json.dumps(value, ensure_ascii=False)


def reasons_list(msg):
    """c_reply의 reasons 목록. 없거나 목록이 아니면 reason 문자열을 쉼표로 나눈다."""
    reasons = msg.get('reasons')
    if isinstance(reasons, list):
        return [text_or_empty(r) for r in reasons]
    reason = text_or_empty(msg.get('reason'))
    return [r.strip() for r in reason.split(',') if r.strip()]
