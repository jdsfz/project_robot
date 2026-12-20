"""D ↔ C TCP 전문 순수 함수 시험 (작업 09 R2·R8, C-D1.6 2·3·13·14절)."""
import json

import pytest
from robot_console.console_state import Request
from robot_console.mission_protocol import (
    check_id_text, decode, DROP_NO_TYPE, DROP_NOT_JSON, DROP_NOT_OBJECT, DROP_NOT_UTF8,
    DROP_OVERSIZE, DROP_VERSION, encode, MAX_LINE, reasons_list, request_message)


def _req(kind, mission_id='M1', robot_id='r1', hold_id=None):
    return Request('D-1-1', kind, mission_id, '홍길동', robot_id, hold_id,
                   sent_now=0.0, sent_wall=0.0)


def test_encode_adds_version_and_time_and_newline():
    """보내는 전문은 한 줄 UTF-8 JSON이고 v=1·type·sent_ms가 들어간다 (C 2절)."""
    line = encode({'type': 'ping'}, 1234)
    assert line.endswith(b'\n') and line.count(b'\n') == 1
    assert json.loads(line) == {'type': 'ping', 'v': 1, 'sent_ms': 1234}


def test_encode_keeps_newline_inside_string_escaped():
    """문자열 안 줄바꿈은 이스케이프되어 한 줄이 유지된다."""
    line = encode({'type': 'request', 'operator': '가\n나'}, 0)
    assert line.count(b'\n') == 1
    assert '가'.encode() in line


def test_encode_rejects_unpaired_surrogate_and_oversize():
    """UTF-8로 바꿀 수 없는 문자열(C 14절 19)과 64 KiB 초과 전문은 보내지 않는다."""
    with pytest.raises(ValueError):
        encode({'type': 'request', 'operator': '\ud800'}, 0)
    with pytest.raises(ValueError):
        encode({'type': 'request', 'operator': 'x' * MAX_LINE}, 0)
    with pytest.raises(ValueError):
        encode({'kind': 'no type'}, 0)


def test_decode_normal_and_unknown_fields_pass():
    """정상 전문은 사전으로 돌려주고 모르는 필드는 그대로 둔다 (C 2절 「모르는 필드는 무시」)."""
    msg, why = decode(b'{"v":1,"type":"state","state":"IDLE","new_field":3}')
    assert why is None and msg['state'] == 'IDLE' and msg['new_field'] == 3


def test_decode_unknown_type_is_returned_for_caller():
    """모르는 type도 형식이 맞으면 돌려준다 (무시는 연결부가 한다)."""
    msg, why = decode(b'{"v":1,"type":"future"}')
    assert why is None and msg['type'] == 'future'


@pytest.mark.parametrize('line, code', [
    (b'x' * (MAX_LINE + 1), DROP_OVERSIZE),
    (b'\xff\xfe{}', DROP_NOT_UTF8),
    (b'{"v":1,"type":', DROP_NOT_JSON),
    (b'[1,2]', DROP_NOT_OBJECT),
    (b'{"v":2,"type":"state"}', DROP_VERSION),
    (b'{"v":true,"type":"state"}', DROP_VERSION),
    (b'{"v":"1","type":"state"}', DROP_VERSION),
    (b'{"type":"state"}', DROP_VERSION),
    (b'{"v":1}', DROP_NO_TYPE),
    (b'{"v":1,"type":5}', DROP_NO_TYPE),
])
def test_decode_drops_bad_lines(line, code):
    """상한 초과·UTF-8 아님·JSON 오류·v 불일치(참·거짓 포함)·type 없음은 그 줄만 버린다 (R2)."""
    assert decode(line) == (None, code)


def test_decode_accepts_exact_limit():
    """정확히 64 KiB인 줄은 상한 안이다."""
    body = b'{"v":1,"type":"x","p":"'
    line = body + b'a' * (MAX_LINE - len(body) - 2) + b'"}'
    assert len(line) == MAX_LINE
    assert decode(line)[1] is None


@pytest.mark.parametrize('bad', ['a\nb', 'a\tb', 'a\u200bb', 'a\ufeffb', 'a\u3000b',
                                 'x' * 129, 5])
def test_hold_id_text_rejects(bad):
    """hold_id는 128자 안, 줄바꿈·탭·보이지 않는 문자 없이 (C 13절 #16·#27)."""
    with pytest.raises(ValueError):
        check_id_text('hold_id', bad)


def test_hold_id_text_accepts():
    """빈 값은 None, 128자·한글·공백은 받는다."""
    assert check_id_text('hold_id', None) is None
    assert check_id_text('hold_id', '') is None
    assert check_id_text('hold_id', 'H-' + 'a' * 126) == 'H-' + 'a' * 126
    assert check_id_text('hold_id', 'H 대기 1') == 'H 대기 1'


def test_request_message_approve_carries_hold_id():
    """approve는 hold_id와 mission_id ""를 보낸다 (C 14절 5, R8)."""
    msg = request_message(_req('approve', mission_id='M9', robot_id=None, hold_id='H-1'))
    assert msg == {'type': 'request', 'request_id': 'D-1-1', 'kind': 'approve',
                   'operator': '홍길동', 'robot_id': None, 'args': {},
                   'hold_id': 'H-1', 'mission_id': ''}


@pytest.mark.parametrize('kind', ['auto_on', 'auto_off'])
def test_request_message_auto_has_no_mission(kind):
    """자동 켜기·끄기는 mission_id 없이 보낸다 (C 13절 #25)."""
    msg = request_message(_req(kind, robot_id=None))
    assert 'mission_id' not in msg and 'hold_id' not in msg


@pytest.mark.parametrize('kind', ['cancel', 'pickup'])
def test_request_message_mission_kinds(kind):
    """취소·수령은 요청의 mission_id를 보낸다 (C 13절 #1)."""
    msg = request_message(_req(kind))
    assert msg['mission_id'] == 'M1' and msg['robot_id'] == 'r1' and msg['args'] == {}


def test_request_message_args_only_reason():
    """args는 지금 D 종류에서 reason만 허용한다 (C 13절 #8)."""
    assert request_message(_req('cancel'), {'reason': '시험'})['args'] == {'reason': '시험'}
    with pytest.raises(ValueError):
        request_message(_req('cancel'), {'force': True})


def test_reasons_list_prefers_list():
    """사유 목록(reasons)이 있으면 그것을, 없으면 reason 쉼표 문자열을 나눈다."""
    assert reasons_list({'reasons': ['a', 'b'], 'reason': 'x'}) == ['a', 'b']
    assert reasons_list({'reason': 'a, b'}) == ['a', 'b']
    assert reasons_list({}) == []
