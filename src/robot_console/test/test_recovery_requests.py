"""작업 10 D-10 복구 요청 4종 시험: 전문·args·단계·사유 문구·복구 잠금 (ROS·소켓 불필요)."""
import pytest
from robot_console.console_state import (
    apply_link_event, build_attention, InputMonitor, KIND_HINTS, KIND_LABELS, NO_A_KINDS,
    reason_label, REASON_LABELS, reasons_text, RequestTracker, STAGE_A_CONFIRMED,
    STAGE_C_ACCEPTED, STAGE_C_DONE, STAGE_C_REJECTED, STAGE_C_RESTARTED)
from robot_console.mission_link import MockMissionLink
from robot_console.mission_protocol import check_args, MAX_REASON_CHARS, request_message

WALL = 1_800_000_000.0
RECOVERY = ('return_unreceived', 'resume', 'recover', 'close_on_site')


class FakeLink:
    """resend만 기록하는 연결부 대역."""

    def __init__(self):
        self.resent = []

    def resend(self, req):
        """다시 보낸 요청 ID를 기록한다."""
        self.resent.append(req.request_id)
        return True


def _apply(event, tracker, link=None, now=1.0):
    return apply_link_event(event, tracker, link or FakeLink(), now, WALL + now,
                            lambda v, n, w: None, InputMonitor({}))


def _new(t, kind, args=None):
    if kind == 'close_on_site' and args is None:
        args = {'on_site_confirmed': True}
    return t.new(kind, 'M1', '홍길동', 0.0, WALL, 'r1', None, args)


# --- R1 종류 ------------------------------------------------------------

def test_kind_labels_and_hints():
    """4종 한국어 이름(지시서 R1)과 C 수락 조건 안내(R5)."""
    assert [KIND_LABELS[k] for k in RECOVERY] == ['미수령 복귀', '재개', '복구 잠금 해제', '현장 종료']
    assert KIND_HINTS['return_unreceived'] == KIND_HINTS['resume'] == '운영자 대기(OPERATOR_WAIT)에서만'
    assert KIND_HINTS['recover'] == '복구 잠금(recovering) 중, 정지 근거 필요'


# --- R3 전문·args -------------------------------------------------------

@pytest.mark.parametrize('kind', RECOVERY)
def test_request_message_carries_mission_and_robot(kind):
    """4종 모두 mission_id·robot_id를 싣는다 (C GLOBAL_KINDS 밖 → mission_id 비교, R1)."""
    msg = request_message(_new(RequestTracker(3.0, 10.0), kind))
    assert msg['kind'] == kind and msg['mission_id'] == 'M1' and msg['robot_id'] == 'r1'
    assert 'hold_id' not in msg


def test_close_on_site_message_keeps_args():
    """현장 종료 확인값·사유가 전문 args로 그대로 간다 (R3·R4)."""
    r = _new(RequestTracker(3.0, 10.0), 'close_on_site',
             {'on_site_confirmed': True, 'reason': '현장 확인'})
    assert request_message(r)['args'] == {'on_site_confirmed': True, 'reason': '현장 확인'}


@pytest.mark.parametrize('args', [None, {}, {'reason': 'x'}, {'on_site_confirmed': 1},
                                  {'on_site_confirmed': 'true'}, {'on_site_confirmed': None}])
def test_close_on_site_needs_bool_confirm(args):
    """on_site_confirmed가 없거나 bool이 아니면 거부 (C d_link와 같음, R3)."""
    with pytest.raises(ValueError, match='on_site_confirmed'):
        check_args('close_on_site', args)


@pytest.mark.parametrize('value', [True, False])
def test_close_on_site_accepts_bool(value):
    """true·false 모두 bool이므로 보낸다(false 판단은 C)."""
    args = {'on_site_confirmed': value}
    assert check_args('close_on_site', args) == args


@pytest.mark.parametrize('kind', ['return_unreceived', 'resume', 'recover'])
def test_other_recovery_kinds_take_only_reason(kind):
    """현장 종료 밖 3종은 reason만 받는다. on_site_confirmed도 모르는 인자 (C ARGS)."""
    assert check_args(kind, {'reason': '사유'}) == {'reason': '사유'}
    for bad in ({'on_site_confirmed': True}, {'force': 1}):
        with pytest.raises(ValueError, match='보낼 수 없는 인자'):
            check_args(kind, bad)


def test_reason_rules():
    """reason은 512자 이하 문자열. 빈 사유는 빼고, 숫자·초과는 거부 (C MAX_REASON_CHARS)."""
    assert check_args('recover', {'reason': 'x' * MAX_REASON_CHARS}) == {'reason': 'x' * 512}
    assert check_args('recover', {'reason': ''}) == {}
    for bad in ({'reason': 'x' * 513}, {'reason': 3}, {'reason': '\ud800'}):
        with pytest.raises(ValueError, match='reason'):
            check_args('recover', bad)
    with pytest.raises(ValueError, match='JSON 객체'):
        check_args('recover', ['reason'])


def test_resend_uses_stored_args():
    """다시 보낼 때도 요청에 저장된 args가 실린다 (같은 request_id, 같은 내용)."""
    r = _new(RequestTracker(3.0, 10.0), 'close_on_site', {'on_site_confirmed': True})
    assert request_message(r)['args'] == request_message(r)['args'] == {'on_site_confirmed': True}


# --- R2 단계 ------------------------------------------------------------

def test_no_a_table():
    """recover·close_on_site는 A 단계 없음, 미수령 복귀·재개는 A 목표 (C A_GOAL_KINDS)."""
    assert {'recover', 'close_on_site'} <= NO_A_KINDS
    assert not {'return_unreceived', 'resume'} & NO_A_KINDS


@pytest.mark.parametrize('kind', ['return_unreceived', 'resume'])
def test_a_goal_kinds_wait_for_a(kind):
    """미수령 복귀·재개는 C 수락 → A 확인으로 끝난다."""
    t = RequestTracker(3.0, 10.0)
    r = _new(t, kind)
    _apply(('c', r.request_id, True, '', {}), t)
    assert r.stage == STAGE_C_ACCEPTED
    _apply(('a', r.request_id, True, 'arrived', {}), t, now=5.0)
    assert r.stage == STAGE_A_CONFIRMED


@pytest.mark.parametrize('kind', ['recover', 'close_on_site'])
def test_no_a_kinds_end_at_c(kind):
    """복구 잠금 해제·현장 종료는 C 수락에서 c_done, A 기한이 지나도 그대로."""
    t = RequestTracker(3.0, 10.0)
    r = _new(t, kind)
    _apply(('c', r.request_id, True, '', {}), t)
    t.tick(100.0)
    assert r.stage == STAGE_C_DONE


def test_a_expected_overrides_for_recovery():
    """C가 a_expected를 주면 종류 표보다 그것을 따른다 (R2)."""
    t = RequestTracker(3.0, 10.0)
    rec = _new(t, 'recover')
    res = _new(t, 'resume')
    _apply(('c', rec.request_id, True, '', {'a_expected': True}), t)
    _apply(('c', res.request_id, True, '', {'a_expected': False}), t)
    assert rec.stage == STAGE_C_ACCEPTED and res.stage == STAGE_C_DONE


def test_restart_marks_recovery_kinds_unknown():
    """C 재시작이면 새 종류는 다시 보내지 않고 「C 재시작으로 결과 모름」 (R10)."""
    t = RequestTracker(3.0, 10.0)
    reqs = [_new(t, k) for k in RECOVERY]
    link = FakeLink()
    _apply(('hello', 'run-2', 'mock', True), t, link)
    assert link.resent == []
    assert all(r.stage == STAGE_C_RESTARTED for r in reqs)


def test_same_run_reconnect_resends_recovery_kinds_once():
    """같은 C에 다시 붙으면 답 대기 중인 새 종류도 같은 ID로 한 번 보낸다 (작업 09 R11 ①)."""
    t = RequestTracker(3.0, 10.0)
    reqs = [_new(t, k) for k in RECOVERY]
    link = FakeLink()
    _apply(('hello', 'run-1', 'mock', False), t, link)
    _apply(('hello', 'run-1', 'mock', False), t, link)
    assert link.resent == [r.request_id for r in reqs]


# --- R7·R8 사유 문구 ----------------------------------------------------

NEW_CODES = ('clock_unset', 'no_open_mission', 'not_locked', 'result_pending', 'stop_evidence',
             'robot_not_ready', 'refused_by_controller', 'storage_failure',
             # C 모의 통합(10_cmock)에서 본 not_waiting과 fixed_mission.py의 4종 거부 코드
             'not_waiting', 'operator_required', 'duplicate_request', 'clock_reversed',
             'cancel_required', 'response_timeout_unset', 'evidence_required',
             # 작업 11 R4
             'outcome_unknown',
             # 작업 14 R1
             'estop', 'estop_return', 'estop_active', 'estop_unknown')


def test_new_reason_codes_have_korean_and_old_seven_kept():
    """지시서 R7의 8개 코드에 문구가 있고 기존 7개 문구는 그대로다."""
    assert all(REASON_LABELS[c] and REASON_LABELS[c] != c for c in NEW_CODES)
    assert REASON_LABELS['robot_moving'] == '로봇이 움직이는 중 — 멈춘 뒤 다시 요청'
    assert REASON_LABELS['old_observation'] == '정지 뒤 새 관측 대기 — 잠시 뒤 다시 누르세요'
    # 작업 21: C 요청 문구 d_disconnected 하나가 더해졌다 (test_db_v1에서 문구 확인)
    assert len(REASON_LABELS) == 7 + len(NEW_CODES) + 1


def test_reason_with_suffix_matches_head_and_keeps_original():
    """「not_locked phase=OPERATOR_WAIT」는 앞 단어로 문구를 찾고 원문을 함께 보인다 (R7)."""
    text = reason_label('not_locked phase=OPERATOR_WAIT')
    assert text == '복구 잠금 상태가 아님 (not_locked phase=OPERATOR_WAIT)'
    assert reason_label('odd_code phase=X') == 'odd_code phase=X'   # 모르는 앞 단어는 그대로
    assert reason_label('not_locked') == '복구 잠금 상태가 아님'


def test_rejected_view_keeps_codes():
    """거부 기록에 한국어 문구와 원래 코드(c_reasons)·C 문구가 함께 남는다 (R8)."""
    t = RequestTracker(3.0, 10.0)
    r = _new(t, 'recover')
    _apply(('c', r.request_id, False, 'not_locked',
            {'reasons': ['not_locked'], 'detail': 'refused: not_locked phase=IDLE'}), t)
    v = r.view()
    assert v['stage'] == STAGE_C_REJECTED
    assert v['stage_label'] == '거부: 복구 잠금 상태가 아님'
    assert v['c_reasons'] == ['not_locked'] and v['c_detail'] == 'refused: not_locked phase=IDLE'
    assert reasons_text(['robot_moving', 'x']) == '로봇이 움직이는 중 — 멈춘 뒤 다시 요청, x'


# --- R6 복구 잠금 -------------------------------------------------------

def _mission(status, value):
    return {'mission': {'status': status, 'value': value, 'last_received': WALL}}


def test_recovering_attention_item():
    """state.recovering이 참이면 확인 필요 목록 맨 앞쪽에 「복구 잠금」 항목과 C reason (R6)."""
    shared = _mission('ok', {'mission_id': 'M1', 'recovering': True, 'reason': 'a_lost',
                             'phase': 'RECOVERING', 'assigned_robot': None})
    items = build_attention([], shared, {}, [])
    assert items == [{'kind': 'mission_recovering', 'robot_id': None, 'since': None,
                      'request_id': None, 'mission_id': 'M1', 'phase': 'RECOVERING',
                      'reason': 'a_lost', 'stale': False, 'elapsed_s': None}]


@pytest.mark.parametrize('value', [
    {'mission_id': 'M1'},                         # 필드 없음 → 지어내지 않음
    {'mission_id': 'M1', 'recovering': False},
    {'mission_id': 'M1', 'recovering': 'true'},   # bool 아님
    None,
])
def test_no_recovering_item_without_true_field(value):
    """recovering이 bool 참이 아니면 항목을 만들지 않는다 (R6)."""
    assert build_attention([], _mission('ok', value), {}, []) == []


def test_recovering_item_marks_stale_and_skips_never():
    """C 임무 입력이 단절이면 마지막 값이라고 stale, 수신 전이면 만들지 않는다."""
    stale = build_attention([], _mission('stale', {'recovering': True}), {}, [])
    assert stale[0]['stale'] is True
    assert build_attention([], _mission('never', None), {}, []) == []


# --- R9 모의 연결 -------------------------------------------------------

def _run_mock(kind, args=None):
    link = MockMissionLink('normal', c_delay=0.5, a_delay=1.5)
    t = RequestTracker(3.0, 5.0)
    r = t.new(kind, 'M-MOCK-001', 'D', 0.0, WALL, 'r1', None, args)
    link.submit(r, 0.0)
    events = []
    for step in range(0, 101):
        now = step / 10
        for e in link.poll(now):
            events.append(e[0])
            _apply(e, t, now=now)
        t.tick(now)
    return link, r, events


@pytest.mark.parametrize('kind,state', [('return_unreceived', 'RETURNING'),
                                        ('resume', 'NAVIGATING')])
def test_mock_a_goal_kinds(kind, state):
    """모의: 미수령 복귀·재개는 C 수락 뒤 A 확인 (R9)."""
    link, r, events = _run_mock(kind)
    assert events == ['c', 'a'] and r.stage == STAGE_A_CONFIRMED
    assert link.snapshot()['state'] == state


def test_mock_recover_and_close_end_at_c():
    """모의: 복구 잠금 해제·현장 종료(확인 true)는 C 수락으로 끝 (R9)."""
    for kind, args in (('recover', None), ('close_on_site', {'on_site_confirmed': True})):
        link, r, events = _run_mock(kind, args)
        assert events == ['c'] and r.stage == STAGE_C_DONE
    assert link.snapshot()['state'] == 'CLOSED'


def test_mock_close_without_confirm_rejected():
    """모의: 현장 종료 확인값이 true가 아니면 stop_evidence로 거부 (R9)."""
    link, r, events = _run_mock('close_on_site', {'on_site_confirmed': False})
    assert events == ['c'] and r.stage == STAGE_C_REJECTED
    assert r.c_reasons == ['stop_evidence']
    assert link.snapshot()['state'] == 'PENDING'


def test_outcome_unknown_label_says_state_unknown_and_new_request():
    """작업 11 R4: outcome_unknown은 실행 여부를 모르니 임무 상태를 보고 새로 요청하라는 문구다."""
    text = reason_label('outcome_unknown')
    assert '실행 여부를 모름' in text and '새로 요청' in text
