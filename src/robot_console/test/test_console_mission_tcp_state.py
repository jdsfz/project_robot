"""작업 09 요청 기록·입력 상태 변경 시험 (ROS·소켓 불필요, 가상 시계)."""
import pytest
from robot_console.console_state import (
    apply_link_event, AutoOffWatch, build_attention, InputMonitor, LINK_NEVER, LINK_OK,
    LINK_STALE, RequestTracker, STAGE_A_CONFIRMED, STAGE_A_ENDED_EARLY, STAGE_A_FAILED,
    STAGE_C_ACCEPTED, STAGE_C_DONE, STAGE_C_REJECTED, STAGE_C_RESTARTED, STAGE_NO_A_REPLY,
    STAGE_NO_C_REPLY, STAGE_NOT_SENT, STAGE_REQUESTED)

WALL = 1_800_000_000.0


class FakeLink:
    """resend만 기록하는 연결부 대역."""

    def __init__(self, connected=True):
        self.connected = connected
        self.resent = []

    def resend(self, req):
        """연결돼 있으면 다시 보낸 요청 ID를 기록한다."""
        if self.connected:
            self.resent.append(req.request_id)
        return self.connected


def _apply(event, tracker, link=None, shared=None, now=1.0):
    seen = []
    logs = apply_link_event(event, tracker, link or FakeLink(), now, WALL + now,
                            lambda v, n, w: seen.append(v), shared or InputMonitor({}))
    return logs, seen


# --- R6 입력 상태 -------------------------------------------------------

def test_lost_makes_stale_until_next_receive():
    """소켓이 끊기면 기한 안이어도 바로 단절, 다음 수신까지 유지 (R6)."""
    mon = InputMonitor({'mission': ('C 임무', 5.0)})
    mon.received('mission', 10.0, WALL, {'state': 'IDLE'})
    mon.lost('mission')
    assert mon.status('mission', 10.1) == LINK_STALE
    assert mon.view(10.1)['mission']['value'] == {'state': 'IDLE'}   # 마지막 값·시각은 남김
    mon.received('mission', 11.0, WALL + 1, {'state': 'IDLE'})
    assert mon.status('mission', 11.0) == LINK_OK


def test_lost_before_any_receive_stays_never():
    """한 번도 받지 않은 입력은 끊겨도 「수신 전」이다."""
    mon = InputMonitor({'mission': ('C 임무', 5.0)})
    mon.lost('mission')
    assert mon.status('mission', 1.0) == LINK_NEVER


def test_state_event_calls_state_handler_and_lost_marks_shared():
    """C 상태 사건은 수신 처리로, 끊김 사건은 C 임무 입력 단절로 간다."""
    t = RequestTracker(3.0, 10.0)
    mon = InputMonitor({'mission': ('C 임무', 5.0)})
    mon.received('mission', 0.5, WALL, {})
    _, seen = _apply(('state', {'state': 'IDLE'}), t, shared=mon)
    assert seen == [{'state': 'IDLE'}]
    _apply(('lost', '끊김'), t, shared=mon)
    assert mon.status('mission', 1.0) == LINK_STALE


# --- R9·R10·R12 단계 ------------------------------------------------------

def test_approve_c_then_a_with_reasons_kept():
    """approve: C 수락 → A 확인. reasons·detail을 요청 기록에 남긴다 (R9)."""
    t = RequestTracker(3.0, 10.0)
    r = t.new('approve', '', 'D', 0.0, WALL, None, 'H-1')
    _apply(('c', r.request_id, True, '', {'reasons': [], 'detail': '배정 r1'}), t)
    assert r.stage == STAGE_C_ACCEPTED and r.c_detail == '배정 r1'
    _apply(('a', r.request_id, True, 'arrived', {'cause': ''}), t, now=5.0)
    assert r.stage == STAGE_A_CONFIRMED
    assert r.view()['hold_id'] == 'H-1'


def test_reject_reason_labels_only_seven_codes():
    """거부 사유 7개만 한국어 문구, 나머지는 코드 그대로 (R12, D 답 2절 7번)."""
    t = RequestTracker(3.0, 10.0)
    r = t.new('approve', '', 'D', 0.0, WALL, None, 'H-1')
    _apply(('c', r.request_id, False, 'hold_mismatch,odd_code',
            {'reasons': ['hold_mismatch', 'odd_code']}), t)
    assert r.stage == STAGE_C_REJECTED and r.c_reasons == ['hold_mismatch', 'odd_code']
    label = r.view()['stage_label']
    assert '승인 대기 항목이 바뀜' in label and 'odd_code' in label


@pytest.mark.parametrize('kind', ['pickup', 'auto_on', 'auto_off'])
def test_no_a_kinds_end_at_c_and_never_time_out(kind):
    """A 단계 없는 종류는 C 수락에서 끝나고 A 기한이 지나도 바뀌지 않는다 (R10)."""
    t = RequestTracker(3.0, 10.0)
    r = t.new(kind, 'M1', 'D', 0.0, WALL, 'r1' if kind == 'pickup' else None)
    _apply(('c', r.request_id, True, '', {}), t)
    t.tick(100.0)
    assert r.stage == STAGE_C_DONE
    assert '로봇 단계 없음' in r.view()['stage_label']
    assert not _apply(('a', r.request_id, True, 'x', {}), t)[0] and r.stage == STAGE_C_DONE


def test_a_expected_field_overrides_kind_table():
    """C가 a_expected를 주면 종류 표보다 그것을 따른다 (R10)."""
    t = RequestTracker(3.0, 10.0)
    r1 = t.new('pickup', 'M1', 'D', 0.0, WALL, 'r1')
    r2 = t.new('cancel', 'M1', 'D', 0.0, WALL, 'r1')
    _apply(('c', r1.request_id, True, '', {'a_expected': True}), t)
    _apply(('c', r2.request_id, True, '', {'a_expected': False}), t)
    assert r1.stage == STAGE_C_ACCEPTED and r2.stage == STAGE_C_DONE


def test_a_fail_and_no_a_result():
    """A 실패는 실패로, no_a_result는 실패로 바꾸지 않고 확인 안 됨 + cause (C 13절 #3)."""
    t = RequestTracker(3.0, 10.0)
    fail = t.new('approve', '', 'D', 0.0, WALL, None, 'H-1')
    none = t.new('approve', '', 'D', 0.0, WALL, None, 'H-2')
    for r in (fail, none):
        _apply(('c', r.request_id, True, '', {}), t)
    _apply(('a', fail.request_id, False, 'aborted', {}), t)
    _apply(('a', none.request_id, False, 'no_a_result', {'cause': 'mission_closed'}), t)
    assert fail.stage == STAGE_A_FAILED
    assert none.stage == STAGE_NO_A_REPLY and none.a_ok is None
    assert 'mission_closed' in none.view()['stage_label']


def test_cancel_labels():
    """취소 A 확인은 「A 취소 완료」(정지 확인 아님), goal_ended_rejected는 실패 아님 (R12)."""
    t = RequestTracker(3.0, 10.0)
    ok = t.new('cancel', 'M1', 'D', 0.0, WALL, 'r1')
    early = t.new('cancel', 'M1', 'D', 0.0, WALL, 'r1')
    for r in (ok, early):
        _apply(('c', r.request_id, True, '', {}), t)
    _apply(('a', ok.request_id, True, 'canceled', {}), t)
    _apply(('a', early.request_id, False, 'goal_ended_rejected', {}), t)
    assert '로봇 취소 완료' in ok.view()['stage_label']
    assert '정지 확인 아님' in ok.view()['stage_label']
    assert early.stage == STAGE_A_ENDED_EARLY


def test_error_with_request_id_is_c_reject():
    """request_id가 있는 C 오류는 그 요청의 C 거부, 사유는 오류 코드 (R12)."""
    t = RequestTracker(3.0, 10.0)
    r = t.new('cancel', 'M1', 'D', 0.0, WALL, 'r1')
    _apply(('c', r.request_id, False, 'missing_field',
            {'reasons': ['missing_field'], 'detail': 'mission_id', 'error': True}), t)
    assert r.stage == STAGE_C_REJECTED and 'missing_field' in r.view()['stage_label']


def test_shutting_down_label():
    """shutting_down 거부는 「C 종료 중」이다."""
    t = RequestTracker(3.0, 10.0)
    r = t.new('cancel', 'M1', 'D', 0.0, WALL, 'r1')
    _apply(('c', r.request_id, False, 'shutting_down', {'reasons': ['shutting_down']}), t)
    assert '임무 서버 종료 중' in r.view()['stage_label']


def test_late_c_reply_after_unconfirmed_is_kept_with_late_mark():
    """확인 안 됨 뒤 늦게 온 C 응답은 반영하되 늦었다고 남긴다."""
    t = RequestTracker(3.0, 10.0)
    r = t.new('cancel', 'M1', 'D', 0.0, WALL, 'r1')
    t.tick(3.5)
    assert r.stage == STAGE_NO_C_REPLY
    _apply(('c', r.request_id, True, '', {}), t, now=4.0)
    assert r.stage == STAGE_C_ACCEPTED and r.late == ['c']


def test_not_sent_and_restarted_ignore_replies():
    """보내지 않은 요청·C 재시작으로 끝낸 요청에는 응답을 반영하지 않는다."""
    t = RequestTracker(3.0, 10.0)
    a = t.new('cancel', 'M1', 'D', 0.0, WALL, 'r1')
    b = t.new('cancel', 'M1', 'D', 0.0, WALL, 'r1')
    t.not_sent(a.request_id)
    t.c_restarted(b.request_id)
    for r in (a, b):
        _apply(('c', r.request_id, True, '', {}), t)
    assert a.stage == STAGE_NOT_SENT and b.stage == STAGE_C_RESTARTED
    assert '임무 서버 연결 없음' in a.view()['stage_label']
    t.tick(100.0)
    assert a.stage == STAGE_NOT_SENT and b.stage == STAGE_C_RESTARTED


# --- R11 재전송 ---------------------------------------------------------

def _pending_set(t):
    waiting_c = t.new('approve', '', 'D', 0.0, WALL, None, 'H-1')
    waiting_a = t.new('cancel', 'M1', 'D', 0.0, WALL, 'r1')
    unconfirmed = t.new('pickup', 'M1', 'D', 0.0, WALL, 'r1')
    done = t.new('approve', '', 'D', 0.0, WALL, None, 'H-2')
    _apply(('c', waiting_a.request_id, True, '', {}), t)
    _apply(('c', done.request_id, False, 'robot_moving', {}), t)
    t.tick(2.0)
    unconfirmed.stage = STAGE_NO_C_REPLY   # 「확인 안 됨」이 된 요청
    return waiting_c, waiting_a, unconfirmed, done


def test_resend_same_run_once():
    """같은 C에 다시 붙으면 C 답 대기·A 결과 대기 요청만 같은 ID로 한 번 보낸다 (R11 ①)."""
    t = RequestTracker(3.0, 10.0)
    waiting_c, waiting_a, unconfirmed, done = _pending_set(t)
    link = FakeLink()
    _apply(('hello', 'run-1', 'mock', False), t, link)
    assert link.resent == [waiting_c.request_id, waiting_a.request_id]
    _apply(('hello', 'run-1', 'mock', False), t, link)   # 또 끊겼다 붙어도 두 번째는 없음
    assert link.resent == [waiting_c.request_id, waiting_a.request_id]
    assert waiting_c.stage == STAGE_REQUESTED and unconfirmed.stage == STAGE_NO_C_REPLY


def test_restart_resends_only_cancel():
    """C 재시작이면 cancel만 다시 보내고 approve는 「C 재시작으로 결과 모름」 (R11 ②)."""
    t = RequestTracker(3.0, 10.0)
    waiting_c, waiting_a, unconfirmed, done = _pending_set(t)
    link = FakeLink()
    logs, _ = _apply(('hello', 'run-2', 'mock', True), t, link)
    assert link.resent == [waiting_a.request_id]
    assert waiting_c.stage == STAGE_C_RESTARTED
    assert done.stage == STAGE_C_REJECTED
    assert any('C 재시작' in text for _, text in logs)


def test_resend_failure_does_not_mark_resent():
    """다시 보내기가 실패하면(연결 없음) 보낸 것으로 치지 않는다."""
    t = RequestTracker(3.0, 10.0)
    r = t.new('cancel', 'M1', 'D', 0.0, WALL, 'r1')
    _apply(('hello', 'run-1', 'mock', False), t, FakeLink(connected=False))
    assert r.resent is False


# --- R7 holds -----------------------------------------------------------

def test_attention_handles_holds_not_provided():
    """holds가 None(C 제공 안 됨)이어도 주의 목록을 만든다."""
    assert build_attention([], {}, {}, None) == build_attention([], {}, {}, [])


# --- R14 자동 모드 ------------------------------------------------------

def test_auto_off_without_request_is_noticed():
    """자동 모드가 요청 없이 참→거짓이면 알림과 사유를 남기고, 다시 켜지면 지운다 (R14)."""
    w = AutoOffWatch()
    t = RequestTracker(3.0, 10.0)
    w.observe(True, [], WALL, t.auto_off_since)
    w.observe(False, ['estop'], WALL + 5, t.auto_off_since)
    assert w.event == {'wall': WALL + 5, 'reasons': ['estop']}
    w.observe(True, [], WALL + 9, t.auto_off_since)
    assert w.event is None


def test_auto_off_after_request_is_not_noticed():
    """D가 끄기를 요청한 뒤 꺼지면 알림이 없다. 판단할 수 없는 값은 무시한다."""
    w = AutoOffWatch()
    t = RequestTracker(3.0, 10.0)
    w.observe(True, [], WALL, t.auto_off_since)
    t.new('auto_off', '', 'D', 1.0, WALL + 1)
    w.observe(None, [], WALL + 2, t.auto_off_since)
    w.observe(False, ['operator'], WALL + 3, t.auto_off_since)
    assert w.event is None


def test_auto_off_rejected_request_still_noticed():
    """C가 거부한 끄기 요청은 끈 요청으로 치지 않는다."""
    w = AutoOffWatch()
    t = RequestTracker(3.0, 10.0)
    w.observe(True, [], WALL, t.auto_off_since)
    r = t.new('auto_off', '', 'D', 1.0, WALL + 1)
    t.on_c_result(r.request_id, False, 'x', 1.5, WALL + 1.5)
    w.observe(False, [], WALL + 3, t.auto_off_since)
    assert w.event is not None
