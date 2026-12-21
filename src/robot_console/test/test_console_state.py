"""관제 화면 상태 시험: 입력 단절 판정과 요청 3단계 (ROS 불필요)."""
import pytest

from robot_console.console_state import (
    InputMonitor, LINK_NEVER, LINK_OK, LINK_STALE, RequestTracker,
    STAGE_A_CONFIRMED, STAGE_A_FAILED, STAGE_C_ACCEPTED, STAGE_C_REJECTED,
    STAGE_NO_A_REPLY, STAGE_NO_C_REPLY, STAGE_REQUESTED)

WALL = 1_800_000_000.0


def test_input_never_then_ok_then_stale():
    mon = InputMonitor({'odom': ('위치', 1.0)})
    assert mon.status('odom', 0.0) == LINK_NEVER
    mon.received('odom', 10.0, WALL, {'x': 1})
    assert mon.status('odom', 10.5) == LINK_OK
    assert mon.status('odom', 11.0) == LINK_OK        # 기한과 같으면 아직 정상
    assert mon.status('odom', 11.01) == LINK_STALE


def test_stale_input_keeps_last_value_and_time():
    mon = InputMonitor({'odom': ('위치', 1.0)})
    mon.received('odom', 10.0, WALL, {'x': 1})
    view = mon.view(15.0)['odom']
    assert view['status'] == LINK_STALE
    assert view['status_label'] == '단절'
    assert view['value'] == {'x': 1}
    assert view['last_received'] == WALL
    assert view['age_s'] == 5.0


def test_never_received_has_no_age():
    view = InputMonitor({'map': ('지도', 10.0)}).view(5.0)['map']
    assert view['status_label'] == '수신 전'
    assert view['age_s'] is None and view['last_received'] is None


def tracker():
    return RequestTracker(c_reply_timeout=3.0, a_reply_timeout=10.0)


def test_normal_three_stages():
    t = tracker()
    r = t.new('cancel', 'M1', 'D', 0.0, WALL)
    assert r.stage == STAGE_REQUESTED
    assert r.view()['stage_label'] == '취소 요청함'
    assert t.on_c_result(r.request_id, True, '', 1.0, WALL + 1)
    assert r.stage == STAGE_C_ACCEPTED
    assert r.view()['stage_label'] == '취소 처리 중'
    assert not r.view()['final']
    assert t.on_a_result(r.request_id, True, '정지 확인', 2.0, WALL + 2)
    assert r.stage == STAGE_A_CONFIRMED
    assert r.view()['final']


def test_c_reject_is_final_with_reason_and_ignores_a():
    t = tracker()
    r = t.new('approve', 'M1', 'D', 0.0, WALL)
    t.on_c_result(r.request_id, False, '대상 만료', 1.0, WALL)
    assert r.stage == STAGE_C_REJECTED
    assert r.view()['stage_label'] == '거부: 대상 만료'
    assert not t.on_a_result(r.request_id, True, '', 2.0, WALL)   # 거부된 요청에 A 결과 없음
    assert r.stage == STAGE_C_REJECTED


def test_a_result_before_c_is_ignored():
    """A 확인은 C 수락 뒤에만 인정한다. 요청만으로 완료가 되지 않는다."""
    t = tracker()
    r = t.new('cancel', 'M1', 'D', 0.0, WALL)
    assert not t.on_a_result(r.request_id, True, '', 0.5, WALL)
    assert r.stage == STAGE_REQUESTED


def test_no_c_reply_becomes_unconfirmed():
    t = tracker()
    r = t.new('cancel', 'M1', 'D', 0.0, WALL)
    t.tick(3.0)
    assert r.stage == STAGE_REQUESTED
    t.tick(3.1)
    assert r.stage == STAGE_NO_C_REPLY
    assert r.view()['stage_label'] == '확인 안 됨 (임무 서버 무응답)'
    assert not r.view()['final']


def test_no_a_reply_timer_starts_at_c_accept():
    t = tracker()
    r = t.new('cancel', 'M1', 'D', 0.0, WALL)
    t.on_c_result(r.request_id, True, '', 2.0, WALL)
    t.tick(11.9)                      # 요청 기준 11.9초지만 C 수락 기준 9.9초
    assert r.stage == STAGE_C_ACCEPTED
    t.tick(12.1)
    assert r.stage == STAGE_NO_A_REPLY
    assert r.view()['stage_label'] == '확인 안 됨 (로봇 무응답)'


def test_late_reply_is_shown_and_marked():
    t = tracker()
    r = t.new('cancel', 'M1', 'D', 0.0, WALL)
    t.on_c_result(r.request_id, True, '', 1.0, WALL)
    t.tick(20.0)
    assert r.stage == STAGE_NO_A_REPLY
    assert t.on_a_result(r.request_id, True, '정지 확인', 21.0, WALL)
    assert r.stage == STAGE_A_CONFIRMED
    assert r.view()['late'] == ['a']


def test_a_failure_is_final():
    t = tracker()
    r = t.new('cancel', 'M1', 'D', 0.0, WALL)
    t.on_c_result(r.request_id, True, '', 1.0, WALL)
    t.on_a_result(r.request_id, False, '정지 미확인', 2.0, WALL)
    assert r.stage == STAGE_A_FAILED
    assert r.view()['stage_label'] == '취소 실패: 정지 미확인'


def test_duplicate_replies_are_ignored():
    t = tracker()
    r = t.new('cancel', 'M1', 'D', 0.0, WALL)
    t.on_c_result(r.request_id, True, '', 1.0, WALL)
    assert not t.on_c_result(r.request_id, False, '중복', 1.1, WALL)
    t.on_a_result(r.request_id, True, '', 2.0, WALL)
    assert not t.on_a_result(r.request_id, False, '중복', 2.1, WALL)
    assert r.stage == STAGE_A_CONFIRMED


def test_unknown_request_and_kind():
    t = tracker()
    assert not t.on_c_result('nope', True, '', 0.0, WALL)
    with pytest.raises(ValueError):
        t.new('estop', 'M1', 'D', 0.0, WALL)


def test_ids_unique_newest_first_and_bounded():
    t = RequestTracker(3.0, 10.0, keep=3)
    ids = [t.new('auto_off', '', 'D', float(i), WALL).request_id for i in range(5)]
    assert len(set(ids)) == 5
    assert [r['request_id'] for r in t.view()] == ids[:1:-1]
    t.tick(100.0)   # 버린 요청의 기한 기록이 남아 오류를 내지 않아야 함
