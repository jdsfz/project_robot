"""모의 C 연결 시험: 모드별 응답 순서와 시각 (ROS 불필요)."""
import pytest

from robot_console.console_state import RequestTracker
from robot_console.mission_link import MockMissionLink

WALL = 1_800_000_000.0


def run(mode, kind='cancel', until=10.0):
    link = MockMissionLink(mode, c_delay=0.5, a_delay=1.5)
    t = RequestTracker(c_reply_timeout=3.0, a_reply_timeout=5.0)
    r = t.new(kind, 'M-MOCK-001', 'D', 0.0, WALL)
    link.submit(r, 0.0)
    events = []
    now = 0.0
    while now <= until:
        for e in link.poll(now):
            events.append((now, e[0]))
            (t.on_c_result if e[0] == 'c' else t.on_a_result)(e[1], e[2], e[3], now, WALL + now)
        t.tick(now)
        now = round(now + 0.1, 1)
    return link, r, events


def test_normal_c_then_a_and_state_changes():
    link, r, events = run('normal')
    assert events == [(0.5, 'c'), (2.0, 'a')]
    assert r.stage == 'a_confirmed'
    assert link.snapshot()['state'] == 'CANCELED'


def test_state_changes_only_on_a_confirm():
    """A 단계가 있는 요청(cancel)은 A 확인이 올 때만 모의 상태를 바꾼다."""
    link = MockMissionLink('normal', c_delay=0.5, a_delay=1.5)
    r = RequestTracker(3.0, 5.0).new('cancel', 'M-MOCK-001', 'D', 0.0, WALL, 'r1')
    link.submit(r, 0.0)
    link.poll(1.0)
    assert link.snapshot()['state'] != 'CANCELED'
    link.poll(2.0)
    assert link.snapshot()['state'] == 'CANCELED'


def test_no_a_kind_changes_on_c_reply_and_sends_no_a():
    """
    A 단계 없는 종류(auto_on)는 C 수락에서 상태를 바꾸고 A 결과를 보내지 않는다.

    작업 09 R10·C 14절 1: 예전에는 auto_on도 A 확인에서 바뀌었으나 C 12-19 구현에 맞춰 바꿈.
    """
    link = MockMissionLink('normal', c_delay=0.5, a_delay=1.5)
    t = RequestTracker(3.0, 5.0)
    r = t.new('auto_on', '', 'D', 0.0, WALL)
    link.submit(r, 0.0)
    events = link.poll(1.0)
    assert [e[0] for e in events] == ['c']
    assert link.snapshot()['auto_mode'] is True
    t.on_c_result(r.request_id, True, '', 1.0, WALL + 1)
    assert link.poll(30.0) == []
    t.tick(30.0)
    assert r.stage == 'c_done'


def test_mock_approve_needs_matching_hold():
    """모의 승인도 hold_id로 대기 항목을 가리키고, 다르면 hold_mismatch로 거부한다 (R8)."""
    link = MockMissionLink('normal', c_delay=0.5, a_delay=1.5, hold_since=WALL)
    hold_id = link.holds()[0]['hold_id']
    t = RequestTracker(3.0, 5.0)
    bad = t.new('approve', '', 'D', 0.0, WALL, None, 'H-OTHER')
    good = t.new('approve', '', 'D', 0.0, WALL, None, hold_id)
    link.submit(bad, 0.0)
    link.submit(good, 0.0)
    events = link.poll(3.0)
    assert ('c', bad.request_id, False, 'hold_mismatch', {'reasons': ['hold_mismatch']}) in events
    assert ('c', good.request_id, True, '') in events
    assert ('a', good.request_id, True, '모의 확인') in events


@pytest.mark.parametrize('mode, stage', [
    ('c_reject', 'c_rejected'),
    ('c_silent', 'no_c_reply'),
    ('a_silent', 'no_a_reply'),
    ('a_fail', 'a_failed'),
])
def test_failure_modes(mode, stage):
    link, r, _ = run(mode)
    assert r.stage == stage
    assert link.snapshot()['state'] == 'PENDING'   # 확인 없는 요청은 상태를 바꾸지 않음


def test_bad_mode():
    with pytest.raises(ValueError):
        MockMissionLink('maybe')
