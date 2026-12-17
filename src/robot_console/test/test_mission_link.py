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
    link = MockMissionLink('normal', c_delay=0.5, a_delay=1.5)
    r = RequestTracker(3.0, 5.0).new('auto_on', '', 'D', 0.0, WALL)
    link.submit(r, 0.0)
    link.poll(1.0)
    assert link.snapshot()['auto_mode'] is False
    link.poll(2.0)
    assert link.snapshot()['auto_mode'] is True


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
