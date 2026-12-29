"""p0_estop_checks 의 시험: 실제 C 임무 제어기, 가짜 A·시계. ROS·네트워크를 쓰지 않는다."""

from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))

import p0_estop_checks as checks  # noqa: E402,I100


@pytest.fixture
def closing():
    """시험이 끝나면 C 의 DB 를 닫는다."""
    robots = []
    yield lambda r: robots.append(r) or r
    for r in robots:
        r.bridge.close()


@pytest.mark.parametrize('phase,link,order,auto', checks.CASES)
def test_no_new_goal_after_an_estop_and_a_reconnection(tmp_path, closing, phase, link, order,
                                                       auto):
    r, problems = checks.run_case(phase, link, order, auto, str(tmp_path / 'm.db'))
    closing(r)
    assert problems == []
    m = r.state
    if link == 'c_restart':
        assert m.recovering and m.reason == 'restart'
    elif link.startswith('a_') and phase != 'receipt' and order == 'late_cancel':
        assert m.recovering and m.reason == 'robot_state_lost'
    elif phase == 'approach' and link in ('internet', 'cctv'):
        assert (m.phase, m.recovering) == ('operator_wait', False)
    elif phase == 'returning' and link in ('internet', 'cctv'):
        assert (m.phase, m.reason, m.recovering) == ('operator_wait', 'estop_return', False)


@pytest.mark.parametrize('phase', ['approach', 'receipt'])
@pytest.mark.parametrize('link', ['internet', 'cctv'])
def test_control_without_an_estop_the_same_loss_does_return(closing, phase, link):
    """대조군: 비상 정지가 없으면 같은 끊김에서 복귀 목표가 하나 나간다."""
    r = closing(checks.start(phase))
    goal, live = r.state.goal, r.state.live
    r.block[2] = link + '_lost'
    r.cycle(camera=link != 'cctv')
    checks.finish_goal(r, goal, live)
    checks.down(r, link)
    assert r.moves() == ['handover', 'base'] and r.state.unreceived


@pytest.mark.parametrize('phase', ['approach', 'returning'])
def test_control_one_operator_resume_sends_exactly_one_goal(closing, phase):
    """대조군: 같은 대기 상태에서 운영자가 재개하면 새 ID 의 목표가 하나만 나간다."""
    r = closing(checks.start(phase))
    goal, before = r.state.goal, r.moves()
    r.estop = True
    r.cycle()
    checks.finish_goal(r, goal, True)
    ok, message = r.bridge.resume(r.now, r.mono)
    assert not ok and 'estop_active' in message
    r.estop = False
    checks.quiet(r, goal)
    assert r.moves() == before
    ok, message = r.bridge.resume(r.now, r.mono)
    assert ok, message
    for _ in range(5):
        r.cycle()
    assert r.moves() == before + [r.state.point] and r.state.goal != goal


def test_operator_cancel_after_the_estop_is_not_followed_by_an_idle_return(closing):
    r = closing(checks.start('approach'))
    goal = r.state.goal
    r.estop = True
    r.cycle()
    checks.finish_goal(r, goal, True)
    r.estop = False
    r.cycle()
    assert r.cancel()[0] and r.state.phase == 'cancelled'
    for link in ('internet', 'cctv'):
        checks.down(r, link)
        checks.up(r, link)
        checks.quiet(r, goal)
    assert r.moves() == ['handover'] and r.state.phase == 'cancelled'


def test_the_check_notices_a_controller_that_misses_the_estop(tmp_path, closing, monkeypatch):
    """점검이 헛돌지 않는지: C 가 비상 정지 보고를 놓치면 새 목표를 잡아내야 한다."""
    real = checks.Robot.make

    def deaf(self, once):
        bridge = real(self, once)
        report = bridge.on_estop
        bridge.on_estop = lambda active, now, mono: report(False, now, mono)
        return bridge

    monkeypatch.setattr(checks.Robot, 'make', deaf)
    r, problems = checks.run_case('approach', 'internet', 'estop_first', False,
                                  str(tmp_path / 'm.db'))
    closing(r)
    assert any('새 목표' in p for p in problems)
