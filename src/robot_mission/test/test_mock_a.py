"""Pure tests for the rehearsal mock of part A (no ROS needed)."""

import json

import pytest

from robot_mission.mock_a import CLOCK_START_NS, DemoClock, MockA, parse_command

MS = 1_000_000
T0 = 100_000 * MS
GOAL = 'm1/handover'


def cmd(kind='move', goal=GOAL, session='s1', **extra):
    return json.dumps({'kind': kind, 'goal': goal, 'session': session,
                       'point': 'handover', 'mission_id': 'm1', 'observation_id': 'o1', **extra})


def mock(travel=1.0, **kw):
    return MockA(travel, session='s1', **kw)


def events(out):
    return [e['event'] for e in out if e['event'] != 'heartbeat']


def run(a, start, stop):
    out = []
    for now in range(start, stop, 100 * MS):
        out += [e for e in a.tick(now) if e['event'] != 'heartbeat']
    return out


def test_heartbeat_every_tick_with_empty_goal():
    a = mock()
    for now in (T0, T0 + 100 * MS):
        assert a.tick(now) == [
            {'event': 'heartbeat', 'session': 's1', 'goal': '', 'stamp_ns': now}]


def test_session_is_unique_per_instance():
    assert MockA().session != MockA().session


def test_no_output_before_the_clock_starts():
    a = mock()
    assert a.tick(0) == [] and a.command(cmd(), 0) == []
    assert a.goals == {}


def test_accepted_success_then_stopped_strictly_later():
    a = mock()
    accepted, = a.command(cmd(), T0)
    out = [accepted] + run(a, T0 + 100 * MS, T0 + 1300 * MS)
    assert events(out)[:3] == ['accepted', 'success', 'stopped']
    assert out[1]['stamp_ns'] == T0 + 1000 * MS
    assert out[0]['stamp_ns'] < out[1]['stamp_ns'] < out[2]['stamp_ns']
    assert {e['goal'] for e in out} == {GOAL}


def test_zero_travel_still_separates_every_stamp():
    a = mock(0.0)
    assert events(a.command(cmd(), T0)) == ['accepted']
    assert events(a.tick(T0)) == []
    assert events(a.tick(T0 + 1)) == ['success']
    assert events(a.tick(T0 + 1)) == []
    assert events(a.tick(T0 + 2)) == ['stopped']


def test_stopped_repeats_with_fresh_stamps_while_idle():
    a = mock(0.0)
    a.command(cmd(), T0)
    a.tick(T0 + MS)
    stamps = [e['stamp_ns'] for e in run(a, T0 + 100 * MS, T0 + 600 * MS)]
    assert len(stamps) == 5 and stamps == sorted(set(stamps))


@pytest.mark.parametrize('when', [50 * MS, 1500 * MS])
def test_cancel_before_success_is_published_gives_canceled_then_stopped(when):
    a = mock()
    a.command(cmd(), T0)
    assert a.command(cmd('cancel'), T0 + when) == []
    out = run(a, T0 + when + MS, T0 + when + 250 * MS)
    assert events(out)[:2] == ['canceled', 'stopped']
    assert out[0]['stamp_ns'] < out[1]['stamp_ns']
    assert 'success' not in events(run(a, T0 + 3000 * MS, T0 + 4000 * MS))


def test_cancel_after_success_does_not_change_the_result():
    a = mock(0.0)
    a.command(cmd(), T0)
    assert events(a.tick(T0 + MS)) == ['success']
    assert a.command(cmd('cancel'), T0 + 2 * MS) == []
    assert events(a.tick(T0 + 3 * MS)) == ['stopped']


def test_duplicate_move_is_executed_once():
    a = mock()
    a.command(cmd(), T0)
    assert a.command(cmd(), T0 + 500 * MS) == []
    out = run(a, T0 + 600 * MS, T0 + 2000 * MS)
    assert events(out).count('success') == 1
    assert a.command(cmd(), T0 + 3000 * MS) == []
    assert a.active is None


def test_duplicate_cancel_gives_one_result():
    a = mock()
    a.command(cmd(), T0)
    a.command(cmd('cancel'), T0 + MS)
    a.command(cmd('cancel'), T0 + 2 * MS)
    out = run(a, T0 + 100 * MS, T0 + 800 * MS)
    out += a.command(cmd('cancel'), T0 + 900 * MS)
    assert events(out).count('canceled') == 1


def test_cancel_that_overtakes_its_move_prevents_the_move():
    a = mock()
    assert events(a.command(cmd('cancel'), T0)) == ['canceled']
    assert a.command(cmd(), T0 + MS) == []
    assert events(run(a, T0 + 100 * MS, T0 + 2000 * MS)) == []


def test_second_goal_is_rejected_while_one_is_active():
    a = mock()
    a.command(cmd(), T0)
    assert events(a.command(cmd(goal='m2/handover'), T0 + MS)) == ['rejected']
    out = run(a, T0 + 100 * MS, T0 + 2000 * MS)
    assert {e['goal'] for e in out} == {GOAL}


def test_next_goal_ends_the_previous_stop_evidence():
    a = mock(0.5)
    a.command(cmd(), T0)
    run(a, T0 + 100 * MS, T0 + 900 * MS)
    a.command(cmd(goal='m1/base'), T0 + 900 * MS)
    assert events(a.tick(T0 + 1000 * MS)) == []
    out = run(a, T0 + 1100 * MS, T0 + 1700 * MS)
    assert events(out)[:2] == ['success', 'stopped']
    assert {e['goal'] for e in out} == {'m1/base'}


@pytest.mark.parametrize('kind', ['move', 'cancel'])
def test_stale_session_is_rejected_under_the_current_session(kind):
    a = mock()
    a.command(cmd(), T0)
    out, = a.command(cmd(kind, session='old'), T0 + MS)
    assert (out['event'], out['session']) == ('rejected', 's1')
    assert a.goals == {GOAL: 'active'}


@pytest.mark.parametrize('text', [
    '', 'not json', 'null', '[]', '1', '{}', '[' * 3000, None,
    cmd('stop'), cmd(kind=['move']), cmd(goal=''), cmd(goal=3), cmd(session=None),
    cmd(pad='x' * 5000), cmd(goal='g\ud800'), cmd(session='s1\n'),
])
def test_malformed_command_changes_nothing(text):
    a = mock()
    assert parse_command(text) is None
    assert a.command(text, T0) == []
    assert a.goals == {} and a.active is None


def test_goal_memory_is_bounded():
    a = mock(0.0, max_goals=2)
    for n in range(2):
        a.command(cmd(goal=f'g{n}'), T0 + n * 10 * MS)
        a.tick(T0 + n * 10 * MS + MS)
    assert events(a.command(cmd(goal='g2'), T0 + 100 * MS)) == ['rejected']
    assert a.command(cmd('cancel', goal='g3'), T0 + 101 * MS) == []
    assert len(a.goals) == 2


@pytest.mark.parametrize('value', [-1.0, float('nan'), float('inf'), True, '1'])
def test_invalid_travel_time(value):
    with pytest.raises(ValueError):
        MockA(value)


def test_demo_clock_starts_at_100_s_and_follows_the_monotonic_source_only():
    source = iter([5_000, 5_000, 7_000, 6_000, 9_000_005_000])  # the first reading is the base
    clock = DemoClock(lambda: next(source))
    assert clock.now_ns() == CLOCK_START_NS
    assert clock.now_ns() == CLOCK_START_NS + 2_000
    assert clock.now_ns() == CLOCK_START_NS + 1_000
    assert clock.now_ns() == CLOCK_START_NS + 9_000_000_000


def test_demo_clock_ignores_wall_clock_steps(monkeypatch):
    import time
    clock = DemoClock()
    first = clock.now_ns()
    real = time.time_ns
    monkeypatch.setattr(time, 'time_ns', lambda: real() + 1_630_000_000)
    monkeypatch.setattr(time, 'time', lambda: real() / 1e9 + 1.63)
    second = clock.now_ns()
    assert 0 <= second - first < 1_000_000_000
