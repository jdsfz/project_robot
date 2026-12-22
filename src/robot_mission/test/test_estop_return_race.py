"""C-A9 #8: A's canceled and the confirmed stop overtake its emergency stop report.

The lock is immediate; only a report soon after the cancel turns it into the operator
wait. The window (LATE_ESTOP_NS) is C provisional, not agreed with A or D.
"""

from itertools import permutations
import json
import sqlite3

import pytest

from robot_mission.fixed_mission import LATE_ESTOP_NS
from test_estop_return import est, locked, moves, MS, release, resume, returning, waiting
from test_mission_node import Run

WINDOW = min(LATE_ESTOP_NS, 500 * MS)   # the mock freshness is 0.5 s


@pytest.fixture(name='make')
def run_factory(tmp_path):
    """Build bridges like the make fixture of test_estop_return and close them at the end."""
    runs = []

    def factory(*, file=False):
        runs.append(Run(str(tmp_path / 'm.db') if file else ':memory:'))
        return runs[-1]

    yield factory
    for run in runs:
        run.bridge.close()


def overtaken(make, **kw):
    """Return a run whose return A cancelled and stopped, with no emergency stop report yet."""
    r = returning(make, **kw)
    r.reply('canceled')
    r.reply('stopped')
    locked(r)
    return r


def stays_locked(r, reason='return_failed'):
    """Check that the lock survives this and later reports and that no resume passes."""
    before = moves(r)
    est(r, True)
    r.now += 20 * MS
    est(r, True)
    m = r.state
    assert m.recovering and m.reason == reason and m.phase != 'operator_wait'
    release(r)
    ok, message = resume(r)
    assert not ok and 'not_waiting' in message
    assert moves(r) == before


@pytest.mark.parametrize('order', list(permutations(('estop', 'canceled', 'stopped'))))
def test_every_order_of_the_three_reports(make, order):
    """A stop before the cancel result is no evidence: it must be reported again."""
    r = returning(make)
    handover_stop = r.state.stop_ns
    for event in order:
        est(r, True) if event == 'estop' else r.reply(event)
    if order.index('stopped') < order.index('canceled'):
        assert r.state.phase == 'await_stop' and r.state.stop_ns == handover_stop
        est(r, True)
        r.reply('stopped')
    waiting(r)
    assert moves(r) == 2


def test_late_estop_waits_and_one_operator_resume_continues(make):
    r = overtaken(make)
    kinds = r.kinds()
    est(r, True)
    waiting(r)
    assert not resume(r)[0]
    for _ in range(3):
        r.step()
        est(r, True)
    for _ in range(5):
        r.step()
        est(r, False)
    waiting(r)
    assert r.kinds() == kinds            # nothing starts by itself, not even on release
    release(r)
    ok, message = resume(r)
    assert ok, message
    assert moves(r) == 3 and r.state.goal.endswith('/base/1')
    assert not resume(r)[0] and moves(r) == 3
    r.reply('accepted')
    r.reply('success')
    r.reply('stopped')
    assert r.state.phase == 'completed'


def test_late_estop_does_not_switch_auto_back_on(make):
    r = returning(make)
    assert r.bridge.auto_on(r.now, r.mono)[0]
    r.reply('canceled')
    r.reply('stopped')
    locked(r)
    assert not r.bridge.controller.auto['on']
    est(r, True)
    waiting(r)
    r.step()
    assert not r.bridge.controller.auto['on']


def test_repeated_reports_after_the_wait_write_nothing(make):
    r = overtaken(make)
    est(r, True)
    db = r.bridge.controller.db

    def rows():
        return db.execute('SELECT seq,event,snapshot FROM events ORDER BY seq').fetchall()

    before, sent = rows(), list(r.sent)
    assert [e for _, e, _ in before].count('estop_late') == 1
    for _ in range(5):
        r.now += 20 * MS
        est(r, True)
    assert rows() == before and r.sent == sent


@pytest.mark.parametrize('over', [0, 1])
def test_window_counts_from_the_cancel(make, over):
    r = overtaken(make)
    r.reply('stopped')                   # refreshed evidence does not extend the window
    r.now = r.state.result_ns + WINDOW + over
    r.status('heartbeat')              # A is alive: only the window decides
    est(r, True)
    if over:
        stays_locked(r)
    else:
        waiting(r)


def test_window_is_capped_for_a_long_freshness(make):
    """On the A link freshness is 2 s; the window stays LATE_ESTOP_NS."""
    for over in (0, 1):
        r = overtaken(make)
        r.bridge.controller.freshness = 2 * LATE_ESTOP_NS
        r.now = r.state.result_ns + LATE_ESTOP_NS + over
        r.status('heartbeat')              # A is alive: only the window decides
        est(r, True)
        assert (r.state.phase == 'operator_wait') is (not over)


def test_released_report_does_not_lift_the_lock(make):
    r = overtaken(make)
    est(r, False)
    locked(r)


def test_aborted_return_stays_locked(make):
    r = returning(make)
    r.reply('aborted')
    r.reply('stopped')
    locked(r)
    stays_locked(r)


def test_rejected_return_stays_locked(make):
    r = returning(make)
    db = r.bridge.controller.db
    db.execute("UPDATE events SET snapshot=json_set(snapshot,'$.phase','sent') "
               'WHERE seq=(SELECT max(seq) FROM events)')
    r.reply('rejected')
    locked(r)
    stays_locked(r)


def test_missing_stop_stays_locked(make):
    r = returning(make)
    r.reply('canceled')
    while not r.state.recovering:        # no stop report until the stop timeout
        r.step()
        assert r.state.phase in ('await_stop', 'failed')
        assert r.now < r.state.result_ns + 5 * 10**9
    assert r.state.reason == 'stop_timeout'
    est(r, True)
    assert r.state.recovering and r.state.phase == 'await_stop'
    stays_locked(r, 'stop_timeout')


def test_c_restart_inside_the_window_stays_locked(make):
    r = overtaken(make, file=True)
    result_ns = r.state.result_ns
    r.restart()
    assert r.state.recovering
    r.status('heartbeat')
    r.frame()
    r.reply('stopped')
    assert r.now - result_ns < WINDOW
    stays_locked(r)


def test_a_restart_inside_the_window_stays_locked(make):
    r = overtaken(make)
    r.now += 20 * MS
    r.status('heartbeat', session='a2')
    r.now += 20 * MS
    r.status('heartbeat')                # even if the old session shows up again
    stays_locked(r)


def late_estop(r):
    """Report the emergency stop as the bridge does, with its inputs of this moment."""
    command = r.bridge.controller.estop(True, now=r.now, late_inputs=r.bridge.inputs(r.mono))
    assert command is None


def test_silent_a_before_the_next_tick_stays_locked(make):
    """A silent for 600 ms (monotonic) while the ROS clock moved 10 ms: no watch ran yet."""
    r = overtaken(make)
    r.now += 10 * MS
    r.freeze(600 * MS - 10 * MS)
    assert r.now - r.state.result_ns < WINDOW   # by the ROS clock the report is in time
    late_estop(r)
    locked(r)
    r.status('heartbeat')                       # A is back: the chance is spent
    late_estop(r)
    locked(r)
    stays_locked(r)


def test_silent_a_stays_locked_through_the_bridge(make):
    """The same silence through MissionBridge.on_estop, as mission_node calls it."""
    r = overtaken(make)
    r.now += 10 * MS
    r.freeze(600 * MS - 10 * MS)
    est(r, True)
    locked(r)
    r.status('heartbeat')
    stays_locked(r)


def test_late_inputs_of_a_live_a_still_lead_to_the_wait(make):
    r = overtaken(make)
    r.now += 10 * MS
    late_estop(r)
    waiting(r)


def test_late_inputs_do_not_change_an_ordinary_estop(make):
    """A silent A still gets the cancel of a live return: late_inputs only guard the lock."""
    r = returning(make)
    r.now += 10 * MS
    r.freeze(600 * MS)
    command = r.bridge.controller.estop(True, now=r.now, late_inputs=r.bridge.inputs(r.mono))
    assert (command.kind, command.goal) == ('cancel', r.state.goal)
    assert r.state.estop_ns == r.now and not r.state.recovering


def test_operator_cancel_of_the_lock_ends_the_window(make):
    r = overtaken(make)
    r.cancel()
    stays_locked(r)


def test_operator_cancel_before_the_result_closes(make):
    r = returning(make)
    assert r.cancel()[0]
    r.reply('canceled')
    r.reply('stopped')
    est(r, True)
    assert r.state.phase == 'cancelled' and moves(r) == 2


def test_on_site_close_is_not_reopened(make):
    r = overtaken(make)
    c = r.bridge.controller
    assert c.close_on_site('x1', 'op', 'seen', stop_confirmed=True, now=r.now) == []
    est(r, True)
    assert r.state.phase == 'cancelled'


def test_storage_failure_inside_the_window_stays_locked(make):
    r = overtaken(make)
    c = r.bridge.controller
    with pytest.raises(sqlite3.OperationalError):
        with c._transaction(r.now):
            raise sqlite3.OperationalError('disk I/O error')
    stays_locked(r, 'storage_failure')


def test_clock_reversal_inside_the_window_stays_locked(make):
    r = overtaken(make)
    r.now -= 10 * MS
    est(r, True)
    assert r.state.recovering
    r.now += 50 * MS
    est(r, True)
    assert r.state.recovering and r.state.phase != 'operator_wait'
    assert not resume(r)[0] and moves(r) == 2


def test_late_estop_on_a_resumed_return(make):
    """The same race again on <mission>/base/1; the old window is spent."""
    r = overtaken(make)
    est(r, True)
    release(r)
    assert resume(r)[0]
    r.reply('accepted')
    r.reply('canceled')
    r.reply('stopped')
    locked(r)
    est(r, True)
    waiting(r)
    snapshot = json.loads(r.bridge.controller.db.execute(
        'SELECT snapshot FROM events ORDER BY seq DESC LIMIT 1').fetchone()[0])
    assert snapshot['return_seq'] == 1 and moves(r) == 3
