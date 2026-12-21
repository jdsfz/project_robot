"""
SQLite hot paths of the C mission (12-21): fewer reads, same decisions.

- A commit keeps the snapshot it wrote (no second read); Controller.current() returns it.
- A repeated e-stop-on report on a state Controller.estop left untouched costs one read,
  no write transaction. Clock, storage alarm, lock with auto on, a new e-stop period and
  any change of the stored state (also by another connection) still reach the Controller.
Benchmark of the same workloads before and after: test/C/bench_db.py.
"""

import json
import sqlite3

import pytest

from test_mission_node import _receipt, Run

MS = 1_000_000


@pytest.fixture
def make(tmp_path):
    runs = []

    def factory(*, file=False):
        runs.append(Run(str(tmp_path / f'm{len(runs)}.db') if file else ':memory:'))
        return runs[-1]

    yield factory
    for run in runs:
        run.bridge.close()


class Trace:
    def __init__(self, db):
        self.sql = []
        db.set_trace_callback(self.sql.append)

    def begins(self):
        return sum(s.startswith('BEGIN') for s in self.sql)

    def clear(self):
        self.sql.clear()


def est(r, active):
    r.bridge.on_estop(active, r.now, r.mono)


def returning(make, *, file=False):
    r = make(file=file)
    r.step()
    assert r.approve()[0]
    r.reply('accepted')
    _receipt(r)
    est(r, False)
    assert r.bridge.receive(r.now, r.mono)[0]
    r.reply('accepted')
    return r


def estop_wait(make, *, file=False):
    r = returning(make, file=file)
    est(r, True)
    r.reply('canceled')
    r.reply('stopped')
    assert r.state.phase == 'operator_wait' and r.state.reason == 'estop_return'
    return r


# ---------------------------------------------------------------- commit snapshot
def test_known_matches_the_database_after_every_step(make):
    r = make(file=True)
    c = r.bridge.controller

    def check():
        assert c._known == c.state
        assert c.current() == c.state

    r.step()
    check()
    assert r.approve()[0]
    check()
    r.reply('accepted')
    check()
    r.reply('success')
    check()
    for _ in range(4):           # repeated stopped rows are rewritten in place
        r.reply('stopped')
        check()
    est(r, True)
    check()
    r.step()
    check()


def test_one_read_per_transaction(make):
    r = make()
    r.step()
    t = Trace(r.bridge.controller.db)
    r.bridge.tick(r.now, r.mono)
    reads = [s for s in t.sql if 'FROM events' in s]
    assert t.begins() == 1 and len(reads) == 1


def test_current_reads_again_after_a_storage_failure(make):
    r = make()
    r.step()
    c = r.bridge.controller
    c.alarm = {'reason': 'storage_failure', 'error': 'test'}
    t = Trace(c.db)
    assert c.current() == c.state
    assert any('FROM events' in s for s in t.sql)


def test_known_kept_when_a_transaction_fails(make):
    r = make()
    r.step()
    assert r.approve()[0]
    c = r.bridge.controller
    before = c._known
    with pytest.raises(sqlite3.Error):
        with c._transaction(r.now):
            c.db.execute('INSERT INTO no_such_table VALUES (1)')
    assert c._known == before and c.alarm and not c._known_ok


# ---------------------------------------------------------------- repeated e-stop
def test_repeated_estop_on_an_untouched_state_writes_nothing(make):
    r = estop_wait(make)
    est(r, True)                      # first report on this state: full call, idle
    t = Trace(r.bridge.controller.db)
    for _ in range(25):
        r.now += 40 * MS
        est(r, True)
    assert t.begins() == 0
    assert len(t.sql) == 25           # one read per report
    assert r.state.phase == 'operator_wait'


def test_skipped_reports_keep_the_estop_fresh(make):
    r = estop_wait(make)
    est(r, True)
    for _ in range(30):               # 3 s > heartbeat freshness, reports only
        r.now += 100 * MS
        est(r, True)
    assert r.bridge.estop_state(r.mono)[0] == 'active'


def test_first_report_still_cancels_the_live_return(make):
    r = returning(make)
    est(r, True)
    assert r.kinds()[-1] == 'cancel'
    for _ in range(5):
        r.now += 40 * MS
        est(r, True)
    assert r.kinds().count('cancel') == 1   # no second automatic cancel, as before


def test_new_period_after_release_reaches_the_controller(make):
    r = estop_wait(make)
    est(r, True)
    est(r, False)
    t = Trace(r.bridge.controller.db)
    r.now += 40 * MS
    est(r, True)
    assert t.begins() == 1


def test_clock_behind_a_skipped_report_is_still_a_fault(make):
    r = estop_wait(make)
    est(r, True)
    t = Trace(r.bridge.controller.db)
    r.now += 400 * MS                 # within the e-stop freshness: same period
    est(r, True)                      # skipped, but the clock is recorded
    assert t.begins() == 0
    c = r.bridge.controller
    assert c._seen_ns == r.now
    r.jump(-50 * MS)                  # ROS clock behind the skipped report only
    r.bridge.tick(r.now, r.mono)
    m = r.state
    assert m.recovering and m.reason == 'clock_reversed'


def test_clock_going_back_is_never_skipped(make):
    r = estop_wait(make)
    est(r, True)
    t = Trace(r.bridge.controller.db)
    r.jump(-2000 * MS)                # ROS clock back, monotonic clock steady
    est(r, True)
    assert t.begins() == 1


def test_storage_alarm_is_never_skipped(make):
    r = estop_wait(make)
    est(r, True)
    r.bridge.controller.alarm = {'reason': 'storage_failure', 'error': 'test'}
    t = Trace(r.bridge.controller.db)
    r.now += 40 * MS
    est(r, True)
    assert t.begins() == 1
    assert r.state.recovering and r.state.reason == 'storage_failure'


def test_any_change_of_the_mission_reaches_the_controller(make):
    r = estop_wait(make)
    est(r, True)
    r.step()                          # watch may rewrite nothing; force a change:
    r.reply('stopped')
    t = Trace(r.bridge.controller.db)
    r.now += 40 * MS
    est(r, True)
    changed = t.begins()
    t.clear()
    r.now += 40 * MS
    est(r, True)
    assert changed == 1 and t.begins() == 0


def test_write_by_another_connection_reaches_the_controller(make):
    r = estop_wait(make, file=True)
    est(r, True)
    c = r.bridge.controller
    path = c.db.execute('PRAGMA database_list').fetchone()[2]
    other = sqlite3.connect(path, isolation_level=None)
    snap = json.loads(other.execute(
        'SELECT snapshot FROM events ORDER BY seq DESC LIMIT 1').fetchone()[0])
    snap['phase'], snap['reason'] = 'pending', ''      # e.g. a restored DB file
    other.execute('INSERT INTO events(event,snapshot) VALUES (?,?)',
                  ('external', json.dumps(snap)))
    other.close()
    t = Trace(c.db)
    r.now += 40 * MS
    est(r, True)
    assert t.begins() == 1
    m = r.state
    assert m.phase == 'operator_wait' and m.reason == 'estop'   # pending return held


def test_lock_with_auto_on_is_never_skipped(make):
    r = estop_wait(make)
    c = r.bridge.controller
    m = c.state
    m.recovering = True
    assert c.estop_repeat_idle(None, r.now + 1)
    c.db.execute("INSERT INTO dispatch_log(kind,now,request,data) VALUES "
                 "('on',?,'test-on','{}')", (r.now,))
    assert c.auto['on']
    assert c.estop_repeat_idle(m, r.now + 2) is False


def test_skip_needs_the_same_state_object_contents(make):
    r = estop_wait(make)
    est(r, True)
    assert r.bridge._estop_idle == r.state
