"""Schema upgrade, runs and record times of the mission DB (D-C2), and the D-gone guard."""

import json
from pathlib import Path
import sqlite3
import subprocess
import sys
import time

import pytest
from robot_mission import mission_db
from robot_mission.fixed_mission import Controller
from robot_mission.mission_bridge import MissionBridge
from test_mission_node import MS, Run

CONSOLE = Path(__file__).resolve().parents[2] / 'robot_console'
MOVING = {
    'mid': 'm-old', 'target': ['fake_cctv_0', 's0', 1], 'session': 'a1', 'phase': 'moving',
    'point': 'handover', 'claim_ns': 5, 'last_ns': 6}
# Schema and rows as C wrote them before 12-22 (user_version 0).
OLD = """
    CREATE TABLE approvals(mid TEXT PRIMARY KEY, obs TEXT UNIQUE);
    CREATE TABLE events(seq INTEGER PRIMARY KEY, event TEXT, snapshot TEXT);
    CREATE TABLE dispatch_log(seq INTEGER PRIMARY KEY, kind TEXT, now INTEGER,
        request TEXT UNIQUE, data TEXT);
    CREATE TABLE d_requests(seq INTEGER PRIMARY KEY AUTOINCREMENT, now INTEGER,
        request TEXT, data TEXT);
    CREATE TABLE d_replies(request TEXT PRIMARY KEY, now INTEGER, key TEXT, c_reply TEXT,
        a_result TEXT, watch TEXT);
    INSERT INTO approvals VALUES ('m-old', '["fake_cctv_0","s0","ob-old"]');
    INSERT INTO dispatch_log(kind,now,request,data) VALUES
        ('off', 3, 'q-old', '{"reasons": ["operator_off"]}');
    INSERT INTO d_requests(now,request,data) VALUES (4, 'r-old', '{"kind": "approve"}');
    INSERT INTO d_replies(request,now,key,c_reply) VALUES ('r-old', 4, 'k', '{"a": 1}');
"""
OLD_COLUMNS = {'approvals': 'mid,obs', 'events': 'seq,event,snapshot',
               'dispatch_log': 'seq,kind,now,request,data', 'd_requests': 'seq,now,request,data',
               'd_replies': 'request,now,key,c_reply,a_result,watch'}


@pytest.fixture
def old(tmp_path):
    path = str(tmp_path / 'old.db')
    db = sqlite3.connect(path)
    db.executescript(OLD)
    db.execute('INSERT INTO events(event,snapshot) VALUES (?,?)', ('claim', json.dumps(MOVING)))
    db.commit()
    db.close()
    return path


def read(path, sql):
    db = sqlite3.connect(f'file:{path}?mode=ro', uri=True)
    try:
        return db.execute(sql).fetchall()
    finally:
        db.close()


def old_rows(path):
    return {t: read(path, f'SELECT {c} FROM {t} ORDER BY rowid') for t, c in OLD_COLUMNS.items()}


def bridge(path, **kwargs):
    return MissionBridge(path, publish=lambda c: None, log=lambda level, text: None,
                         command_ready=lambda: True, **kwargs)


def test_old_file_is_upgraded_and_keeps_every_row(old):
    before = old_rows(old)
    start = time.time() * 1000
    b = bridge(old, env='gazebo', run_id='run-1')
    b.audit(7, 'r-new', {'kind': 'cancel'})
    m = b.controller.state
    b.close()

    assert m.mid == 'm-old' and m.recovering and m.reason == 'restart'
    after = old_rows(old)
    for table, rows in before.items():
        assert after[table][:len(rows)] == rows
    assert read(old, 'PRAGMA user_version') == [(1,)]
    for table in mission_db.STAMPED:
        rows = read(old, f'SELECT wall_ms,run_id FROM {table} ORDER BY seq')
        assert rows[0] == (None, None)
        if table != 'dispatch_log':     # nothing to log: auto mode was off already
            assert rows[-1][1] == 'run-1' and start - 1 <= rows[-1][0] <= time.time() * 1000
    (run_id, env, wall, config), = read(old, 'SELECT id,env,wall_ms,config_version FROM runs')
    assert (run_id, env, config) == ('run-1', 'gazebo', 'sim_config_v0')
    assert start - 1 <= wall <= time.time() * 1000


def test_each_start_adds_one_run(old):
    for run_id, env in (('r1', 'mock'), ('r2', 'gazebo'), ('r3', 'real')):
        bridge(old, env=env, run_id=run_id).close()
    assert read(old, 'SELECT id,env FROM runs ORDER BY rowid') == [
        ('r1', 'mock'), ('r2', 'gazebo'), ('r3', 'real')]
    assert read(old, "SELECT run_id FROM events WHERE event='restart' ORDER BY seq") == [
        ('r1',), ('r2',), ('r3',)]


def test_run_id_is_made_when_not_given_and_never_reused(tmp_path):
    path = str(tmp_path / 'm.db')
    ids = []
    for _ in range(2):
        b = bridge(path)
        ids.append(b.run_id)
        b.close()
    assert len(set(ids)) == 2 and read(path, 'SELECT id,env FROM runs ORDER BY rowid') == [
        (i, 'mock') for i in ids]
    with pytest.raises(sqlite3.IntegrityError):
        bridge(path, run_id=ids[0])


def test_a_partly_upgraded_file_is_completed(old):
    db = sqlite3.connect(old)
    db.execute('ALTER TABLE events ADD COLUMN wall_ms INTEGER')
    db.commit()
    db.close()
    bridge(old).close()
    for table in mission_db.STAMPED:
        names = [row[1] for row in read(old, f'PRAGMA table_info({table})')]
        assert names.count('wall_ms') == names.count('run_id') == 1


def test_newer_version_is_refused_untouched(old):
    db = sqlite3.connect(old)
    db.execute('PRAGMA user_version=2')
    db.commit()
    db.close()
    before = Path(old).read_bytes()
    with pytest.raises(sqlite3.DatabaseError, match='schema version 2'):
        bridge(old)
    assert Path(old).read_bytes() == before


def test_failed_upgrade_leaves_the_old_file_and_can_be_repeated(old, monkeypatch):
    dump = list(sqlite3.connect(old).iterdump())
    with monkeypatch.context() as patch:
        patch.setattr(mission_db, 'wall_ms', lambda: 1 / 0)   # the last statement
        with pytest.raises(ZeroDivisionError):
            bridge(old)
    assert list(sqlite3.connect(old).iterdump()) == dump
    assert read(old, 'PRAGMA user_version') == [(0,)]
    bridge(old).close()
    assert read(old, 'PRAGMA user_version') == [(1,)]


def test_kill_during_the_upgrade_leaves_the_old_rows(old):
    before = old_rows(old)
    code = ('import os, signal, sys\nfrom robot_mission import mission_db\n'
            'from robot_mission.fixed_mission import Controller\n'
            'mission_db.wall_ms = lambda: os.kill(os.getpid(), signal.SIGKILL)\n'
            'Controller(sys.argv[1], freshness_ns=1)\n')
    done = subprocess.run([sys.executable, '-c', code, old], timeout=30,
                          cwd=Path(mission_db.__file__).parents[1])
    assert done.returncode == -9
    # A read-only reader cannot roll back a hot journal, so C opens it again first.
    bridge(old, run_id='after').close()
    after = old_rows(old)
    for table, rows in before.items():
        assert after[table][:len(rows)] == rows
    assert read(old, 'SELECT id FROM runs') == [('after',)]


def test_statements_of_the_previous_program_still_work(old):
    bridge(old).close()
    db = sqlite3.connect(old)
    db.execute('INSERT INTO events(event,snapshot) VALUES (?,?)', ('x', json.dumps(MOVING)))
    db.execute("INSERT INTO dispatch_log(kind,now,request,data) VALUES ('hold',1,NULL,'{}')")
    db.execute("INSERT INTO d_requests(now,request,data) VALUES (1,'r','{}')")
    db.commit()
    for table in mission_db.STAMPED:
        assert db.execute(f'SELECT wall_ms,run_id FROM {table} ORDER BY seq DESC').fetchone() == (
            None, None)
    db.close()


def test_wall_time_is_recorded_apart_from_the_ros_clock(tmp_path, monkeypatch):
    wall = [1_000]
    monkeypatch.setattr(mission_db, 'wall_ms', lambda: wall[0])
    r = Run(str(tmp_path / 'm.db'))
    r.step()
    assert r.approve()[0]
    wall[0] = 500                      # the wall clock was set back: only recorded
    r.reply('accepted')
    assert r.state.phase == 'moving'
    rows = r.bridge.controller.db.execute('SELECT wall_ms,run_id FROM events').fetchall()
    assert rows[0] == (1_000, r.bridge.run_id) and rows[-1] == (500, r.bridge.run_id)


def test_row_rewritten_in_place_gets_the_time_of_the_rewrite(tmp_path, monkeypatch):
    wall = [1]
    monkeypatch.setattr(mission_db, 'wall_ms', lambda: wall[0])
    r = Run(str(tmp_path / 'm.db'))
    r.step()
    assert r.approve()[0]
    r.reply('accepted')
    r.reply('success')
    for i in range(5):
        wall[0] = 10 + i
        r.reply('stopped')
    rows = r.bridge.controller.db.execute(
        "SELECT wall_ms FROM events WHERE event='stopped' ORDER BY seq").fetchall()
    assert rows[-1] == (14,) and len(rows) < 5


@pytest.mark.skipif(not CONSOLE.is_dir(), reason='robot_console is not next to this package')
def test_d_history_reads_an_upgraded_file(old, monkeypatch):
    monkeypatch.syspath_prepend(str(CONSOLE))
    history = pytest.importorskip('robot_console.mission_history')
    before = history.list_missions(old)
    b = bridge(old)
    b.audit(7, 'r-new', {'kind': 'cancel', 'mission_id': 'm-old'})
    after = history.list_missions(old)       # while C has it open
    detail = history.mission_detail(old, 'm-old')
    b.close()
    assert before['total'] == after['total'] == 1 and after['unreadable_rows'] == 0
    assert detail['transitions_status']['ok'] and detail['requests_status']['ok']
    assert [t['event'] for t in detail['transitions']] == ['claim', 'restart']


def test_controller_alone_opens_a_new_file(tmp_path):
    c = Controller(str(tmp_path / 'm.db'), freshness_ns=1)
    assert c.state is None and c.run_id
    c.close()


def test_new_file_gets_stamped_d_requests_with_the_first_request(tmp_path):
    path = str(tmp_path / 'm.db')
    b = bridge(path, run_id='r1')
    assert not read(path, "SELECT 1 FROM sqlite_master WHERE name='d_requests'")
    b.audit(7, 'q', {})
    b.close()
    (wall, run_id), = read(path, 'SELECT wall_ms,run_id FROM d_requests')
    assert wall > 0 and run_id == 'r1'


# ---------------------------------------------------------------- D gone
class DRun(Run):
    gone = False

    def make(self, once):
        return MissionBridge(self.path, publish=self.sent.append,
                             log=lambda level, text: self.logs.append(text),
                             command_ready=lambda: self.ready,
                             d_auto_blocked=lambda mono: self.gone)

    def on(self):
        return self.bridge.auto_on(self.now, self.mono)

    def leave(self):
        return self.bridge.d_disconnected(self.now, self.mono)

    @property
    def auto(self):
        return self.bridge.controller.auto


@pytest.fixture
def d():
    r = DRun()
    r.now += 100 * MS
    r.status('heartbeat')
    r.frame(tracks=())
    assert r.on() == (True, 'auto mode on')
    yield r
    r.bridge.close()


def test_d_disconnected_switches_auto_off_once(d):
    assert d.leave() == (True, 'auto mode off')
    assert not d.auto['on'] and d.auto['reasons'] == ['d_disconnected']
    seq = d.auto['seq']
    assert d.leave() == (True, 'auto mode was already off')
    assert d.auto['seq'] == seq
    d.step()                                 # a target, D is back: still off
    assert d.sent == [] and d.state is None


def test_auto_on_is_refused_while_d_is_gone_and_allowed_after(d):
    d.gone = True
    d.leave()
    assert d.on() == (False, 'refused: d_disconnected')
    assert not d.auto['on']
    d.gone = False
    d.step(tracks=())
    assert not d.auto['on']
    assert d.on()[0]


def test_expiry_seen_first_by_a_frame_opens_no_mission(d):
    d.gone = True
    d.step()
    assert d.sent == [] and d.state is None
    assert d.auto['reasons'] == ['d_disconnected']


def test_auto_mission_not_yet_sent_does_not_start(d):
    d.ready = True
    claim, d.bridge._claim = d.bridge._claim, lambda now, mono: None
    d.step()
    assert d.state.phase == 'pending' and d.state.mode == 'auto'
    d.bridge._claim = claim
    d.gone = True
    d.step()
    d.step()
    assert d.sent == []


def test_moving_mission_goes_on(d):
    d.step()
    assert d.kinds() == ['move']
    d.reply('accepted')
    d.gone = True
    d.step()
    d.step()
    assert d.state.phase == 'moving' and not d.state.recovering and d.kinds() == ['move']
    d.reply('success')
    d.reply('stopped')
    assert d.state.phase == 'receipt' and d.kinds() == ['move']


def test_operator_approval_still_works_while_d_is_gone(d):
    d.gone = True
    d.step()
    assert d.approve()[0] and d.kinds() == ['move']


def test_storage_failure_opens_no_mission(d):
    d.gone = True
    d.bridge.controller.db.execute('PRAGMA query_only=ON')
    ok, message = d.leave()
    assert not ok and message.startswith('refused: storage_failure')
    d.step()
    assert d.sent == []
    d.bridge.controller.db.execute('PRAGMA query_only=OFF')
    d.step()
    assert d.sent == [] and d.state is None and not d.auto['on']
