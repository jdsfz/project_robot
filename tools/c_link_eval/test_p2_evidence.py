"""The P2 inventory must retain failures and refuse to infer a hardware pass."""
import json
from pathlib import Path
import sqlite3
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import p2_evidence as ev  # noqa: E402


def record(path, events):
    db = sqlite3.connect(path / 'mission.db')
    try:
        db.execute('CREATE TABLE events(seq INTEGER, event TEXT, snapshot TEXT)')
        snap = json.dumps({'mid': 'm', 'point': 'handover'})
        db.executemany('INSERT INTO events VALUES (?, ?, ?)',
                       [(i, event, snap) for i, event in enumerate(events)])
        db.commit()
    finally:
        db.close()
    (path / 'events.jsonl').write_text('{"event":"home","valid":false}\n')
    (path / 'result').write_text('0')
    (path / 'verified_result').write_text('0')
    (path / 'diagnostic.json').write_text(json.dumps(
        dict(outcome='배송 완료', warnings=[], samples=1, trial_exit=0, mission_ids=['m'])))


def test_inventory_excludes_secrets_and_broken_runs_remain_visible(tmp_path):
    (tmp_path / 'mission.log').write_text('confidential')
    (tmp_path / 'diagnostic.json').write_text('{')
    (tmp_path / 'secret.env').write_text('confidential')
    (tmp_path / 'other.log').symlink_to(tmp_path / 'mission.log')
    report = ev.inventory(tmp_path)
    assert report['trials']['.']['status'] == 'invalid'
    assert set(report['artifacts']) == {'mission.log', 'diagnostic.json'}
    assert 'confidential' not in json.dumps(report)
    (tmp_path / 'result').write_text('2')
    assert ev.trial(tmp_path)['status'] == 'failed'


def test_ros_log_directory_is_left_out_of_the_index(tmp_path, monkeypatch):
    """ROS_LOG_DIR (<run>/ros): its file names carry the host name, account and PIDs."""
    launch = tmp_path / 'ros' / '2026-12-30-00-51-59-000001-private-host-519000'
    launch.mkdir(parents=True)
    (launch / 'launch.log').write_text('/home/private-user/ws confidential')
    (tmp_path / 'ros' / 'python3_519035_1798559519825.log').write_text('confidential')
    (tmp_path / 'ros' / 'mission.log').write_text('confidential')    # not a trial folder
    (tmp_path / 'ros' / 'checks.json').write_text('{}')
    (tmp_path / 'stack').mkdir()
    (tmp_path / 'stack' / 'nav.log').write_text('kept')
    private = ('private-host', 'private-user', '519035', '519000', 'confidential', 'launch.log')

    report = ev.inventory(tmp_path)
    assert set(report['artifacts']) == {'stack/nav.log'}
    assert report['artifacts']['stack/nav.log']['role'] == 'navigation'
    assert report['trials'] == {}
    assert not [word for word in private if word in json.dumps(report)]

    monkeypatch.setattr(ev, 'checkout', lambda repo: {})
    monkeypatch.setattr(ev.Path, 'home', lambda: tmp_path)
    monkeypatch.delenv('AMENT_PREFIX_PATH', raising=False)
    monkeypatch.delenv('ONBOARD_MODEL_FILE', raising=False)
    result = ev.manifest(tmp_path, 1)
    assert set(result['artifacts']) == {'stack/nav.log'} and result['trials'] == {}
    assert not [word for word in private if word in json.dumps(result)]


@pytest.mark.parametrize('events,early,duplicates', [
    (['claim', 'approve'], 1, 0),
    (['approve', 'claim', 'claim'], 0, 1),
])
def test_bad_goal_history_overrides_positive_diagnostic(tmp_path, events, early, duplicates):
    record(tmp_path, events)
    result = ev.trial(tmp_path)
    assert result['status'] == 'failed'
    assert result['claims_before_approval'] == early
    assert result['duplicate_goal_claims'] == duplicates


def test_missing_verification_is_not_success(tmp_path):
    record(tmp_path, ['approve', 'claim'])
    (tmp_path / 'verified_result').unlink()
    assert ev.trial(tmp_path)['status'] == 'invalid'
    (tmp_path / 'verified_result').write_text('3')
    assert ev.trial(tmp_path)['status'] == 'failed'


def test_gate_holds_on_empty_run(tmp_path, monkeypatch):
    monkeypatch.setattr(ev, 'checkout', lambda repo: {})
    monkeypatch.setattr(ev.Path, 'home', lambda: tmp_path)
    monkeypatch.delenv('AMENT_PREFIX_PATH', raising=False)
    monkeypatch.delenv('ONBOARD_MODEL_FILE', raising=False)
    monkeypatch.setenv('ANTHROPIC_API_KEY', 'confidential')
    result = ev.manifest(tmp_path, 42)
    assert result['trials'] == {}
    assert result['p3_gate']['status'] == 'hold'
    assert result['requested_seed'] == 42 and not result['sim_seed_verified']
    assert 'confidential' not in json.dumps(result)
    assert result['configured_models_not_proof_of_use']['local_llm'] is None


def test_stale_diagnostic_does_not_override_missing_nav_result(tmp_path):
    record(tmp_path, ['approve', 'claim'])
    result = ev.trial(tmp_path)
    assert result['claims'] == 1
    assert result['status'] == 'invalid'


SEC = 1_000_000_000
TIMED_OUT = dict(mid='m', point='base', reason='return_timeout', result='canceled',
                 claim_ns=10 * SEC, cancel_ns=55 * SEC, result_ns=55 * SEC + 1,
                 stop_ns=56 * SEC)


def fault_run(tmp_path, case, change=None):
    """A complete fault record, or one with a single part changed. Returns its folder."""
    from p0_resilience import verify
    d = tmp_path / case
    d.mkdir()
    wall = case == 'wall-return'
    locked = dict(event='locked', mono=10, x=0, phase='failed', velocity_samples=10,
                  recovering=True, auto_on=False, peak_stopped=0, decision={'camera': 'ok'})
    ready = dict(event='ready', decision=dict(api='proceed', model='claude-haiku-5-5'),
                 speed=.2, v=.2, mono=1)
    if wall:
        rows = [ready, dict(event='wall_created', mono=2), dict(event='interrupted', mono=3),
                locked]
        tail = [('claim', dict(TIMED_OUT)), ('accepted', dict(TIMED_OUT)),
                ('canceled', dict(TIMED_OUT)), ('stopped', dict(TIMED_OUT))]
        spec = dict(rows=rows, tail=tail, checks=dict(timeout_cancel_confirmed=True), stored={})
    else:
        rows = [ready, dict(event='outbound', mono=1.5),
                dict(event='camera_paused', mono=2.5, speed=.2, phase='moving'),
                dict(event='restarted', mono=3), dict(event='camera_recovered', mono=3), locked]
        load = [dict(n_prompt=256, n_gen=0, avg_ts=1.)]
        spec = dict(rows=rows, tail=[('restart', {'mid': 'm', 'point': 'handover'})],
                    checks=dict(camera_recovered_locked=True, moving_under_load=True),
                    stored=dict(load=load, pause_mono=2.0), bench=load,
                    samples=[dict(mono=1.0, cpu=400), dict(mono=2.2, cpu=250)])
    if change:
        change(spec)
    record(d, ['approve', 'claim'])
    for name in ('result', 'verified_result', 'diagnostic.json'):
        (d / name).unlink()
    with sqlite3.connect(d / 'mission.db') as db:
        db.executemany('INSERT INTO events VALUES (?, ?, ?)', [
            (i, event, json.dumps(snap)) for i, (event, snap) in enumerate(spec['tail'], 2)])
    (d / 'events.jsonl').write_text(''.join(
        json.dumps(dict(r, mid='m')) + '\n' for r in spec['rows']))
    report = verify(d)
    report['checks'].update(spec['checks'])
    report.update(spec['stored'])
    (d / 'checks.json').write_text(json.dumps(report))
    if 'bench' in spec:
        (d / 'bench.json').write_text(json.dumps(spec['bench']))
    if spec.get('samples') is not None:
        (d / 'load.jsonl').write_text(''.join(json.dumps(r) + '\n' for r in spec['samples']))
    (tmp_path / 'exit').write_text('0')
    return d


def mark(spec, event):
    return next(r for r in spec['rows'] if r['event'] == event)


def final(spec, **change):
    """Change the timing or reason on every snapshot of the return goal."""
    for _, snap in spec['tail']:
        snap.update(change)


@pytest.mark.parametrize('case', ['restart-moving', 'wall-return'])
def test_p2_recompute_needs_the_exit_code(tmp_path, case):
    d = fault_run(tmp_path, case)
    assert ev.trial(d)['status'] == 'verified_p2' and ev.trial(d)['outcome'] == case
    (tmp_path / 'exit').write_text('1')
    assert ev.trial(d)['status'] == 'failed'
    (tmp_path / 'exit').unlink()
    assert ev.trial(d)['status'] == 'invalid'
    (tmp_path / 'exit').write_text('0')
    stored = json.loads((d / 'checks.json').read_text())
    (d / 'checks.json').write_text(json.dumps(dict(stored, passed=False)))
    assert ev.trial(d)['status'] == 'invalid'


WALL_GAPS = {
    'no_timeout_check': lambda s: s['checks'].pop('timeout_cancel_confirmed'),
    'timeout_check_false': lambda s: s['checks'].update(timeout_cancel_confirmed=False),
    'other_reason': lambda s: final(s, reason='goal_aborted'),
    'not_canceled': lambda s: final(s, result='aborted'),
    'cancel_before_45s': lambda s: final(s, cancel_ns=54 * SEC, result_ns=54 * SEC + 1),
    'result_before_cancel': lambda s: final(s, result_ns=55 * SEC - 1),
    'stop_not_after_result': lambda s: final(s, stop_ns=55 * SEC + 1),
    'no_stop_after_cancel': lambda s: s['tail'].pop(),
    'no_terminal_result': lambda s: s['tail'].pop(2),
    'no_wall_mark': lambda s: mark(s, 'wall_created').update(event='other'),
    'wall_after_interrupt': lambda s: mark(s, 'wall_created').update(mono=4),
    'not_failed': lambda s: mark(s, 'locked').update(phase='operator_wait'),
    'stopped_near_base': lambda s: mark(s, 'locked').update(x=-1.0),
    'auto_mode_on': lambda s: mark(s, 'locked').update(auto_on=True),
    'not_recovering': lambda s: mark(s, 'locked').update(recovering=False),
    'held_under_7s': lambda s: mark(s, 'locked').update(mono=9.5),
}


@pytest.mark.parametrize('gap', sorted(WALL_GAPS))
def test_wall_return_needs_the_timeout_cancel_and_the_matching_db_end(tmp_path, gap):
    assert ev.trial(fault_run(tmp_path, 'wall-return', WALL_GAPS[gap]))['status'] == 'invalid'


RESTART_GAPS = {
    'no_camera_pause_at_all': lambda s: (s['rows'].pop(2), s['checks'].pop('moving_under_load'),
                                          s['stored'].pop('pause_mono')),
    'no_camera_paused_mark': lambda s: s['rows'].pop(2),
    'no_moving_under_load_check': lambda s: s['checks'].pop('moving_under_load'),
    'moving_under_load_false': lambda s: s['checks'].update(moving_under_load=False),
    'paused_while_stopped': lambda s: mark(s, 'camera_paused').update(speed=0.0),
    'paused_outside_moving': lambda s: mark(s, 'camera_paused').update(phase='receipt'),
    'pause_before_outbound': lambda s: s['stored'].update(pause_mono=1.2),
    'pause_after_the_mark': lambda s: s['stored'].update(pause_mono=2.6),
    'no_pause_time': lambda s: s['stored'].pop('pause_mono'),
    'no_load_in_the_window': lambda s: s['samples'].pop(),
    'load_under_one_core': lambda s: s['samples'][-1].update(cpu=90),
    'no_load_file': lambda s: s.update(samples=None),
    'empty_bench': lambda s: s.update(bench=[]),
    'bench_differs': lambda s: s.update(bench=[dict(n_prompt=1, n_gen=0, avg_ts=1.)]),
    'bench_speed_zero': lambda s: (s['bench'][0].update(avg_ts=0), s['stored'].update(
        load=[dict(s['bench'][0])])),
    'no_recovery_check': lambda s: s['checks'].pop('camera_recovered_locked'),
    'recovered_before_restart': lambda s: mark(s, 'camera_recovered').update(mono=2.9),
    'held_under_7s_after_recovery': lambda s: mark(s, 'camera_recovered').update(mono=3.5),
    'camera_not_ok': lambda s: mark(s, 'locked').update(decision={'camera': 'stale'}),
    'auto_mode_on': lambda s: mark(s, 'locked').update(auto_on=True),
    'not_recovering': lambda s: mark(s, 'locked').update(recovering=False),
    'no_restart_event': lambda s: s['tail'].clear(),
}


@pytest.mark.parametrize('gap', sorted(RESTART_GAPS))
def test_restart_moving_needs_the_camera_pause_under_load(tmp_path, gap):
    d = fault_run(tmp_path, 'restart-moving', RESTART_GAPS[gap])
    assert ev.trial(d)['status'] == 'invalid'
