"""Fail closed on partial runs and clock evidence."""
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
import p2_report as report  # noqa: E402


def test_no_trial_retains_invalid_world(tmp_path):
    (tmp_path / 'live').mkdir()
    (tmp_path / 'live/sim.log').touch()
    assert report.report(tmp_path)['cases']['.']['status'] == 'invalid'


def test_slow_needs_actual_speed_and_camera_health(tmp_path, monkeypatch):
    d = tmp_path / 'slow'
    (d / 'run').mkdir(parents=True)
    (d / 'run/events.jsonl').write_text('{"sim":35,"event":"home"}\n')
    (d / 'exit').write_text('0')
    (d / 'geometry.json').write_text(json.dumps(dict(
        passed=True, truth_localizer_enabled=True, peak={'result': {'fixed_difference_m': .1}},
        at_base_disagreements=3, matched=55)))
    monkeypatch.setattr(report.p2_evidence, 'trial',
                        lambda _: dict(status='verified_p1', outcome='배송 완료'))
    timing = dict(samples=dict(raw=3, observations=4, odom=4, heartbeat=4, resources=4),
                  age_sim_ms={'observations': {'n': 3}}, cpu_pct={'n': 3},
                  rss_mib={'n': 3}, rtf={'n': 2}, camera_status={1: 4})
    monkeypatch.setattr(report, 'timings', lambda _: timing)
    assert report.analyze(d)['status'] == 'invalid'
    for speed, expected in [(1, 'failed'), (.4, 'passed')]:
        (d / 'clock.log').write_text(json.dumps(dict(ok=True, changed=speed)))
        assert report.analyze(d)['status'] == expected
    timing['camera_status'][2] = 1
    assert report.analyze(d)['status'] == 'failed'


def test_soak_must_be_contiguous_and_cover_window():
    cases = {'soak/round_01': {'end_sim_s': 350}}
    assert set(report.missing(['soak'], cases)) == {'soak/window', 'soak/critical'}
    cases.update({'soak/critical': {}, 'soak/round_03': {'end_sim_s': 400}})
    assert report.missing(['soak'], cases) == ['soak/window']
    cases['soak/round_02'] = {'end_sim_s': 370}
    assert report.missing(['soak'], cases) == []


def test_incomplete_plan_is_not_a_pass(tmp_path):
    (tmp_path / 'plan.json').write_text('["recovery"]')
    assert report.report(tmp_path)['cases']['recovery/delivery']['status'] == 'invalid'
    (tmp_path / 'manifest.json').write_text('{"source_unchanged":false}')
    assert report.report(tmp_path)['cases']['inputs']['status'] == 'invalid'


def test_missing_plan_and_inputs_invalidate_legacy_suite(tmp_path):
    assert report.report(tmp_path)['cases']['plan']['status'] == 'invalid'
    (tmp_path / 'plan.json').write_text('["recovery"]')
    (tmp_path / 'manifest.json').write_text('{"source_unchanged":true}')
    assert report.report(tmp_path)['cases']['inputs']['status'] == 'invalid'


def test_relative_run_resolves_before_sqlite_uri(tmp_path, monkeypatch):
    folder = tmp_path / 'run/obstacle/blocked'
    folder.mkdir(parents=True)
    (folder / 'exit').write_text('0')
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(report, 'analyze', lambda path: path.as_uri())
    assert report.report(Path('run')) == report.report(tmp_path / 'run')
