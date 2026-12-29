"""Test P2 sequencing without starting ROS, Gazebo, hardware or subprocesses."""
from contextlib import contextmanager
import json
from pathlib import Path
import subprocess
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import p2_suite as suite  # noqa: E402


@pytest.fixture(autouse=True)
def isolated_test_process(monkeypatch):
    monkeypatch.setattr(suite.os, 'environ', {
        'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST', 'ROS_DOMAIN_ID': '206',
        'GZ_IP': '127.0.0.1', 'GZ_PARTITION': 'p2_test'})
    monkeypatch.setattr(suite.os, 'umask', lambda _: None)
    monkeypatch.setattr(suite.subprocess, 'Popen', lambda *_a, **_kw: pytest.fail('unexpected launch'))


@pytest.mark.parametrize('override', [
    {'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SUBNET'}, {'ROS_DOMAIN_ID': '0'},
    {'ROS_DOMAIN_ID': '00'}, {'ROS_DOMAIN_ID': ''}, {'ROS_DOMAIN_ID': '233'},
    {'GZ_PARTITION': ''}, {'GZ_IP': '0.0.0.0'}, {'ROS_STATIC_PEERS': 'peer'},
    {'CYCLONEDDS_URI': 'file:///tmp/unknown.xml'}, {'ROS_DISCOVERY_SERVER': 'server'},
    {},  # Duplicate cases
])
def test_reject_before_allocating_logs(monkeypatch, override):
    suite.os.environ.update(override)
    monkeypatch.setattr(sys, 'argv', ['suite', 'baseline'] + ([] if override else ['baseline']))
    monkeypatch.setattr(suite.project_logs, 'new_run', lambda _: pytest.fail('logs created'))
    with pytest.raises(SystemExit) as error:
        suite.main()
    assert error.value.code == 2


def test_baseline_failure_stops_trial_chain_and_closes_world(tmp_path, monkeypatch):
    calls = []

    @contextmanager
    def stack(world):
        try:
            yield world
        finally:
            calls.append('closed')

    def command(args, check):
        assert check
        calls.append(args[3])
        if args[3] == 'slow':
            raise subprocess.CalledProcessError(7, args)

    monkeypatch.setattr(suite, 'stack', stack)
    monkeypatch.setattr(suite.subprocess, 'run', command)
    with pytest.raises(subprocess.CalledProcessError):
        suite.run(tmp_path, 'baseline')
    assert calls == ['delivery', 'slow', 'closed']


def test_stopped_world_rejects_next_trial(tmp_path):
    (tmp_path / 'live').mkdir()
    (tmp_path / 'live/stop').touch()
    with pytest.raises(RuntimeError):
        suite.trial(tmp_path, 'delivery')


@pytest.mark.parametrize('step,last_event,expected_rounds,success', [
    (190, 'home', 2, True), (48, 'home', 8, True),
    (47, 'home', 8, False), (400, 'timeout', 1, False),
])
def test_soak_requires_home_and_crossing_window_before_critical(
        tmp_path, monkeypatch, step, last_event, expected_rounds, success):
    calls = []

    @contextmanager
    def stack(world):
        yield world

    def trial(world, mode, label=None):
        calls.append(label or mode)
        if mode == 'delivery':
            d = world / label / 'run'
            d.mkdir(parents=True)
            (d / 'events.jsonl').write_text(json.dumps(
                {'event': last_event, 'sim': len(calls) * step}) + '\n')

    monkeypatch.setattr(suite, 'stack', stack)
    monkeypatch.setattr(suite, 'trial', trial)
    if success:
        suite.run(tmp_path, 'soak')
    else:
        with pytest.raises(RuntimeError):
            suite.run(tmp_path, 'soak')
    expected = [f'round_{i:02d}' for i in range(1, expected_rounds + 1)]
    assert calls == expected + (['critical'] if success else [])


def test_failed_case_still_indexes_evidence_and_reports_failure(tmp_path, monkeypatch):
    calls = []
    optional = ('P0_LOCAL_LLM', 'P1_MISSION_PORT', 'P0_AUDIT_PORT')
    suite.os.environ.update(dict.fromkeys(optional, 'stale'))

    def fail(root, case):
        assert root == tmp_path
        assert all(key not in suite.os.environ for key in optional)
        assert suite.os.environ['P2_GAZEBO'] == suite.os.environ['P0_RESILIENCE'] == '1'
        calls.append(case)
        (root / case).mkdir()
        raise TimeoutError('no home evidence')

    def command(args, **kwargs):
        calls.append(Path(args[1]).name)
        return subprocess.CompletedProcess(args, 0)

    monkeypatch.setattr(sys, 'argv', ['suite', 'soak'])
    monkeypatch.setattr(suite, 'run', fail)
    monkeypatch.setattr(suite.project_logs, 'new_run', lambda _: tmp_path)
    monkeypatch.setattr(suite.project_logs, 'finish', lambda _: calls.append('finish'))
    monkeypatch.setattr(suite.subprocess, 'run', command)
    assert suite.main() != 0
    assert calls == ['p2_evidence.py', 'soak', 'p2_evidence.py', 'p2_report.py', 'finish']
    assert (tmp_path / 'soak/suite_failed').exists()
