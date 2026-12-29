"""Read-only P1 log accounting and retention previews."""
from datetime import datetime, timedelta
import json
import os
from pathlib import Path
import subprocess
import sys

import pytest

from robot_mission import project_logs as logs


def test_p1_sizes_and_retention_boundary(tmp_path):
    root = tmp_path / 'log/C'
    now = datetime.now().replace(microsecond=0)
    run = logs.new_run('p1', root=root, now=now)
    logs.finish(run)
    marker = run / logs.MARK
    os.utime(marker, (now.timestamp(), now.timestamp()))
    (run / 'delivery').mkdir()
    (run / 'delivery/events.jsonl').write_bytes(b'x' * 10)
    active = logs.new_run('p1', root=root, now=now)
    (active / 'events.jsonl').write_bytes(b'x' * 25)
    legacy = root / 'p1/20261229-233600'
    legacy.mkdir()
    (legacy / 'mission.db').write_bytes(b'x' * 30)
    (root / 'pending').mkdir()
    (root / 'pending/amr.sqlite').write_bytes(b'x' * 9)
    expiry = now + timedelta(days=30)
    data = logs.audit(root, expiry)
    assert not data['expired_runs'] and data['budget_bytes'] is None
    assert data['legacy_p1_bytes'] == 30 and data['bytes_by_kind']['other'] == 9
    assert data['total_bytes'] == 74 + len(run.name)
    after = logs.audit(root, expiry + timedelta(seconds=1))
    assert after['expired_runs'] == [str(run.relative_to(root))]
    assert after['expired_bytes'] == 10 + len(run.name)
    assert after['retained_bytes'] == 64
    assert run.is_dir() and active.is_dir() and legacy.is_dir()


def test_nondefault_preview_never_changes_delete_policy(tmp_path):
    run = logs.new_run('p1', root=tmp_path)
    logs.finish(run)
    now = datetime.now() + timedelta(days=3)
    assert logs.audit(tmp_path, now, days=1)['expired_runs']
    assert not list(logs.expired(tmp_path, now))


def test_symlinks_and_invalid_marker_not_followed(tmp_path):
    root = tmp_path / 'log/C'
    run = logs.new_run('p1', root=root)
    (run / logs.MARK).write_bytes(b'\xff' * len(run.name))
    outside = tmp_path / 'other'
    outside.mkdir()
    external = outside / 'secret'
    external.write_bytes(b'x' * 1024)
    (run / 'latest').symlink_to(outside)
    (run / 'other').symlink_to(external)
    (root / 'gazebo').symlink_to(outside)
    (run.parent / '111111-0123456789').symlink_to(outside)
    report = logs.audit(root, datetime.now() + timedelta(days=31))
    assert report['total_bytes'] == len(run.name)
    assert report['expired_runs'] == []
    with pytest.raises(ValueError):
        logs.audit(root / 'gazebo', datetime.now())


@pytest.mark.parametrize('kwargs', [{'days': 0}, {'days': 36501}, {'budget_mib': 0}])
def test_bad_limits_rejected(tmp_path, kwargs):
    with pytest.raises(ValueError):
        logs.audit(tmp_path, datetime.now(), **kwargs)


def test_cli_budget_overrun_only_reports(tmp_path):
    (tmp_path / 'src').symlink_to(Path(__file__).resolve().parents[2])
    folder = tmp_path / 'log/C/p1/20261229-233600'
    folder.mkdir(parents=True)
    file = folder / 'mission.db'
    file.write_bytes(b'x' * (1024**2 + 31))
    before = file.stat()
    cmd = [sys.executable, logs.__file__, 'audit', '--budget-mib', '1']
    report = json.loads(subprocess.check_output(cmd, cwd=tmp_path))
    assert report['preview_only'] and report['over_budget_bytes'] == 31
    assert file.stat().st_mtime_ns == before.st_mtime_ns
    assert not report['expired_runs']
    assert subprocess.run(cmd + ['--delete'], cwd=tmp_path, capture_output=True).returncode == 2
