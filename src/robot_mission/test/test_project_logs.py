from datetime import datetime, timedelta
import json
import os
from pathlib import Path
import subprocess

import pytest

from robot_mission import project_logs as logs
from robot_mission.decision_feed import FeedStore


def test_same_second_and_retention_boundary(tmp_path):
    now = datetime.now()
    run = logs.new_run('gazebo', root=tmp_path, now=now)
    active = logs.new_run('gazebo', root=tmp_path, now=now)
    assert run != active and run.parent.name == now.date().isoformat()
    assert run.stat().st_mode & 0o077 == 0
    logs.finish(run)
    assert not list(logs.expired(tmp_path, now))
    (run.parent / '123456-0123456789').symlink_to(run)
    assert list(logs.expired(tmp_path, now + timedelta(days=31))) == [run]


def test_no_external_log_root(tmp_path):
    (tmp_path / 'log').symlink_to(tmp_path)
    with pytest.raises(ValueError):
        logs.new_run('real', root=tmp_path / 'log/C')


def test_feed_logs_only_accepted_events(tmp_path):
    store = FeedStore(journal=lambda row: logs.append_decision(tmp_path, row))
    event = dict(session='f'*32, seq=1, time=30, internet_ok=True, token='not_for_log',
                 mission_id='sk-1234567890', local_reason='token=hidden_value')
    assert store.event(event)
    assert not store.event(event)
    text = (tmp_path / 'events.jsonl').read_text()
    assert json.loads(text)['internet_ok'] is True
    assert all(value not in text for value in ('not_for_log', '1234567890', 'hidden_value'))
    store.journal = lambda row: logs.append_decision(tmp_path / 'absent', row)
    assert store.event(dict(event, seq=2))
    assert store.state()['latest']['seq'] == 2


@pytest.mark.parametrize('custom', [False, True])
def test_shell_output_selection(tmp_path, custom):
    repo = Path(__file__).resolve().parents[3]
    (tmp_path / 'src').symlink_to(repo / 'src')
    (tmp_path / 'tools').symlink_to(repo / 'tools')
    target = tmp_path / 'custom output'
    args = [str(target)] if custom else []
    script = 'set -eu; source tools/c_link_eval/p0_logs.sh; test "$1" = internet-moving'
    subprocess.run(['bash', '-c', script, 'test', *args, 'internet-moving'],
                   cwd=tmp_path, check=True, env={'PATH': os.environ['PATH']})
    if custom:
        assert target.is_dir() and not (target / logs.MARK).exists()
    else:
        assert len(list(tmp_path.glob('log/C/gazebo/*/*/.c-log-complete'))) == 1
