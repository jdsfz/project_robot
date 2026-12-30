"""No device or network access."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import pi_fleet as fleet
import pi_host_check as host


def results():
    return {r: dict(role=r, verdict='OK', mode='pre-install', checks=[{'status': 'OK'}],
                    inventory=dict(board_id=str(i)*32, processes=[]))
            for i, r in enumerate(fleet.ROLES)}


def test_inventory(tmp_path):
    proc = tmp_path / 'proc'
    (proc / 'device-tree').mkdir(parents=True)
    (proc / 'device-tree/serial-number').write_bytes(b'0123ABCD\0')
    (proc / '7').mkdir()
    (proc / '7/cmdline').write_bytes(b'/usr/bin/python3\0/bin/raspbot_driver\0private\0')
    expected = hashlib.sha256(b'robot_mission:board:0123abcd').hexdigest()[:32]
    assert host.inventory(tmp_path) == {'board_id': expected, 'processes': ['raspbot_driver']}


def test_review():
    rows = results()
    assert not fleet.assess(rows)
    rows['robot-pi']['inventory']['processes'] = ['mission_node']
    rows['sub-pi']['inventory']['board_id'] = '0'*32
    rows['cctv-pi']['inventory']['board_id'] = None
    rows['cctv-pi']['verdict'] = '미확인'
    assert len(fleet.assess(rows)) == 4


@pytest.mark.parametrize('bad', ['-oProxyCommand=x', 'a b', 'a;ls', 'a@-x', 'a@b@c'])
def test_preview(monkeypatch, bad):
    monkeypatch.setattr(fleet.subprocess, 'run', lambda *a, **k: pytest.fail('network'))
    assert fleet.main([]) == 0
    with pytest.raises(SystemExit):
        fleet.main(['--collect', '--sub-pi=' + bad])


@pytest.mark.parametrize('case', ['ok', 'timeout', 'ssh', 'wrong_role', 'malformed', 'bad_exit'])
def test_probe(monkeypatch, case):
    def fake(cmd, **kwargs):
        assert '-oStrictHostKeyChecking=yes' in cmd and '-oBatchMode=yes' in cmd
        assert kwargs['input'] == (fleet.HERE / 'pi_host_check.py').read_bytes()
        if case == 'timeout':
            raise subprocess.TimeoutExpired(cmd, 90)
        row = results()['sub-pi' if case == 'wrong_role' else 'robot-pi']
        return subprocess.CompletedProcess(cmd, {'ssh': 255, 'bad_exit': 1}.get(case, 0),
                                           'bad' if case == 'malformed' else json.dumps(row))
    monkeypatch.setattr(fleet.subprocess, 'run', fake)
    assert ('error' in fleet.probe('robot-pi', 'user@robot-pi', False)) == (case != 'ok')


def test_partial_failure(tmp_path, monkeypatch):
    monkeypatch.setattr(fleet, 'HERE', tmp_path / 'tools/c_link_eval')
    rows = results()
    rows['sub-pi'] = {'error': 'offline'}
    monkeypatch.setattr(fleet, 'probe', lambda r, t, p: rows[r])
    assert fleet.main(['--collect']) == 1
    folder, = (tmp_path / 'log/C/field').iterdir()
    assert folder.stat().st_mode & 0o077 == 0
    assert len(list(folder.glob('*.json'))) == 4
    summary = json.loads((folder / 'summary.json').read_text())
    assert summary['issues'] == ['sub-pi offline'] and not summary['motion_authorized']


def test_combined_report(tmp_path, monkeypatch):
    monkeypatch.setattr(fleet, 'HERE', tmp_path / 'tools/c_link_eval')
    monkeypatch.setattr(fleet, 'probe', lambda r, t, p: results()[r])
    monkeypatch.delenv('ROS_DOMAIN_ID', raising=False)
    with pytest.raises(SystemExit):
        fleet.main(['--collect', '--inputs'])
    monkeypatch.setenv('ROS_DOMAIN_ID', '40')
    data = {'verdict': 'FAIL', 'mission_inputs': {'ok': False},
            'streams': [{'topic': '/robot/status', 'ok': False, 'count': 0}]}

    def fake(cmd, **kwargs):
        assert '--include-observations' in cmd and '--check-mission-inputs' in cmd
        return subprocess.CompletedProcess(cmd, 1, json.dumps(data))

    monkeypatch.setattr(fleet.subprocess, 'run', fake)
    assert fleet.main(['--collect', '--inputs']) == 1
    folder, = (tmp_path / 'log/C/field').iterdir()
    report = (folder / 'report.md').read_text()
    assert '/robot/status | 0 | FAIL' in report and '도메인 40' in report
    assert report.count('미확인') == 4
    assert json.loads((folder / 'inputs.json').read_text()) == data
