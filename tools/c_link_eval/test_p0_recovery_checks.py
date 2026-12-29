"""p0_recovery_checks 가 ROS·네트워크 없이 돌고, 깨진 동작을 실제로 잡는지 본다."""
import json
from pathlib import Path
import socket
import subprocess
import sys
import threading

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))

import p0_recovery_checks as p0  # noqa: E402,I100

NAMES = [
    'restart.open_mission_restored',
    'restart.locked_for_operator',
    'restart.unconfirmed_goal_not_republished',
    'restart.dispatch_requests_refused',
    'restart.second_restart_same_mission',
    'restart.cancel_request_survives',
    'restart.closed_cancel_stays_closed',
    'server_outage.mission_continues',
    'server_outage.feed_fails_without_blocking',
    'server_outage.backlog_delivered_in_order_after_recovery',
    'server_outage.mission_unchanged_after_recovery',
    'contrast.cctv_loss_cancels_the_goal',
    'contrast.internet_loss_cancels_the_goal',
]


@pytest.fixture(autouse=True)
def offline(monkeypatch):
    """소켓 연결, 프로세스 실행, ROS import 가 한 번이라도 있으면 실패한다."""
    def refuse(*args, **kwargs):
        raise AssertionError('network or process use in an offline check')

    for name in ('connect', 'connect_ex', 'bind'):
        monkeypatch.setattr(socket.socket, name, refuse)
    monkeypatch.setattr(socket, 'create_connection', refuse)
    monkeypatch.setattr(subprocess, 'Popen', refuse)
    monkeypatch.setattr(subprocess, 'run', refuse)
    monkeypatch.delenv('ANTHROPIC_API_KEY', raising=False)
    before = set(sys.modules)
    yield
    assert not {m for m in set(sys.modules) - before if m.split('.')[0] == 'rclpy'}


def by_name(report):
    return {c['name']: c for c in report['checks']}


def failed(report):
    return sorted(c['name'] for c in report['checks'] if not c['passed'])


def test_every_check_passes_with_evidence_and_no_worker_threads():
    threads = threading.active_count()
    report = p0.run()
    assert [c['name'] for c in report['checks']] == NAMES
    assert failed(report) == [] and report['passed'] is True
    assert all(c['evidence'] for c in report['checks'])
    assert (report['network'], report['ros']) == ('none', 'none')
    assert threading.active_count() == threads
    json.dumps(report)      # 그대로 JSON 으로 쓸 수 있다


def test_restart_evidence_is_the_same_mission_from_the_file():
    c = by_name(p0.run())
    opened = c['restart.open_mission_restored']['evidence']
    assert opened['before']['phase'] == 'moving' and not opened['before']['recovering']
    assert opened['after']['mid'] == opened['before']['mid']
    assert (opened['after']['recovering'], opened['after']['reason']) == (True, 'restart')
    assert opened['tables']['runs'] == 2 and opened['tables']['events'] > 0
    goal = c['restart.unconfirmed_goal_not_republished']['evidence']
    assert goal['moves_after'] == goal['moves_before'] and len(goal['moves_before']) == 1
    assert 'move' not in goal['sent_after_restart']
    closed = c['restart.closed_cancel_stays_closed']['evidence']
    assert closed['after']['phase'] == 'cancelled' and len(closed['moves']) == 1


def test_server_outage_evidence_keeps_the_mission_and_delivers_the_backlog():
    c = by_name(p0.run())
    during = c['server_outage.mission_continues']['evidence']
    assert during['state']['phase'] == 'moving' and during['sent'] == ['move']
    assert during['block'] == ['', '', ''] and during['lost'] == ''
    queue = c['server_outage.feed_fails_without_blocking']['evidence']
    assert queue['pending'] >= 2 and queue['dropped'] == 0
    assert queue['post_attempts'] > queue['delivered_before_outage']
    after = c['server_outage.backlog_delivered_in_order_after_recovery']['evidence']
    assert after['pending'] == 0 and after['last_seq'] == [after['feed_seq']]
    assert after['delivered'] == after['feed_seq'] and after['rejected'] == 0


def test_observation_loss_is_told_apart_from_the_server_outage():
    c = by_name(p0.run())
    for name, reason in (('cctv', 'cctv_lost'), ('internet', 'internet_lost')):
        loss = c[f'contrast.{name}_loss_cancels_the_goal']['evidence']
        assert loss['sent'] == ['move', 'cancel'] and loss['block'][2] == reason
        assert (loss['state']['phase'], loss['state']['reason']) == ('operator_wait', reason)
        assert loss['feed_pending'] == 0 and loss['server_events'] > 0    # 서버는 살아 있었다
    assert c['contrast.cctv_loss_cancels_the_goal']['evidence']['cancel_after_sec'] >= 1.9


# ---- 깨진 동작을 넣으면 해당 점검이 실패해야 한다 (점검이 빈 통과가 아님을 본다)

def test_a_goal_published_again_after_restart_fails_the_restart_checks(monkeypatch):
    restart = p0.Rig.restart

    def republish(self):
        restart(self)
        self.sent.append({'kind': 'move', 'goal': self.state.goal})

    monkeypatch.setattr(p0.Rig, 'restart', republish)
    report = p0.run()
    assert report['passed'] is False
    assert 'restart.unconfirmed_goal_not_republished' in failed(report)
    assert 'restart.closed_cancel_stays_closed' in failed(report)
    assert not [n for n in failed(report) if n.startswith(('server_outage', 'contrast'))]


def test_a_mission_lost_on_restart_fails_the_restart_checks(monkeypatch):
    def fresh_db(self):
        self.bridge.close()
        self.path = self.path + '.new'
        self.bridge = self.make()

    monkeypatch.setattr(p0.Rig, 'restart', fresh_db)
    names = failed(p0.run())
    assert 'restart.open_mission_restored' in names
    assert 'restart.locked_for_operator' in names


def test_a_server_outage_that_stops_the_mission_fails(monkeypatch):
    """기록 서버 실패를 관측 상실처럼 다루는 구현이면 실패해야 한다."""
    block = p0.oc.OnboardControl.block

    def coupled(self, mono):
        pending = getattr(self.feed, 'pending', 0)
        return ('', '', p0.oc.INTERNET_LOST) if pending else block(self, mono)

    monkeypatch.setattr(p0.oc.OnboardControl, 'block', coupled)
    names = failed(p0.run())
    assert 'server_outage.mission_continues' in names
    assert 'server_outage.mission_unchanged_after_recovery' in names


def test_a_feed_that_never_recovers_fails_the_delivery_check(monkeypatch):
    post = p0.Server.post

    def stuck(self, host, port, path, body, token):
        if self.tried >= 2:
            self.up = False
        return post(self, host, port, path, body, token)

    monkeypatch.setattr(p0.Server, 'post', stuck)
    names = failed(p0.run())
    assert 'server_outage.backlog_delivered_in_order_after_recovery' in names
    assert 'server_outage.mission_continues' not in names


def test_a_feed_that_raises_into_the_caller_is_a_failed_scenario(monkeypatch):
    def broken(self):
        raise RuntimeError('feed broke')

    monkeypatch.setattr(p0.decision_feed.DecisionFeed, 'step', broken)
    report = p0.run()
    ran = by_name(report)['server_outage.ran']
    assert not ran['passed'] and 'feed broke' in ran['evidence']['error']
    assert report['passed'] is False


def test_an_observation_loss_that_is_ignored_fails_the_contrast(monkeypatch):
    monkeypatch.setattr(p0.oc.OnboardControl, 'block', lambda self, mono: ('', '', ''))
    names = failed(p0.run())
    assert names == ['contrast.cctv_loss_cancels_the_goal',
                     'contrast.internet_loss_cancels_the_goal']


def test_no_checks_at_all_is_not_a_pass(monkeypatch):
    for name in ('restart_open', 'restart_cancel', 'server_outage', 'observation_loss'):
        monkeypatch.setattr(p0, name, lambda checks, folder: None)
    assert p0.run()['passed'] is False


# ---- 명령줄

def test_main_prints_json_writes_a_new_file_and_returns_zero(tmp_path, capsys):
    out = tmp_path / 'recovery.json'
    assert p0.main(['--out', str(out)]) == 0
    printed = json.loads(capsys.readouterr().out)
    assert printed == json.loads(out.read_text(encoding='utf-8'))
    assert [c['name'] for c in printed['checks']] == NAMES
    with pytest.raises(FileExistsError):    # 이전 결과를 덮어쓰지 않는다
        p0.main(['--out', str(out)])


def test_main_returns_one_when_a_check_fails(monkeypatch, capsys):
    monkeypatch.setattr(p0.oc.OnboardControl, 'block', lambda self, mono: ('', '', ''))
    assert p0.main([]) == 1
    assert json.loads(capsys.readouterr().out)['passed'] is False


def test_the_databases_are_temporary(tmp_path, monkeypatch):
    seen = []
    real = p0.tempfile.TemporaryDirectory

    def watched(*args, **kwargs):
        folder = real(*args, dir=tmp_path, **kwargs)
        seen.append(Path(folder.name))
        return folder

    monkeypatch.setattr(p0.tempfile, 'TemporaryDirectory', watched)
    assert p0.run()['passed']
    assert len(seen) == 1 and not seen[0].exists() and not list(tmp_path.iterdir())
