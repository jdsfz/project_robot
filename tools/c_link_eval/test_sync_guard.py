from types import SimpleNamespace
from unittest.mock import Mock

import pytest

import sync_guard as guard


@pytest.mark.parametrize('cause', ['preflight', 'ram', 'rss', 'deadline', 'exit'])
def test_guard_cleanup(tmp_path, monkeypatch, cause):
    args = SimpleNamespace(out=tmp_path/'session', gui=True, detour=False, seconds=12,
                           a_input='mock', peer=['dummy'])
    mem = dict(available_mib=20000, swap_total_mib=4096, swap_used_mib=0)
    low = dict(mem, available_mib=500)
    server, gui, trial = [Mock() for _ in range(3)]
    for p in server, gui, trial:
        p.poll.return_value = None
    if cause == 'exit':
        trial.poll.return_value = trial.returncode = 7
    launch = Mock(side_effect=[server, gui, trial])
    stopped = []
    monkeypatch.setattr(guard.subprocess, 'Popen', launch)
    monkeypatch.setattr(guard, 'stop_group', stopped.append)
    monkeypatch.setattr(guard, 'time', SimpleNamespace(
        monotonic=Mock(side_effect=[0, 0, 9, 13]), sleep=lambda _: None))
    monkeypatch.setattr(guard, 'snapshot', Mock(side_effect=[
        low if cause == 'preflight' else mem, mem, low if cause == 'ram' else mem]))
    monkeypatch.setattr(guard, 'group_rss_mib', Mock(side_effect=[
        500, 500, 4000 if cause == 'rss' else 500, 2500]))
    if cause == 'exit':
        assert guard.supervise(args) == 7
    else:
        with pytest.raises(TimeoutError if cause == 'deadline' else RuntimeError):
            guard.supervise(args)
    if cause == 'preflight':
        launch.assert_not_called()
    else:
        assert stopped == [trial, gui, server]
        for call in launch.call_args_list:
            assert call.kwargs['start_new_session']
            assert call.kwargs['env']['ROS_DOMAIN_ID'] == '153'


def test_repeated_interrupt_during_cleanup(tmp_path, monkeypatch):
    handlers = {}
    monkeypatch.setattr(guard.signal, 'signal', handlers.__setitem__)
    monkeypatch.setattr(guard.sys, 'argv', ['guard', str(tmp_path/'run'), '--gui'])
    monkeypatch.setattr(guard, 'snapshot', lambda: dict(
        available_mib=20000, swap_total_mib=0, swap_used_mib=0))
    server, gui = Mock(), Mock()
    monkeypatch.setattr(guard.subprocess, 'Popen', Mock(side_effect=[server, gui]))
    stopped = []

    def interrupt(*_):
        handlers[guard.signal.SIGINT](guard.signal.SIGINT, None)
        return 100

    def clean(proc):
        interrupt()
        stopped.append(proc)

    monkeypatch.setattr(guard, 'group_rss_mib', interrupt)
    monkeypatch.setattr(guard, 'stop_group', clean)
    monkeypatch.setattr(guard, 'time', SimpleNamespace(monotonic=lambda: 0., sleep=interrupt))
    server.poll.return_value = gui.poll.return_value = None
    with pytest.raises(SystemExit) as exit_info:
        guard.main()
    assert exit_info.value.code == 130
    assert stopped == [gui, server]
