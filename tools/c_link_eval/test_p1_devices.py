"""p1_devices 시험. ROS·Gazebo·Pi 없이 프로세스 안 모의만 본다 (C 임의)."""

import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))

import p0_devices as p0  # noqa: E402,I100
import p1_devices as p1  # noqa: E402


def roles(fault):
    return p1.run(fault)['roles']


def states(fault):
    return {name: role['response']['state'] for name, role in roles(fault).items()}


def test_baseline_three_roles_online_with_counts():
    out = roles('baseline')
    assert list(out) == ['robot-pi', 'sub-pi', 'cctv-pi']
    for name, role in out.items():
        assert role['role'] == p0.ROLES[name]['role']
        assert role['response']['state'] == 'ONLINE' and role['response']['answered']
        assert set(role['observation']['rx'].values()) == {p1.MESSAGES}
        assert role['observation']['zero'] == [] and role['handling']['zero_topic_owner'] == {}


def test_each_role_keeps_response_observation_and_handling_apart():
    for fault in p1.FAULTS:
        for role in roles(fault).values():
            assert set(role) == {'role', 'response', 'observation', 'handling'}
            assert set(role['response']) == {'state', 'answered', 'timeline', 'age_sec',
                                             'boot_changes'}
            assert set(role['observation']) == {'rx', 'zero'}
            assert role['handling']['mission_node'] == p1.NOT_CONSUMED
            assert role['response']['state'] in role['handling']['device_monitor']


def test_pi4_swap_flags_both_pi4_roles_only():
    assert states('pi4_swap') == {'robot-pi': 'ONLINE', 'sub-pi': 'BOARD_MISMATCH',
                                  'cctv-pi': 'BOARD_MISMATCH'}


def test_duplicate_responder_hides_the_report():
    out = roles('duplicate')
    assert out['sub-pi']['response']['state'] == 'DUPLICATE'
    assert out['sub-pi']['response']['answered'] is False
    assert out['sub-pi']['observation'] == {'rx': None, 'zero': []}
    assert {out[n]['response']['state'] for n in ('robot-pi', 'cctv-pi')} == {'ONLINE'}


def test_rx_zero_stays_online_but_the_observation_shows_it():
    out = roles('rx_zero')
    assert set(states('rx_zero').values()) == {'ONLINE'}       # 응답과 관측은 다른 것이다
    sub = out['sub-pi']
    assert sub['observation']['rx']['/odom'] == 0 and sub['observation']['zero'] == ['/odom']
    assert sub['observation']['rx']['/tf'] == p1.MESSAGES
    assert sub['handling']['zero_topic_owner'] == {'/odom': p1.OWNERS['/odom']}
    assert out['robot-pi']['observation']['zero'] == []         # /odom 은 sub-pi 만 본다


def test_responder_stop_goes_offline_only_after_the_timeout():
    cctv = roles('responder_stop')['cctv-pi']
    assert cctv['response']['state'] == 'OFFLINE' and not cctv['response']['answered']
    assert cctv['observation']['rx'] is None
    timeline = cctv['response']['timeline']
    assert timeline[0] == 'ONLINE' and timeline[-1] == 'OFFLINE'    # 한동안 옛 보고로 ONLINE
    assert set(states('responder_stop').values()) == {'ONLINE', 'OFFLINE'}


def test_restart_is_duplicate_until_the_old_instance_expires_then_counts_a_boot():
    robot = roles('restart')['robot-pi']
    timeline = robot['response']['timeline']
    assert timeline[0] == 'DUPLICATE' and timeline[-1] == 'ONLINE'
    assert robot['response']['boot_changes'] == 1
    assert roles('baseline')['robot-pi']['response']['boot_changes'] == 0


def test_every_watched_topic_has_an_owner_note():
    watched = {topic for cfg in p0.ROLES.values() for topic in cfg['watch']}
    assert watched <= set(p1.OWNERS)


def test_unknown_fault_is_refused():
    with pytest.raises(ValueError):
        p1.run('real')


def test_main_needs_gazebo_flag_and_never_touches_ros(monkeypatch, capsys):
    monkeypatch.setitem(sys.modules, 'rclpy', None)     # import 하면 ImportError
    assert p1.main([]) == 2
    captured = capsys.readouterr()
    assert '시작 거부' in captured.err and captured.out == ''
    assert p1.main(['--gazebo']) == 0
    data = json.loads(capsys.readouterr().out)
    assert data['simulated'] is True and data['limits'] == list(p1.LIMITS)
    assert [f['fault'] for f in data['faults']] == list(p1.FAULTS)
    assert any('같은 토픽' in text for text in data['limits'])


def test_main_runs_only_the_chosen_faults(capsys):
    assert p1.main(['--gazebo', '--fault', 'pi4_swap', '--fault', 'restart']) == 0
    data = json.loads(capsys.readouterr().out)
    assert [f['fault'] for f in data['faults']] == ['pi4_swap', 'restart']
    assert all(f['injected'] == p1.INJECTED[f['fault']] for f in data['faults'])
