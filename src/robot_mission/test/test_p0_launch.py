"""P0 launch arguments of mission.launch.py (plan() only: no ROS, no Gazebo, no node)."""

import importlib.util
from pathlib import Path

import pytest

import yaml

PKG = Path(__file__).resolve().parents[1]
DEMO = str(PKG / 'config' / 'mission.gazebo_demo.yaml')
P0_KEYS = {'p0_enabled', 'p0_locker', 'p0_haiku'}
LOCKER_KEYS = {'sim_locker_enabled', 'point_handover'}


def _load_launch():
    spec = importlib.util.spec_from_file_location(
        'mission_launch_p0', PKG / 'launch' / 'mission.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


ML = _load_launch()


def plan(env='gazebo', **kwargs):
    kwargs.setdefault('params_file', DEMO)
    return ML.plan(env, **kwargs)


def mission(nodes):
    """(params file, launch dict) of mission_node, which is always last."""
    node = nodes[-1]
    assert node['executable'] == 'mission_node' and len(node['parameters']) == 2
    return node['parameters']


@pytest.mark.parametrize('env', ML.ENVS)
def test_default_passes_no_p0_parameter_and_plan_is_unchanged(env):
    file = str(PKG / 'config' / f'mission.{env}.yaml')
    nodes = plan(env, params_file=file)
    assert nodes == plan(env, params_file=file, p0='false', p0_locker='false',
                         p0_haiku='false')
    for node in nodes:
        for item in node['parameters']:
            if isinstance(item, dict):
                assert not (P0_KEYS | LOCKER_KEYS) & set(item)
    assert mission(nodes)[0] == file


def test_default_gazebo_mission_dict_is_the_old_one():
    assert mission(plan())[1] == {
        'env': 'gazebo', 'use_sim_time': True, 'db_path': ':memory:',
        'demo_approve_once': False}


def test_p0_passes_three_bools_after_the_demo_file():
    file, params = mission(plan(p0='true'))
    assert file == DEMO
    assert {k: params[k] for k in P0_KEYS} == {
        'p0_enabled': True, 'p0_locker': False, 'p0_haiku': False}
    assert all(type(params[k]) is bool for k in P0_KEYS)
    assert not LOCKER_KEYS & set(params)
    assert params['env'] == 'gazebo' and params['use_sim_time'] is True
    assert [n['executable'] for n in plan(p0='true')] == ['mission_node']
    assert plan(p0='true')[-1]['remappings'] == []


def test_p0_haiku_passes_only_the_flag():
    plain, haiku = mission(plan(p0='true'))[1], mission(plan(p0='true', p0_haiku='true'))[1]
    assert haiku['p0_haiku'] is True
    assert {**haiku, 'p0_haiku': False} == plain
    assert not any('key' in k.lower() for k in haiku)


def test_p0_locker_adds_the_locker_and_the_demo_front_handover():
    params = mission(plan(p0='true', p0_locker='true'))[1]
    assert params['p0_enabled'] is True and params['p0_locker'] is True
    assert params['sim_locker_enabled'] is True
    point = params['point_handover']
    # ROS reads a double array only when every value is a float
    assert point == [-0.40, 2.9, 0.0] and all(type(v) is float for v in point)
    # the file itself keeps its own handover point; the launch dict comes after it
    demo = yaml.safe_load(Path(DEMO).read_text(encoding='utf-8'))['/**']['ros__parameters']
    assert demo['point_handover'] == [0.2, 2.9, 0.0]
    assert plan(p0='true', p0_locker='true')[-1]['parameters'][0] == DEMO


def test_all_three_together():
    params = mission(plan(p0='true', p0_locker='true', p0_haiku='true'))[1]
    assert {k: params[k] for k in P0_KEYS} == dict.fromkeys(P0_KEYS, True)
    assert params['sim_locker_enabled'] is True


@pytest.mark.parametrize('extra', [{'p0_locker': 'true'}, {'p0_haiku': 'true'},
                                   {'p0_locker': 'true', 'p0_haiku': 'true'}])
def test_locker_and_haiku_need_p0(extra):
    with pytest.raises(ValueError, match='need p0'):
        plan(**extra)


@pytest.mark.parametrize('env', ['mock', 'real'])
def test_p0_is_gazebo_only(env):
    with pytest.raises(ValueError, match='gazebo only'):
        plan(env, params_file=str(PKG / 'config' / f'mission.{env}.yaml'), p0='true')


def test_p0_needs_sim_time():
    with pytest.raises(ValueError, match='use_sim_time must be true'):
        plan(p0='true', use_sim_time='false')
    assert mission(plan(p0='true', use_sim_time='true'))[1]['use_sim_time'] is True
    # without p0 the old gazebo choice stays allowed
    assert mission(plan(use_sim_time='false'))[1]['use_sim_time'] is False


@pytest.mark.parametrize('name', ML.P0_ARGS)
@pytest.mark.parametrize('value', ['auto', 'True', '1', ''])
def test_p0_arguments_are_true_or_false_only(name, value):
    with pytest.raises(ValueError, match=name):
        plan(**{'p0': 'true', name: value})


def test_p0_keeps_the_other_gazebo_refusals_and_overrides():
    for extra in ({'use_fake_b': 'true'}, {'demo_clock': 'true'},
                  {'demo_approve_once': 'true'}):
        with pytest.raises(ValueError, match='mock only'):
            plan(p0='true', **extra)
    params = mission(plan(p0='true', d_tcp_enable='false', d_tcp_port='18765',
                          db_path='/tmp/x.db'))[1]
    assert (params['d_tcp_enable'], params['d_tcp_port'], params['db_path']) == (
        False, 18765, '/tmp/x.db')


def test_p0_needs_an_explicit_params_file():
    with pytest.raises(ValueError, match='params_file'):
        ML.pick_params_file('gazebo', '', 'true')
    assert ML.pick_params_file('gazebo', DEMO, 'true') == DEMO
    assert ML.pick_params_file('gazebo', DEMO, 'false') == DEMO
    assert ML.pick_params_file('mock', '/x/custom.yaml') == '/x/custom.yaml'


def test_default_params_file_is_still_the_installed_one(monkeypatch):
    monkeypatch.setattr(ML, 'default_params_file', lambda env: f'/share/mission.{env}.yaml')
    for env in ML.ENVS:
        assert ML.pick_params_file(env, '') == f'/share/mission.{env}.yaml'
        assert ML.pick_params_file(env, '', 'false') == f'/share/mission.{env}.yaml'


def test_launch_declares_and_forwards_the_three_arguments():
    source = (PKG / 'launch' / 'mission.launch.py').read_text(encoding='utf-8')
    assert ML.P0_ARGS == ('p0', 'p0_locker', 'p0_haiku')
    for name in ML.P0_ARGS:
        assert f"DeclareLaunchArgument('{name}', default_value='false'" in source
    assert 'for name in names + P0_ARGS}' in source


def test_pi_decisions_require_real_gazebo_inputs():
    assert 'gazebo_pi' not in mission(plan())[1]
    params = mission(plan(gazebo_pi='true'))[1]
    assert params['gazebo_pi'] and params['use_sim_time']
    assert not params['demo_approve_once']
    for options in (dict(env='real'), dict(env='mock'), dict(p0='true'),
                    dict(params_file=''), dict(use_sim_time='false'), dict(use_fake_b='true')):
        with pytest.raises(ValueError):
            plan(gazebo_pi='true', **options)
