"""
P3-1: a real run refuses simulation switches, simulated inputs and automatic approval.

One rule set (robot_mission.real_guard) is checked in the four places that use it, with
the same params file each time: the guard itself, mission.launch.py (plan), the offline
tools/c_link_eval/real_preflight.py and the actual MissionNode start. The node starts
only on a leased localhost ROS domain with a fake onboard judge; no robot, no Gazebo.

Every value here is a test value, not a real one (C 임의, 다른 파트 미합의).
"""

import importlib.util
from pathlib import Path
import sys

import pytest
from robot_mission import a_link, real_guard
import yaml

PKG = Path(__file__).resolve().parents[1]
CONFIG = PKG / 'config'
TOOLS = PKG.parents[1] / 'tools' / 'c_link_eval'

# A filled real file: test-only values, different from every Gazebo point.
REAL = {
    'env': 'real', 'map_frame': 'map', 'nav_action': '/navigate_to_pose',
    'point_base': [10.5, 20.5, 0.0], 'point_handover': [11.5, 21.5, 1.0],
    'sim_handover_point': 'test_only_bay', 'sim_map_version': 'test_only_map',
    'sim_config_version': 'test_only_cfg', 'sim_loaded': True, 'sim_min_battery': 0.3,
    'sim_frame_timeout_ns': 1500000000, 'sim_response_timeout_ns': 3000000000,
    'sim_stop_timeout_ns': 5000000000}
# Simulation things given through the config; every user of the guard must refuse them.
UNSAFE_REAL = [('heartbeat_enable', False), ('sim_min_battery', 0.0),
               ('sim_handover_point', 'gz_classroom_front_sign'),
               ('sim_handover_point', 'gz_classroom_b_front'),
               ('sim_config_version', 'mission.gazebo.yaml_2026-12-20'),
               ('sim_config_version', 'mission.gazebo_demo.yaml_2026-12-22')]
REFUSED = UNSAFE_REAL + [
    ('gazebo_pi', True),
    ('use_sim_time', True), ('demo_approve_once', True),
    ('p0_enabled', True), ('p0_haiku', True), ('p0_locker', True),
    ('sim_locker_enabled', True),
    ('sim_battery', 0.9), ('sim_sensors_ok', True), ('sim_sensors_ok', False),
    ('point_locker', [1.0, 2.0, 0.0]),
    ('sim_frame_receipt_timeout_ns', 2000000000), ('sim_receipt_stale_grace_ns', 500000000),
]
# The same names switched off on purpose: a real run may say so.
ALLOWED = [('use_sim_time', False), ('demo_approve_once', False), ('p0_enabled', False),
           ('p0_haiku', False), ('p0_locker', False), ('sim_locker_enabled', False),
           ('sim_receipt_stale_grace_ns', 0)]
IDS = [f'{key}={value}' for key, value in REFUSED]
ALLOWED_IDS = [f'{key}={value}' for key, value in ALLOWED]
SIM_ENV = [(name, '1') for name in real_guard.SIM_ENVIRON] + [('P2_GAZEBO', 'true')]


def _load_launch():
    spec = importlib.util.spec_from_file_location(
        'mission_launch_p3', PKG / 'launch' / 'mission.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


ML = _load_launch()


def write(tmp_path, extra=(), name='real.yaml', **change):
    path = tmp_path / name
    values = {**REAL, **dict(extra), **change}
    path.write_text(yaml.safe_dump({'/**': {'ros__parameters': values}}), encoding='utf-8')
    return path


def keys(found):
    return [key for key, _ in found]


@pytest.fixture
def preflight():
    if not (TOOLS / 'real_preflight.py').is_file():
        pytest.skip('tools/c_link_eval is not part of this checkout')
    sys.path.insert(0, str(TOOLS))
    try:
        import real_preflight
        yield real_preflight
    finally:
        sys.path.remove(str(TOOLS))


# ------------------------------------------------------------------ the guard
@pytest.mark.parametrize('key,value', REFUSED, ids=IDS)
def test_guard_refuses_each_simulation_value_for_real_only(key, value):
    assert keys(real_guard.problems('real', {**REAL, key: value})) == [key]
    for env in ('mock', 'gazebo', 'other'):
        assert real_guard.problems(env, {**REAL, key: value}, {'P2_GAZEBO': '1'}) == []


@pytest.mark.parametrize('key,value', ALLOWED, ids=ALLOWED_IDS)
def test_guard_allows_the_switches_set_to_off(key, value):
    assert real_guard.problems('real', {**REAL, key: value}, {}) == []


def test_a_filled_real_config_and_no_input_at_all_pass_the_guard():
    assert real_guard.problems('real', REAL, {}) == []
    assert real_guard.problems('real', {}) == []   # declared defaults are not inputs


@pytest.mark.parametrize('value', ['false', 'true', 0, 1, None, 0.0])
def test_a_switch_must_be_exactly_false(value):
    for key in real_guard.SIM_SWITCHES + real_guard.AUTO_APPROVAL:
        assert keys(real_guard.problems('real', {key: value})) == [key]


@pytest.mark.parametrize('key,value', [
    ('sim_receipt_stale_grace_ns', 0.0), ('sim_receipt_stale_grace_ns', False),
    ('sim_receipt_stale_grace_ns', None), ('sim_frame_receipt_timeout_ns', 0),
    ('sim_frame_receipt_timeout_ns', False), ('sim_frame_receipt_timeout_ns', 'null')])
def test_tuning_must_be_exactly_off(key, value):
    assert keys(real_guard.problems('real', {key: value})) == [key]
    assert real_guard.problems('real', {'sim_frame_receipt_timeout_ns': None}) == []


def test_every_named_simulation_thing_is_in_the_guard():
    names = (real_guard.SIM_SWITCHES + real_guard.AUTO_APPROVAL + real_guard.SIM_INPUTS
             + tuple(real_guard.SIM_TUNING))
    assert set(names) == {key for key, _ in REFUSED[len(UNSAFE_REAL):]} | {'use_fake_b', 'demo_clock'}
    assert len(names) == len(set(names))
    found = real_guard.problems('real', {name: True for name in names})
    assert keys(found) == list(names)
    assert all(key in reason and 'env=real' in reason for key, reason in found)


@pytest.mark.parametrize('name,value', SIM_ENV)
def test_environment_switches(name, value):
    found = real_guard.problems('real', REAL, {name: value})
    assert keys(found) == [name] and f'{name}={value}' in found[0][1]
    assert real_guard.problems('real', REAL) == []        # None: not looked at
    for off in ('', '0', ' 0 '):
        assert real_guard.problems('real', REAL, {name: off}) == []
    assert real_guard.problems('gazebo', REAL, {name: value}) == []


def test_reasons_kept_from_the_older_checks_are_word_for_word():
    good = {'sim_defaults': [], 'points': {'base': [1, 2, 0], 'handover': [3, 4, 0]},
            'map_frame': 'map', 'nav_action': '/n', 'status_timeout_sec': 2.0,
            'stop_speed_mps': 0.02, 'stop_hold_sec': 0.5}
    old = a_link.startup_problems('real', use_sim_time=True, demo_approve_once=True, **good)
    new = [reason for _, reason in real_guard.problems(
        'real', {'use_sim_time': True, 'demo_approve_once': True})]
    assert sorted(old) == sorted(new)
    assert real_guard.unseen(real_guard.problems('real', {'use_sim_time': True}), old) == []


def test_unseen_matches_whole_names_only():
    found = [('sim_battery', 'a'), ('p0_enabled', 'b'), ('env', 'c')]
    assert real_guard.unseen(found, ['sim_battery_low is fine', 'xp0_enabled']) == ['a', 'b', 'c']
    assert real_guard.unseen(found, ['got sim_battery: 1', 'needs p0_enabled.']) == ['c']
    assert real_guard.unseen(found, []) == ['a', 'b', 'c']


@pytest.mark.parametrize('named,refused', [
    ('gazebo', True), ('mock', True), ('', True), (1, True), ('real', False), (None, False)])
def test_params_file_of_another_env(named, refused):
    params = {} if named is None else {'env': named}
    assert (real_guard.file_env_problem('real', params) is not None) is refused
    assert real_guard.file_env_problem('gazebo', params) is None
    assert real_guard.file_env_problem('real', None) is None


def test_guard_is_plain_python_without_ros_or_yaml():
    source = Path(real_guard.__file__).read_text(encoding='utf-8')
    for banned in ('import rclpy', 'import yaml', 'import launch', 'open('):
        assert banned not in source


# ------------------------------------------------------------------ the launch plan
def plan(path, **kw):
    return ML.plan('real', params_file=str(path), environ=kw.pop('environ', {}), **kw)


def test_launch_plans_a_clean_real_run_as_before(tmp_path):
    for path in (write(tmp_path), CONFIG / 'mission.real.yaml'):   # the shipped file too
        specs = plan(path, db_path='/tmp/x.db')
        assert [s['executable'] for s in specs] == ['mission_node']
        assert specs[0]['parameters'] == [str(path), {
            'env': 'real', 'use_sim_time': False, 'db_path': '/tmp/x.db',
            'demo_approve_once': False}]


@pytest.mark.parametrize('key,value', REFUSED, ids=IDS)
def test_launch_refuses_simulation_values_in_the_params_file(tmp_path, key, value):
    # Also where a launch value would override the file (use_sim_time, demo_approve_once).
    with pytest.raises(ValueError, match=rf'env=real: .*\b{key}\b'):
        plan(write(tmp_path, [(key, value)]))


@pytest.mark.parametrize('key,value', ALLOWED, ids=ALLOWED_IDS)
def test_launch_allows_the_switches_set_to_off(tmp_path, key, value):
    assert plan(write(tmp_path, [(key, value)]))


@pytest.mark.parametrize('name', ['mission.gazebo.yaml', 'mission.gazebo_demo.yaml',
                                  'mission.mock.yaml'])
def test_launch_refuses_a_simulation_config_file_for_real(name):
    with pytest.raises(ValueError, match='params file is written for env='):
        plan(CONFIG / name)


@pytest.mark.parametrize('name,value', SIM_ENV)
def test_launch_refuses_simulation_environment(tmp_path, name, value, monkeypatch):
    path = write(tmp_path)
    with pytest.raises(ValueError, match=f'environment {name}={value}'):
        plan(path, environ={name: value})
    monkeypatch.setenv(name, value)   # environ=None reads this process
    with pytest.raises(ValueError, match=f'environment {name}={value}'):
        ML.plan('real', params_file=str(path))
    monkeypatch.delenv(name)
    for other in real_guard.SIM_ENVIRON:
        monkeypatch.delenv(other, raising=False)
    assert ML.plan('real', params_file=str(path))


@pytest.mark.parametrize('body', [None, '- a\n- b\n', '/**: [1, 2]\n', 'a: [1\n'])
def test_launch_refuses_a_params_file_it_cannot_read(tmp_path, body):
    path = tmp_path / 'bad.yaml'
    if body is not None:
        path.write_text(body, encoding='utf-8')
    with pytest.raises(ValueError, match='cannot be read'):
        plan(path)


@pytest.mark.parametrize('kw', [{'demo_approve_once': 'true'}, {'demo_clock': 'true'},
                                {'use_fake_b': 'true'}, {'use_sim_time': 'true'},
                                {'p0': 'true'}, {'p0_locker': 'true'}, {'p0_haiku': 'true'}])
def test_launch_arguments_stay_refused(tmp_path, kw):
    with pytest.raises(ValueError):
        plan(write(tmp_path), **kw)


def test_launch_values_are_judged_by_the_guard_too(tmp_path):
    path = write(tmp_path)
    given = {'env': 'real', 'use_sim_time': False, 'demo_approve_once': False,
             'use_fake_b': False, 'demo_clock': False, 'p0_enabled': False}
    assert ML.real_problems(str(path), given, {}) == []
    for key in ('use_fake_b', 'demo_clock', 'p0_enabled', 'demo_approve_once'):
        assert any(key in reason for reason in ML.real_problems(
            str(path), {**given, key: True}, {})), key


def test_simulation_launches_are_unchanged(tmp_path):
    environ = {name: '1' for name in real_guard.SIM_ENVIRON}
    for env in ('mock', 'gazebo'):
        path = str(CONFIG / f'mission.{env}.yaml')
        assert ML.plan(env, params_file=path, environ=environ) == ML.plan(env, params_file=path)
    # A file that cannot be read is the node's business outside real, as before.
    assert ML.plan('gazebo', params_file=str(tmp_path / 'none.yaml'))


# ------------------------------------------------------------------ the offline preflight
@pytest.mark.parametrize('key,value', REFUSED, ids=IDS)
def test_preflight_refuses_simulation_values(tmp_path, preflight, key, value):
    result = preflight.report(write(tmp_path, [(key, value)]))
    assert result['verdict'] == 'FAIL'
    assert [e for e in result['errors'] if key in e], result['errors']
    assert not [e for e in result['errors'] if key not in e], result['errors']


@pytest.mark.parametrize('key,value', ALLOWED, ids=ALLOWED_IDS)
def test_preflight_allows_the_switches_set_to_off(tmp_path, preflight, key, value):
    result = preflight.report(write(tmp_path, [(key, value)]))
    assert result['errors'] == [] and result['verdict'] == 'OFFLINE_OK'


def test_preflight_looks_at_the_environment_only_when_asked(tmp_path, preflight, monkeypatch):
    path = write(tmp_path)
    monkeypatch.setenv('P2_GAZEBO', '1')
    assert preflight.report(path)['verdict'] == 'OFFLINE_OK'
    assert preflight.main(['--yaml', str(path), '--json']) == 0
    found = preflight.report(path, environ={'P1_BATTERY': '1'})
    assert found['verdict'] == 'FAIL' and 'P1_BATTERY' in found['errors'][0]
    assert preflight.main(['--yaml', str(path), '--json', '--check-env']) == 1
    monkeypatch.delenv('P2_GAZEBO')
    for name in real_guard.SIM_ENVIRON:
        monkeypatch.delenv(name, raising=False)
    assert preflight.main(['--yaml', str(path), '--json', '--check-env']) == 0


def test_shipped_real_file_is_still_refused_for_its_missing_values(preflight):
    result = preflight.report(CONFIG / 'mission.real.yaml')
    assert result['verdict'] == 'FAIL'
    text = '\n'.join(result['errors'])
    for key in ('point_base', 'point_handover', 'sim_map_version', 'sim_loaded'):
        assert key in text
    params = preflight.load_parameters(CONFIG / 'mission.real.yaml')[0]
    assert real_guard.problems('real', params, {}) == []   # nothing of a simulation in it


# ------------------------------------------------------------------ the node
class NoOnboard:
    """Stands in for the onboard judge and the decision feed: no thread, no network."""

    def update(self, context):
        return {}

    def submit(self, event):
        return False

    def close(self):
        pass


@pytest.fixture
def start(monkeypatch, tmp_path):
    """Return start(path) -> '' if the actual MissionNode started, else why it refused."""
    rclpy = pytest.importorskip('rclpy')
    pytest.importorskip('nav2_msgs.action')
    if not hasattr(pytest.importorskip('project_robot_interfaces.msg'), 'RobotStatus'):
        pytest.skip('RobotStatus not built')
    from robot_mission import mission_node
    from test_auto_node import lease_domain
    domain, lease = lease_domain()
    monkeypatch.setenv('ROS_DOMAIN_ID', str(domain))
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    for name in ('ROS_STATIC_PEERS', 'ROS_LOCALHOST_ONLY', *real_guard.SIM_ENVIRON):
        monkeypatch.delenv(name, raising=False)
    monkeypatch.setattr(mission_node, 'onboard_parts', lambda: (NoOnboard(), NoOnboard()))

    def run(path, *, with_db=True):
        rclpy.try_shutdown()
        extra = ['-p', f'db_path:={tmp_path / "mission.db"}'] if with_db else []
        rclpy.init(args=['--ros-args', '--params-file', str(path), *extra])
        try:
            node = mission_node.MissionNode()
        except mission_node.StartRefused as refused:
            return str(refused)
        finally:
            if 'node' not in locals():
                rclpy.try_shutdown()
        try:
            assert node.env == 'real' and node.link is not None
            return ''
        finally:
            node.close_onboard()
            node.bridge.close()
            node.destroy_node()
            rclpy.try_shutdown()

    yield run
    rclpy.try_shutdown()
    lease.close()


@pytest.mark.parametrize('db', [None, '', ':memory:', 'relative.db'])
def test_real_db_required(tmp_path, start, preflight, db):
    path = write(tmp_path, **({} if db is None else {'db_path': db}))
    assert 'db_path' in start(path, with_db=False)
    if db is not None:
        with pytest.raises(ValueError, match='db_path'):
            plan(path)
        assert preflight.report(path)['verdict'] == 'FAIL'


def test_real_db_yaml_and_override(tmp_path, start):
    path = write(tmp_path, db_path=str(tmp_path / 'field.db'))
    assert 'db_path' not in plan(path)[-1]['parameters'][-1]
    assert start(path, with_db=False) == ''
    with pytest.raises(ValueError, match='conflicting db_path'):
        plan(path, db_path='/tmp/other.db')


def test_node_starts_with_a_filled_real_config(tmp_path, start):
    assert start(write(tmp_path)) == ''


@pytest.mark.parametrize('key,value', REFUSED, ids=IDS)
def test_node_refuses_simulation_values(tmp_path, start, key, value):
    reason = start(write(tmp_path, [(key, value)]))
    assert key in reason, reason


@pytest.mark.parametrize('key,value', ALLOWED, ids=ALLOWED_IDS)
def test_node_allows_the_switches_set_to_off(tmp_path, start, key, value):
    assert start(write(tmp_path, [(key, value)])) == ''


@pytest.mark.parametrize('name,value', SIM_ENV)
def test_node_refuses_simulation_environment(tmp_path, start, monkeypatch, name, value):
    monkeypatch.setenv(name, value)
    assert f'environment {name}={value}' in start(write(tmp_path))


def test_node_still_refuses_the_shipped_real_file_for_missing_values(start):
    reason = start(CONFIG / 'mission.real.yaml')
    for key in ('point_base', 'point_handover', 'sim_map_version', 'sim_loaded',
                'sim_stop_timeout_ns'):
        assert key in reason, reason
    assert 'simulat' not in reason and 'automatic approval' not in reason


def test_gazebo_node_is_not_touched_by_the_guard(tmp_path, start, monkeypatch):
    """The same simulation values and switches are no reason to refuse outside real."""
    from robot_mission import mission_node
    from test_mission_node import GAZEBO
    monkeypatch.setenv('P1_BATTERY', '1')
    values = dict(GAZEBO) | {'sim_battery': 0.9, 'sim_sensors_ok': True,
                             'point_locker': [1.0, 2.0, 0.0], 'sim_locker_enabled': True}
    path = write(tmp_path, env='gazebo', **{k: v for k, v in values.items() if k != 'env'})
    monkeypatch.setattr(mission_node.MissionNode, 'close_onboard', lambda self: None)
    import rclpy
    rclpy.try_shutdown()
    rclpy.init(args=['--ros-args', '--params-file', str(path)])
    node = mission_node.MissionNode()
    try:
        assert node.env == 'gazebo' and node.onboard is None
    finally:
        node.bridge.close()
        node.destroy_node()
        rclpy.try_shutdown()
