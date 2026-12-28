"""Static checks of mission.launch.py and config/mission.<env>.yaml. No ROS graph is started."""

from dataclasses import fields
import importlib.util
import math
from pathlib import Path
from xml.etree import ElementTree

import pytest

import yaml

# Needs a sourced ROS. PYTHONPATH=src/robot_mission alone hides it (src/robot_mission/launch/).
try:
    from launch import LaunchContext, LaunchDescription
    from launch.actions import DeclareLaunchArgument, OpaqueFunction
    from launch_ros.actions import Node
    HAVE_LAUNCH = True
except ImportError:
    HAVE_LAUNCH = False
needs_launch = pytest.mark.skipif(not HAVE_LAUNCH, reason='ROS launch not importable')

PKG = Path(__file__).resolve().parents[1]
CONFIG = PKG / 'config'
SIM_DEFAULTS = {'sim_handover_1', 'sim_map_v0', 'sim_config_v0'}
SIM_KEYS = ('sim_handover_point', 'sim_map_version', 'sim_config_version')
# env != mock: the node starts only when these are written in the config (builder guard)
REQUIRED_SIM = SIM_KEYS + ('sim_loaded', 'sim_min_battery', 'sim_frame_timeout_ns',
                           'sim_response_timeout_ns', 'sim_stop_timeout_ns')


def _load_launch():
    spec = importlib.util.spec_from_file_location(
        'mission_launch', PKG / 'launch' / 'mission.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


ML = _load_launch()


def params(env):
    data = yaml.safe_load((CONFIG / f'mission.{env}.yaml').read_text(encoding='utf-8'))
    return data['/**']['ros__parameters']


def plan(env, **kw):
    return ML.plan(env, params_file=str(CONFIG / f'mission.{env}.yaml'), **kw)


def by_exe(specs):
    return {s['executable']: s for s in specs}


def mission_dict(specs):
    p = by_exe(specs)['mission_node']['parameters']
    assert isinstance(p[0], str) and p[0].endswith('.yaml')  # file first, launch values win
    return p[1]


# ---- yaml ----

@pytest.mark.parametrize('env', ML.ENVS)
def test_yaml_parses_and_names_its_env(env):
    assert params(env)['env'] == env


def test_gazebo_yaml_has_required_values():
    p = params('gazebo')
    for key in ('point_base', 'point_handover'):
        assert len(p[key]) == 3 and all(isinstance(v, float) for v in p[key]), key
    assert p['point_base'] == [0.0, -3.2, 1.5708]
    assert p['point_handover'] == [0.0, 2.8, -0.70]  # yaw: see the camera test below
    assert p['sim_config_version'] == 'mission.gazebo.yaml_2026-12-20'
    for key in SIM_KEYS:
        assert p[key] and p[key] not in SIM_DEFAULTS, key
    for key in REQUIRED_SIM:
        assert key in p, key
    for key in ('sim_response_timeout_ns', 'sim_stop_timeout_ns'):
        assert isinstance(p[key], int) and p[key] >= 4_000_000_000, key  # NAV-03: 2 s + hold
    assert isinstance(p['sim_frame_timeout_ns'], int)
    assert p['sim_loaded'] is True and 0.0 < p['sim_min_battery'] < 1.0
    assert p['stop_speed_mps'] == 0.02 and p['stop_turn_radps'] == 0.05
    assert p['cancel_all_on_unknown_goal'] is False  # off until A agrees (C-A1 #9)
    assert p['nav_action'] == '/navigate_to_pose'
    assert p['robot_status_topic'] == '/robot/status'
    assert p['map_frame'] == 'map'


def test_gazebo_handover_yaw_keeps_worker4_in_camera_view():
    # Geometry only: worker4's centre is in the horizontal view at sampled stops on the edge
    # of Nav2's tolerance (16 directions x 3 yaw errors). This does not prove every accepted
    # stop. Vertical view and rack occlusion are not checked here either.
    world = PKG.parents[1] / 'simulation/examples/classroom/classroom.sdf'
    nav = PKG.parent / 'raspbot_bringup/config/nav2.yaml'
    if not (world.exists() and nav.exists()):
        pytest.skip('A world or nav2 config is not next to this package')
    # The file uses the gz: prefix without declaring it, which ElementTree refuses.
    sdf = ElementTree.fromstring(world.read_text(encoding='utf-8').replace(
        '<sdf ', '<sdf xmlns:gz="http://gazebosim.org/schema" ', 1)).find('world')

    def numbers(path):
        [element] = sdf.findall(path)  # exactly one, so no other model can match
        return [float(v) for v in element.text.split()]
    worker = numbers("model[@name='worker4_no_helmet']/pose")
    sensor = "model[@name='raspbot']/link[@name='base_link']/sensor[@name='camera']"
    camera = numbers(sensor + '/pose')
    half_fov = numbers(sensor + '/camera/horizontal_fov')[0] / 2
    goal = yaml.safe_load(nav.read_text(encoding='utf-8'))[
        'controller_server']['ros__parameters']['goal_checker']
    xy, turn = goal['xy_goal_tolerance'], goal['yaw_goal_tolerance']
    assert (xy, turn) == (0.10, 0.25)  # yaw was chosen for these; recheck it if A changes them

    def off_axis(point):
        x, y, yaw = point
        worst = 0.0
        for k in range(16):
            for err in (-turn, 0.0, turn):
                a = yaw + err
                dx = worker[0] - x - xy * math.cos(k * math.pi / 8)
                dy = worker[1] - y - xy * math.sin(k * math.pi / 8)
                ahead = dx * math.cos(a) + dy * math.sin(a) - camera[0]
                left = -dx * math.sin(a) + dy * math.cos(a)
                worst = max(worst, abs(math.atan2(left, ahead)))
        return worst
    x, y, yaw = params('gazebo')['point_handover']
    assert off_axis((x, y, yaw)) < half_fov - 0.08  # about half a head at 2.4 m
    assert off_axis((x, y, 1.5708)) > half_fov  # the old yaw faced the front wall


def test_real_yaml_holds_no_mock_or_gazebo_values():
    p = params('real')
    gz = params('gazebo')
    for key in ('point_base', 'point_handover', *REQUIRED_SIM):
        assert key not in p, f'{key} must stay unset until measured'
    text = yaml.safe_dump(p)
    for leaked in (*SIM_DEFAULTS, *(gz[k] for k in SIM_KEYS), 'demo_approve_once', 'use_sim_time'):
        assert leaked not in text


def test_no_cmd_vel_anywhere_in_configs():
    for env in ML.ENVS:
        assert 'cmd_vel' not in (CONFIG / f'mission.{env}.yaml').read_text(encoding='utf-8')


# ---- plan ----

def test_mock_matches_mission_demo_defaults():
    specs = plan('mock')
    assert [s['executable'] for s in specs] == [
        'fake_observation_publisher', 'mock_a', 'mission_node']
    for s in specs:
        assert s['remappings'] == [('/clock', '/mission_demo/clock')]
    fake_b = by_exe(specs)['fake_observation_publisher']['parameters'][0]
    assert fake_b == {'scenario': 'static', 'use_sim_time': False}
    mock_a = by_exe(specs)['mock_a']['parameters'][0]
    assert mock_a == {'travel_sec': 1.0, 'publish_clock': False, 'use_sim_time': False}
    m = mission_dict(specs)
    assert m == {'env': 'mock', 'use_sim_time': False, 'db_path': ':memory:',
                 'demo_approve_once': True}


def test_mock_demo_clock_and_external_b():
    specs = plan('mock', demo_clock='true', use_fake_b='false', travel_sec='8.0')
    assert [s['executable'] for s in specs] == ['mock_a', 'mission_node']
    assert by_exe(specs)['mock_a']['parameters'][0] == {
        'travel_sec': 8.0, 'publish_clock': True, 'use_sim_time': True}
    m = mission_dict(specs)
    assert m['use_sim_time'] is True
    assert m['demo_approve_once'] is False  # without fake B, as mission_demo


@pytest.mark.parametrize('env, sim_time', [('gazebo', True), ('real', False)])
def test_gazebo_and_real_start_mission_node_only(env, sim_time):
    specs = plan(env, db_path='/tmp/x.db')
    assert [s['executable'] for s in specs] == ['mission_node']
    s = specs[0]
    assert s['remappings'] == []
    assert s['namespace'] == ''
    assert s['parameters'][0].endswith(f'mission.{env}.yaml')
    m = mission_dict(specs)
    assert m == {'env': env, 'use_sim_time': sim_time, 'db_path': '/tmp/x.db',
                 'demo_approve_once': False}


def test_no_a_node_and_no_cmd_vel_remap_in_any_env():
    for env in ML.ENVS:
        for s in plan(env):
            assert s['package'] in ('robot_mission', 'robot_perception')
            assert not any('cmd_vel' in a or 'cmd_vel' in b for a, b in s['remappings'])


@pytest.mark.parametrize('kw', [
    {'demo_approve_once': 'true'},
    {'demo_clock': 'true'},
    {'use_fake_b': 'true'},
    {'use_sim_time': 'true'},
])
def test_real_refuses_demo_inputs(kw):
    with pytest.raises(ValueError):
        plan('real', **kw)


@pytest.mark.parametrize('kw', [
    {'demo_clock': 'true'}, {'use_fake_b': 'true'}, {'demo_approve_once': 'true'}])
def test_gazebo_refuses_mock_only_inputs(kw):
    with pytest.raises(ValueError):
        plan('gazebo', **kw)


def test_unknown_env_and_bad_flag_refused():
    with pytest.raises(ValueError):
        ML.plan('sim', params_file='x')
    with pytest.raises(ValueError):
        plan('mock', demo_clock='yes')


def test_namespace_prefixes_absolute_topics():
    specs = plan('gazebo', namespace='r1')
    assert specs[0]['namespace'] == 'r1'
    m = mission_dict(specs)
    assert m['nav_action'] == '/r1/navigate_to_pose'
    assert m['robot_status_topic'] == '/r1/robot/status'
    assert m['odom_topic'] == '/r1/odom'


def test_launch_sets_no_environment():
    code = (PKG / 'launch' / 'mission.launch.py').read_text(encoding='utf-8')
    for banned in ('SetEnvironmentVariable', 'os.environ', 'putenv'):
        assert banned not in code  # ROS_DOMAIN_ID and friends stay the caller's choice


# ---- launch description ----

def _run(**args):
    ld = ML.generate_launch_description()
    assert isinstance(ld, LaunchDescription)
    ctx = LaunchContext()
    for entity in ld.entities:
        if isinstance(entity, DeclareLaunchArgument):
            ctx.launch_configurations[entity.name] = entity.default_value[0].text
    ctx.launch_configurations.update(args)
    opaque = [e for e in ld.entities if isinstance(e, OpaqueFunction)]
    assert len(opaque) == 1
    return opaque[0].execute(ctx)


@needs_launch
def test_launch_description_builds_nodes():
    from launch.actions import RegisterEventHandler
    actions = _run(env='gazebo', params_file=str(CONFIG / 'mission.gazebo.yaml'))
    assert [type(a) for a in actions] == [Node, RegisterEventHandler]
    actions = _run(env='mock', params_file=str(CONFIG / 'mission.mock.yaml'))
    assert [type(a) for a in actions] == [Node, Node, Node, RegisterEventHandler]


@pytest.mark.parametrize('code, shutting_down, fails', [
    (2, False, True),      # start refused (env:=real, unfilled config)
    (1, False, True),
    (-11, False, True),    # crashed by a signal the launch did not send
    (0, False, False),
    (None, False, False),
    (-2, True, False),     # Ctrl+C: launch is shutting down
    (1, True, False),
])
def test_mission_exit_fails_launch_only_when_unexpected(code, shutting_down, fails):
    assert (ML.mission_exit_error(code, shutting_down) is not None) is fails


def test_on_mission_exit_raises_for_unexpected_exit():
    class Event:
        returncode = 2

    class Ctx:
        is_shutdown = False

    with pytest.raises(ML.MissionNodeFailed):
        ML._on_mission_exit(Event(), Ctx())
    Ctx.is_shutdown = True
    assert ML._on_mission_exit(Event(), Ctx()) is None


@needs_launch
def test_launch_description_refuses_real_demo():
    with pytest.raises(ValueError):
        _run(env='real', params_file=str(CONFIG / 'mission.real.yaml'), demo_clock='true')


# ---- auto mode limits ([C 임의] 미합의, OPEN-08) ----

AUTO_LIMITS = {'sim_redispatch_ns': 300_000_000_000, 'sim_auto_cooldown_ns': 30_000_000_000}


@pytest.mark.parametrize('env', ML.ENVS)
def test_yaml_auto_limits_are_set_and_marked_provisional(env):
    p = params(env)
    lines = (CONFIG / f'mission.{env}.yaml').read_text(encoding='utf-8').splitlines()
    for key, value in AUTO_LIMITS.items():
        assert type(p[key]) is int and p[key] == value, key
        line = next(x for x in lines if x.strip().startswith(key + ':'))
        assert 'C 임의, 다른 파트 미합의(OPEN-08), 측정 근거 없음' in line, key


def test_yaml_auto_limits_are_node_parameters():
    # A misspelt key would be ignored by the node and leave its default in force.
    from robot_mission.mission_bridge import SimConfig
    names = {'sim_' + f.name for f in fields(SimConfig)}
    assert set(AUTO_LIMITS) <= names


@pytest.mark.parametrize('name', ['mock', 'gazebo', 'gazebo_demo'])
def test_receipt_grace_is_one_second_in_the_simulation_files(name):
    data = yaml.safe_load((CONFIG / f'mission.{name}.yaml').read_text(encoding='utf-8'))
    assert data['/**']['ros__parameters']['sim_receipt_grace_ns'] == 1_000_000_000


def test_receipt_grace_is_off_for_real():
    from robot_mission.mission_bridge import SimConfig
    assert 'sim_receipt_grace_ns' not in params('real') and SimConfig().receipt_grace_ns == 0


def test_no_env_switches_auto_mode_on():
    # Only an operator request may: no config key or launch value does it.
    for env in ML.ENVS:
        assert not [k for k in (*params(env), *mission_dict(plan(env))) if 'auto_on' in k]


# ---- A's charging position, display only (copied from A, 미합의, C-A6) ----

def test_gazebo_dock_values_copy_a_battery_yaml():
    # Fails on purpose when A's file changes: copy the new value.
    path = PKG.parent / 'raspbot_bringup' / 'config' / 'battery.yaml'
    if not path.exists():
        pytest.skip('A package source is not next to this one')
    a = yaml.safe_load(path.read_text(encoding='utf-8'))['battery_sim']['ros__parameters']
    p = params('gazebo')
    assert p['dock_point'] == [a['dock_x'], a['dock_y']]
    assert p['dock_radius_m'] == a['dock_radius']


def test_gazebo_dock_values_are_usable_and_marked_not_agreed():
    from robot_mission.dock_evidence import dock_of
    p = params('gazebo')
    dock, problem = dock_of(p['dock_point'], p['dock_radius_m'])
    assert problem == '' and dock == (*p['dock_point'], p['dock_radius_m'])
    text = (CONFIG / 'mission.gazebo.yaml').read_text(encoding='utf-8')
    for key in ('dock_point', 'dock_radius_m'):
        line = next(x for x in text.splitlines() if x.strip().startswith(key + ':'))
        assert '미합의 C-A6' in line, key


@pytest.mark.parametrize('env', ['mock', 'real'])
def test_dock_values_stay_out_of_mock_and_real(env):
    assert not {'dock_point', 'dock_radius_m'} & set(params(env))


# ---- D TCP server keys ([C 제안] D 미합의, C-D1.6) ----

@pytest.mark.parametrize('env, enabled', [('mock', True), ('gazebo', True), ('real', False)])
def test_yaml_d_tcp_defaults(env, enabled):
    p = params(env)
    assert p['d_tcp_enable'] is enabled  # real stays off until the real network is decided
    assert p['d_tcp_host'] == '127.0.0.1'  # local only by default: no authentication
    assert p['d_tcp_port'] == 8765


def test_d_tcp_yaml_keys_are_marked_c_proposal():
    for env in ML.ENVS:
        lines = (CONFIG / f'mission.{env}.yaml').read_text(encoding='utf-8').splitlines()
        for key in ('d_tcp_enable:', 'd_tcp_host:', 'd_tcp_port:'):
            line = next(x for x in lines if x.strip().startswith(key))
            assert '[C 제안](D 미합의, C-D1.6)' in line, (env, key)


def test_d_tcp_auto_keeps_file_values():
    for env in ML.ENVS:
        m = mission_dict(plan(env))
        assert 'd_tcp_enable' not in m and 'd_tcp_port' not in m


def test_d_tcp_launch_overrides():
    m = mission_dict(plan('gazebo', d_tcp_enable='false', d_tcp_port='18765'))
    assert m['d_tcp_enable'] is False and m['d_tcp_port'] == 18765
    m = mission_dict(plan('real', d_tcp_enable='true'))
    assert m['d_tcp_enable'] is True and 'd_tcp_port' not in m


@pytest.mark.parametrize('port', ['0', '65536', '-1', 'abc', '80.5', ' 8765'])
def test_d_tcp_bad_port_refused(port):
    with pytest.raises(ValueError):
        plan('mock', d_tcp_port=port)


def test_d_tcp_bad_enable_refused():
    with pytest.raises(ValueError):
        plan('mock', d_tcp_enable='yes')


@needs_launch
def test_launch_description_passes_d_tcp_args():
    actions = _run(env='mock', params_file=str(CONFIG / 'mission.mock.yaml'),
                   d_tcp_port='18765')
    assert len(actions) == 4
