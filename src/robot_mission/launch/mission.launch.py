"""
C mission node in one of three environments with the same code: mock, gazebo, real.

[주의] config/mission.<env>.yaml 의 [C 임의] 값(인계점·대기점 좌표, /odom 정지 판정 기준, 시한 등)은
C 가 시험을 위해 정한 합의 전 잠정 값이다. A·B·D 는 확정된 계약으로 쓰지 말 것.
확정 요청: docs/parts/C_임무_운영_통합/협업요청.md

  ros2 launch robot_mission mission.launch.py env:=mock      # mock A + fake B, nothing moves
  ros2 launch robot_mission mission.launch.py env:=gazebo    # after A sim + nav launch
  ros2 launch robot_mission mission.launch.py env:=real      # refused until real yaml filled

C talks to A only through the Nav2 action /navigate_to_pose (goal, cancel) and /robot/status.
This launch never starts an A node and never remaps a /cmd_vel topic.

mock   : same node set and defaults as mission_demo.launch.py (fake B optional, mock_a,
         mission_node, /clock -> /mission_demo/clock, one auto approval with fake B).
         use_sim_time follows demo_clock unless given.
gazebo : mission_node only, use_sim_time true by default (Gazebo /clock), no /clock remap.
         use_fake_b, demo_clock and demo_approve_once:=true are refused (mock only; the
         node itself refuses to start with demo_approve_once outside mock).
real   : mission_node only, use_sim_time false. use_fake_b, demo_approve_once, demo_clock
         and use_sim_time:=true are refused.
         P3-1 ([C 임의] 다른 파트 미합의): the params file is read here as well, and the launch
         stops before any node starts when the file, a launch value or the environment
         carries a simulation switch, a simulated input or automatic approval, or when the
         file names another env in its own env key (robot_mission.real_guard, the same
         rules the node and real_preflight.py use). A file that cannot be read is refused.
         Missing real values are still refused by the node itself, not here.

params_file defaults to the installed config/mission.<env>.yaml. The env argument is always
passed after the file, so it wins over an 'env' key inside a custom file.
For the 12-21 Gazebo demo (B front layout, cancel-all allowed) pass the demo file:

  f=$(ros2 pkg prefix robot_mission)/share/robot_mission/config/mission.gazebo_demo.yaml
  ros2 launch robot_mission mission.launch.py env:=gazebo params_file:=$f

namespace (empty by default) is applied to the nodes and prefixed to the absolute
nav_action, robot_status_topic, odom_topic, heartbeat_topic, stalled_topic and
stop_reason_topic values. ROS_DOMAIN_ID is not set here.

If mission_node exits with a non-zero code while the launch is not shutting down (for
example it refuses to start with env:=real and an unfilled config), the launch stops with
exit code 1 instead of 0. A normal stop (Ctrl+C) is not affected.

D dashboard TCP server (12-19, [C 제안] D 미합의 — 협업요청 C-D1.6):
  d_tcp_enable (auto|true|false) and d_tcp_port (empty or 1-65535) override the
  d_tcp_enable / d_tcp_port keys of the params file (defaults: mock and gazebo on at
  127.0.0.1:8765, real off). auto / empty keep the file value. d_tcp_host is read from the
  file only, so opening the server beyond 127.0.0.1 is a deliberate edit of the file.
  The server has no authentication; keep it on localhost or a closed test network.

  ros2 launch robot_mission mission.launch.py env:=mock d_tcp_port:=18765   # free port
  ros2 launch robot_mission mission.launch.py env:=gazebo d_tcp_enable:=false

P0, single AMR in Gazebo (12-29, C 임의, 다른 파트 미합의; off by default):
  p0:=true         gazebo only, use_sim_time true only, and params_file must be given (the
                   12-21 demo file below; the default mission.gazebo.yaml has another layout).
                   Passes p0_enabled, p0_locker and p0_haiku (bool) to mission_node. The node
                   itself checks at start that ROS stays on this PC
                   (ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST); this launch does not.
  p0_locker:=true  needs p0. Also passes sim_locker_enabled true and
                   point_handover [-0.40, 2.9, 0.0] (the tools/demo_front LOCKER=1 values).
  p0_haiku:=true   needs p0. Only the flag is passed; no key is read or set here.
  Without p0:=true none of these parameters is passed and nothing else changes.

  f=$(ros2 pkg prefix robot_mission)/share/robot_mission/config/mission.gazebo_demo.yaml
  ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ros2 launch robot_mission mission.launch.py \
      env:=gazebo params_file:=$f p0:=true p0_locker:=true p0_haiku:=true
"""

import os

import yaml

# launch / launch_ros are imported inside the functions that need them, so plan() can be
# checked by plain pytest without a sourced ROS environment.

ENVS = ('mock', 'gazebo', 'real')
BOOL = ('true', 'false')
AUTO_BOOL = ('auto', 'true', 'false')
CLOCK_REMAP = [('/clock', '/mission_demo/clock')]
TOPIC_PARAMS = {
    'nav_action': '/navigate_to_pose',
    'robot_status_topic': '/robot/status',
    'odom_topic': '/odom',
    # Watchdog link (12-21, A reply fdbfb6ff): A's names, not team-agreed.
    'heartbeat_topic': '/mission/heartbeat',
    'stalled_topic': '/nav/stalled',
    'stop_reason_topic': '/safety/stop_reason',
}
# [C 임의, 다른 파트 미합의] p0_locker 의 인계점 (map, m·rad). tools/demo_front 의 LOCKER=1 과 같은 값.
P0_LOCKER_HANDOVER = (-0.40, 2.9, 0.0)
P0_ARGS = ('p0', 'p0_locker', 'p0_haiku')


def default_params_file(env):
    """Installed config/mission.<env>.yaml."""
    from ament_index_python.packages import get_package_share_directory
    share = get_package_share_directory('robot_mission')
    return os.path.join(share, 'config', f'mission.{env}.yaml')


def pick_params_file(env, params_file, p0='false'):
    """Return the given params_file, else the installed default. p0 needs it given."""
    if params_file:
        return params_file
    if p0 == 'true':
        raise ValueError('p0:=true needs params_file:=<share>/config/mission.gazebo_demo.yaml '
                         '(the default mission.gazebo.yaml has another layout)')
    return default_params_file(env)


def _flag(name, value):
    if value not in BOOL:
        raise ValueError(f'{name} must be true or false, got {value!r}')
    return value == 'true'


def _auto(name, value, auto):
    if value not in AUTO_BOOL:
        raise ValueError(f'{name} must be auto, true or false, got {value!r}')
    return auto if value == 'auto' else value == 'true'


def _file_params(params_file):
    """ros__parameters for mission_node from a params file ('/**' or 'mission_node')."""
    with open(params_file, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    merged = {}
    for key in ('/**', 'mission_node', '/mission_node'):
        merged.update((data.get(key) or {}).get('ros__parameters') or {})
    return merged


def _prefixed(namespace, name):
    ns = '/' + namespace.strip('/')
    return ns + name if name.startswith('/') else name


def _port(value):
    """'' keeps the file value; otherwise a TCP port 1-65535."""
    if value == '':
        return None
    try:
        port = int(value)
    except ValueError:
        port = 0
    if not 1 <= port <= 65535 or str(port) != value:
        raise ValueError(f'd_tcp_port must be empty or 1-65535, got {value!r}')
    return port


def real_problems(params_file, given, environ=None):
    """
    P3-1: reasons a real run must not be launched with this file and these values, or [].

    given: the launch values by parameter name. The file and the launch values are
    judged separately, so a simulation key in the file is refused even where a launch
    value would override it. environ None means the environment of this process, which
    is only read, never changed.
    """
    from robot_mission import real_guard  # pure Python; only a real plan needs it
    try:
        from_file = _file_params(params_file)
    except (OSError, yaml.YAMLError, AttributeError, TypeError) as error:
        return [f'params_file {params_file!r} cannot be read: {error}']
    environ = real_guard.process_environment() if environ is None else environ
    found = real_guard.problems('real', from_file, environ)
    found += real_guard.problems('real', given)
    wrong = real_guard.file_env_problem('real', from_file)
    return list(dict.fromkeys([reason for _, reason in found] + ([wrong[1]] if wrong else [])))


def plan(env, *, params_file, namespace='', db_path='', use_sim_time='auto',
         use_fake_b='auto', demo_approve_once='auto', demo_clock='false', travel_sec='1.0',
         d_tcp_enable='auto', d_tcp_port='', p0='false', p0_locker='false',
         p0_haiku='false', gazebo_pi='false', environ=None):
    """
    Decide which nodes to start. Plain dicts so tests can check them without ROS.

    Each item: package, executable, namespace, parameters (list: file path and/or dict),
    remappings (list of pairs). Raises ValueError for a refused combination.
    environ (None: this process) is only read for env=real, see real_problems.
    """
    if env not in ENVS:
        raise ValueError(f'env must be one of {ENVS}, got {env!r}')
    clock = _flag('demo_clock', demo_clock)
    approve = _auto('demo_approve_once', demo_approve_once, env == 'mock')
    float(travel_sec)
    tcp_enable = _auto('d_tcp_enable', d_tcp_enable, None)
    tcp_port = _port(d_tcp_port)
    namespace = namespace.strip()
    p0, locker, haiku = (_flag(name, value) for name, value in zip(
        P0_ARGS, (p0, p0_locker, p0_haiku)))
    pi = _flag('gazebo_pi', gazebo_pi)
    if pi and (env != 'gazebo' or p0 or not params_file or not _auto('use_sim_time', use_sim_time, True)):
        raise ValueError('gazebo_pi requires Gazebo, a map configuration, simulation time and p0 off')
    if (locker or haiku) and not p0:
        raise ValueError('p0_locker and p0_haiku need p0:=true')
    if p0 and env != 'gazebo':
        raise ValueError(f'env={env}: p0 is gazebo only')

    if env == 'mock':
        fake_b = _auto('use_fake_b', use_fake_b, True)
        sim_time = _auto('use_sim_time', use_sim_time, clock)
    else:
        if _auto('use_fake_b', use_fake_b, False):
            raise ValueError(f'env={env}: use_fake_b is mock only')
        if clock:
            raise ValueError(f'env={env}: demo_clock is mock only')
        if approve:
            raise ValueError(f'env={env}: demo_approve_once is mock only')
        fake_b = False
        sim_time = _auto('use_sim_time', use_sim_time, env == 'gazebo')
        if env == 'real':
            if sim_time:
                raise ValueError('env=real: use_sim_time must be false')
        if p0 and not sim_time:
            raise ValueError('p0: use_sim_time must be true (Gazebo /clock)')

    mission_params = {
        'env': env,
        'use_sim_time': sim_time,
        'db_path': db_path or ':memory:',
        # same rule as mission_demo.launch.py: auto approval needs the fake B (mock only)
        'demo_approve_once': approve and fake_b,
    }
    # [C 제안](D 미합의, C-D1.6): only set when given, so the file value stays otherwise.
    if pi:
        mission_params['gazebo_pi'] = True
    if tcp_enable is not None:
        mission_params['d_tcp_enable'] = tcp_enable
    if tcp_port is not None:
        mission_params['d_tcp_port'] = tcp_port
    # [C 임의, 다른 파트 미합의] P0: only with p0:=true, so the default run is unchanged.
    if p0:
        mission_params.update(p0_enabled=True, p0_locker=locker, p0_haiku=haiku)
        if locker:
            mission_params['sim_locker_enabled'] = True
            mission_params['point_handover'] = list(P0_LOCKER_HANDOVER)
    if env == 'real':
        if not db_path:
            # Let the YAML supply it. The node refuses a missing path before startup.
            mission_params.pop('db_path')
        refused = real_problems(params_file, {
            **mission_params, 'use_fake_b': fake_b, 'demo_clock': clock, 'p0_enabled': p0,
            'p0_locker': locker, 'p0_haiku': haiku}, environ)
        if refused:
            raise ValueError('env=real: ' + '; '.join(refused))
        configured = _file_params(params_file).get('db_path')
        if db_path and configured is not None and configured != db_path:
            raise ValueError('env=real: conflicting db_path')
    if namespace:
        from_file = _file_params(params_file)
        for key, default in TOPIC_PARAMS.items():
            mission_params[key] = _prefixed(namespace, str(from_file.get(key, default)))

    remap = list(CLOCK_REMAP) if env == 'mock' else []
    nodes = []
    if fake_b:
        nodes.append({'package': 'robot_perception', 'executable': 'fake_observation_publisher',
                      'namespace': namespace, 'remappings': remap,
                      'parameters': [{'scenario': 'static', 'use_sim_time': sim_time}]})
    if env == 'mock':
        nodes.append({'package': 'robot_mission', 'executable': 'mock_a',
                      'namespace': namespace, 'remappings': remap,
                      'parameters': [{'travel_sec': float(travel_sec),
                                      'publish_clock': clock, 'use_sim_time': sim_time}]})
    nodes.append({'package': 'robot_mission', 'executable': 'mission_node',
                  'namespace': namespace, 'remappings': remap,
                  'parameters': [params_file, mission_params]})
    return nodes


class MissionNodeFailed(RuntimeError):
    """mission_node ended with an error; makes `ros2 launch` exit non-zero."""


def mission_exit_error(returncode, shutting_down):
    """Message when mission_node's exit should fail the launch, else None."""
    if shutting_down or returncode in (0, None):
        return None  # normal end, or stopped by the launch itself (Ctrl+C, shutdown)
    return f'mission_node exited with code {returncode}'


def _on_mission_exit(event, context):
    message = mission_exit_error(event.returncode, context.is_shutdown)
    if message:
        raise MissionNodeFailed(message)  # launch logs it, shuts down and returns 1
    return None


def _launch(context):
    from launch.actions import RegisterEventHandler
    from launch.event_handlers import OnProcessExit
    from launch_ros.actions import Node
    names = ('env', 'params_file', 'namespace', 'db_path', 'use_sim_time', 'use_fake_b',
             'demo_approve_once', 'demo_clock', 'travel_sec', 'd_tcp_enable', 'd_tcp_port', 'gazebo_pi')
    arg = {name: context.launch_configurations[name] for name in names + P0_ARGS}
    env = arg.pop('env')
    if arg['gazebo_pi'] == 'true' and not arg['params_file']:
        raise ValueError('gazebo_pi requires explicit params_file for the simulated map')
    params_file = pick_params_file(env, arg.pop('params_file'), arg['p0'])
    specs = plan(env, params_file=params_file, **arg)
    print(f'[mission.launch] env={env} params_file={params_file} '
          f'nodes={[s["executable"] for s in specs]}', flush=True)
    actions = [Node(output='screen', **spec) for spec in specs]
    mission = actions[-1]  # plan() always puts mission_node last
    actions.append(RegisterEventHandler(
        OnProcessExit(target_action=mission, on_exit=_on_mission_exit)))
    return actions


def generate_launch_description():
    """Declare the arguments; the nodes are decided in plan() at launch time."""
    from launch import LaunchDescription
    from launch.actions import DeclareLaunchArgument, OpaqueFunction
    return LaunchDescription([
        DeclareLaunchArgument('env', default_value='mock', choices=list(ENVS),
                              description='mock | gazebo | real'),
        DeclareLaunchArgument('params_file', default_value='',
                              description='empty = installed config/mission.<env>.yaml'),
        DeclareLaunchArgument('namespace', default_value='',
                              description='robot namespace (team rule undecided)'),
        DeclareLaunchArgument('db_path', default_value='',
                              description='mission SQLite path'),
        DeclareLaunchArgument('use_sim_time', default_value='auto', choices=list(AUTO_BOOL),
                              description='auto: mock=demo_clock, gazebo=true, real=false'),
        DeclareLaunchArgument('use_fake_b', default_value='auto', choices=list(AUTO_BOOL),
                              description='auto: true for mock; refused outside mock'),
        DeclareLaunchArgument('demo_approve_once', default_value='auto', choices=list(AUTO_BOOL),
                              description='auto: true for mock (with fake B); mock only'),
        DeclareLaunchArgument('demo_clock', default_value='false', choices=list(BOOL),
                              description='mock only: private clock on /mission_demo/clock'),
        DeclareLaunchArgument('travel_sec', default_value='1.0',
                              description='mock A travel time in seconds'),
        DeclareLaunchArgument('d_tcp_enable', default_value='auto', choices=list(AUTO_BOOL),
                              description='D TCP server; auto = params file '
                                          '([C 제안] D 미합의, C-D1.6)'),
        DeclareLaunchArgument('d_tcp_port', default_value='',
                              description='D TCP server port; empty = params file '
                                          '([C 제안] D 미합의, C-D1.6)'),
        DeclareLaunchArgument('gazebo_pi', default_value='false', choices=list(BOOL),
                              description='Pi mission decisions from Gazebo B observations and /clock'),
        DeclareLaunchArgument('p0', default_value='false', choices=list(BOOL),
                              description='single AMR P0, gazebo + sim time + params_file '
                                          'only ([C 임의] 다른 파트 미합의)'),
        DeclareLaunchArgument('p0_locker', default_value='false', choices=list(BOOL),
                              description='needs p0: sim locker and its handover point'),
        DeclareLaunchArgument('p0_haiku', default_value='false', choices=list(BOOL),
                              description='needs p0: passes the p0_haiku flag only'),
        OpaqueFunction(function=_launch),
    ])
