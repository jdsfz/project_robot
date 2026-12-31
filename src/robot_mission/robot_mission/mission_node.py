"""
C mission node. env selects who plays part A.

env=mock (default): isolated rehearsal, simulation only, no Nav2, no motion. Publishes
/mission_demo/command for mock_a and reads /mission_demo/status.

env=gazebo or env=real: the same code talks to the real A through a_link:
Nav2 action nav_action (NavigateToPose) goals and cancels, subscriptions to
robot_status_topic (RobotStatus) and odom_topic (Odometry). It never publishes any
velocity, e-stop or motor command. Gazebo and the robot differ only in parameters.
Watchdog link (12-21, A reply fdbfb6ff): it publishes the liveness signal heartbeat_topic
(std_msgs/String "<session> <seq>", 5 Hz on the steady clock) for A's mission_watchdog,
reads stalled_topic (std_msgs/Bool, transient local; true blocks readiness and goal sends)
and stop_reason_topic (std_msgs/UInt8, A safety_monitor). Every RobotStatus and every
stop reason message is passed on as MissionBridge.on_estop(active, now, mono).

Both serve, for the operator console, the Trigger services /mission_demo/approve,
cancel, recover, receive, return_unreceived, resume, auto_on and auto_off, the SetBool service
/mission_demo/close_on_site, and publish /mission_demo/mission_state (std_msgs/String,
JSON) on change and every STATE_PERIOD_NS. Names, types, JSON fields and answer texts are
C's demo choices, C provisional, not agreed with D (C-D1). Auto mode is off at every
start; only an operator request switches it on. No manual handover service: the
Controller has no handover logic.
All decisions are in mission_bridge and the Controller. The default single-threaded
executor serializes every callback.

Provisional items. Outside mock the node logs them once at start (PROVISIONAL_NOTE).
They are C's own test values and readings, NOT agreed with A, B or D, and are replaced
when the named collaboration request is answered (docs/parts/C_임무_운영_통합/협업요청.md):
- The stop judgement from /odom and its parameters stop_speed_mps, stop_turn_radps,
  stop_hold_sec (C-A1 #4); see a_link for the full list.
- point_handover and point_base: config-file values (C-A2, C-A4 #5).
- battery and sensors_ok read from RobotStatus (C-A6, C-A4 #3, C-A1 #8).
- status_timeout_sec 2.0 (C-A1 #6); sim_response_timeout_ns and sim_stop_timeout_ns as
  the deadlines for A's answer, result and stop (C-A1 #4).
- cancel_all_on_unknown_goal false (C-A1 #9); a cancel-all is dropped after 10 s.
- Goal header stamp 0 (C-A1 #2).
- sim_redispatch_ns and sim_auto_cooldown_ns, auto mode only: no automatic trip to the
  same target key, or to anyone, for that long after a mission ended (OPEN-08).
- sim_receipt_grace_ns (0 = off, 1 s in the mock and Gazebo files): in the receipt wait C
  sits out that long a target that B reports as TEMPORARILY_LOST. The rule is agreed with
  B (12-20) and approved by the user (12-24); 1 s was never measured. Not for STALE.
- sim_min_battery (team decision pending, OPEN-08), sim_frame_timeout_ns (B's
  observation timeout, not agreed with B, C-B1 #4), sim_loaded (no load sensor).
- sim_frame_receipt_timeout_ns (unset by default, env=gazebo only, at most 2 s): wall
  limit of the B receipt while the frame is younger than sim_frame_timeout_ns on the ROS
  clock. Only the Gazebo demo file sets it; not agreed with B (C-B1 #4).
- sim_locker_enabled (off by default; mock and Gazebo only, real refuses it): the robot
  first stops at point_locker (A's simulation value) and goes on only after the operator
  confirmed the load (bridge.confirm_load). sim_loaded is then ignored. Without a
  confirmation within sim_load_timeout_ns (120 s on the ROS clock, never measured) it
  returns unreceived. The request comes over the D link or as the same JSON line on the
  String topic /mission_demo/confirm_load, which also takes reconfirm_target; a Trigger
  cannot name the mission. The stop is a user decision of 12-21; names, the time limit
  and the requests are not agreed with A, B or D.
- Subscription QoS: RobotStatus depth 10, /odom sensor_data (C-A1 #14).
- A clock jump back of more than 1 s is treated as a reset (C-A1 #13); a late
  accepted goal is canceled again every 1 s (C-A1 #12); a refused cancel is only
  logged (C-A1 #11).
- Operator services and mission_state (names, types, fields, texts), the placeholder
  operator console_no_identity, the 1 s state period (C-D1).
- The D console TCP link (d_link): off unless d_tcp_enable, default 127.0.0.1:8765, its
  messages, kinds, state names and codes are C proposal, not agreed with D (C-D1.6). No
  authentication. The /mission_demo endpoints stay (C-D1.6 10, option 1).
- D lost for 10 s switches auto mode off, reason d_disconnected (agreed, D reply #90);
  when the 10 s start and what counts as connected is C provisional, see d_outage.
- Mission ID demo-<uuid> and goal ID <mission ID>/handover|base: C provisional format,
  D reads it from the DB, not agreed (C-D1).
- dock_point, dock_radius_m: A's charging position and radius, for display only; unset
  by default (C-A6). The dock_* state fields and their values (C-A6, C-D1).
- Shutdown: own goals are canceled, then 0.5 s wait (no request).
- mission/performance (std_msgs/String JSON, 1 s, only while subscribed): tick_ms,
  tick_gap_ms, tcp_queue_ms, tcp_process_ms, maxima in ms over the last second or null
  (d_link.Perf). C internal diagnostics, no part relies on it.
- Heartbeat, /nav/stalled and /safety/stop_reason follow A's implementation (A reply
  fdbfb6ff C-A3.3 #1, C-A8 #3, C-A9 #4), not a team-agreed message; the e-stop reading
  (status or direct value 2, direct value fresh 0.5 s) is C provisional.
- env=real refuses every simulation switch, simulated input and automatic approval that
  was given on purpose, in a file, a launch argument, an override or the process
  environment (real_guard, P3-1; the list and the reason texts are C's own choice).
Follows A's current implementation (A proposal v0.1), not yet agreed (OPEN-07):
/navigate_to_pose, /robot/status (RobotStatus.msg A v0.1), the map frame and /odom (A
bridge.yaml); docs/interfaces/ros_interfaces.md 4장 is still unagreed.
"""

from collections import deque
from dataclasses import asdict, replace
import json
import math
import os
import signal
import sqlite3
import time
import uuid

from project_robot_interfaces.msg import TargetObservationArray
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from robot_mission import (
    a_link, d_link, d_outage, dock_evidence, obs_interval, onboard_control, real_guard)
from robot_mission.fixed_mission import candidate, CLOSED
from robot_mission.mission_bridge import (
    locker_problem, MissionBridge, one_line, receipt_timeout_problem, SimConfig)
from robot_mission.observation_intake import classify_frame, time_to_ns
from robot_mission.observation_reader import OBSERVATION_QOS
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

NS_PER_SEC = 1_000_000_000
# SIM_ONLY values that must never reach Gazebo or the robot.
GUARDED = ('handover_point', 'map_version', 'config_version')
# Settings that may keep their mock value outside mock but must be set on purpose.
EXPLICIT = ('loaded', 'min_battery', 'frame_timeout_ns', 'response_timeout_ns',
            'stop_timeout_ns')
# Where the helmet is loaded, map frame, used only with sim_locker_enabled. A's simulation
# value (A request of 12-21, make_classroom.py HELMET_POSE); no value for the robot exists.
LOCKER_POINT = (1.80, -3.25, -1.5708)
# Replaced by RobotStatus values outside mock; never logged as if they were real.
FROM_A = ('battery', 'sensors_ok')
# Only here one resume per mission may retry an aborted handover goal (abort_retry_used);
# env=real keeps the resume rule without a limit. C provisional, not agreed with A or D.
ABORT_LIMIT_ENVS = ('mock', 'gazebo')
# A cancel-all still unsent after this is dropped. C provisional, not agreed with A (C-A1 #9).
CANCEL_ALL_EXPIRY_NS = 10 * NS_PER_SEC
# mission_state is published on change and at least this often, so the console can
# tell a silent C from a quiet one. C provisional, not agreed with D (C-D1).
STATE_PERIOD_NS = NS_PER_SEC
STATE_TOPIC = '/mission_demo/mission_state'
# C's own operator tool, only with sim_locker_enabled; see _start_local_requests.
LOCAL_TOPIC = '/mission_demo/confirm_load'
LOCAL_REPLY_TOPIC = '/mission_demo/confirm_load_reply'
PERF_TOPIC = 'mission/performance'   # relative: follows the node namespace
PERF_PERIOD_SEC = 1.0
# B 관측 수신 진단 (obs_interval). 진단 전용: 결정·한도에 쓰지 않는다. 로그로만 낸다(새 토픽
# 없음: 출력 토픽 목록을 고정한 시험을 지킨다). C 임의, 다른 파트 미합의.
OBS_DIAG_SUMMARY_NS = 30 * NS_PER_SEC    # 요약 로그 간격
OBS_DIAG_EVENT_NS = NS_PER_SEC           # 원인 변화 로그 최소 간격 (그 사이 것은 개수만 셈)
# Logged once at start outside mock, so nobody takes C's test values for agreed ones.
PROVISIONAL_NOTE = (
    'C provisional, not agreed with A: stopped is C judgement from {odom} '
    '(speed {stop_speed_mps} m/s, turn {stop_turn_radps} rad/s, hold {stop_hold_sec} s; '
    'C-A1 #4); points are config-file values (C-A2); battery and sensors_ok are C '
    'readings of RobotStatus (C-A6, C-A1 #8); status timeout {status_timeout_sec} s '
    '(C-A1 #6); goal answer and stop deadlines from sim_* (C-A1 #4); '
    'cancel_all_on_unknown_goal={cancel_all} (C-A1 #9); see the C collaboration-request '
    'document for the full list and the B, D and team items')


def given_parameters(node):
    """
    Names set by launch, YAML or --ros-args.

    rclpy keeps them in a private attribute. If a later rclpy drops it, nothing
    counts as set: mock still starts and the other envs refuse to start.
    """
    return set(getattr(node, '_parameter_overrides', None) or ())


def onboard_parts():
    """Return the onboard judge and the decision feed of a real run; tests replace it."""
    from robot_mission.decision_feed import DecisionFeed
    from robot_mission.onboard_inference import OnboardInference
    return OnboardInference(), DecisionFeed()


class StartRefused(Exception):
    """The parameters are not safe to start with; the reasons are already logged."""


class MissionNode(Node):
    """Thin ROS wrapper around MissionBridge and, outside mock, ALink."""

    def __init__(self):
        super().__init__('mission_node')
        free = ParameterDescriptor(dynamic_typing=True)
        type_problems = []

        def declare(name, default):
            # Numbers accept int or float from YAML (2 for 2.0): no type exception.
            value = a_link.coerce(default, self.declare_parameter(name, default, free).value)
            if isinstance(default, bool) and not isinstance(value, bool):
                # 'false' as a string would read as true: refuse instead of guessing.
                type_problems.append(f'{name} must be true or false, got {value!r}')
            return value

        env = declare('env', 'mock')
        db_path = declare('db_path', ':memory:')
        once = declare('demo_approve_once', False)
        # D console TCP link: C proposal, not agreed with D (C-D1.6).
        tcp = {'enable': declare('d_tcp_enable', False),
               'host': declare('d_tcp_host', '127.0.0.1'),
               'port': declare('d_tcp_port', 8765)}
        p0 = declare('p0_enabled', False)
        haiku = declare('p0_haiku', False)
        locker = declare('p0_locker', False)
        dispatch = declare('cctv_dispatch', False)
        self.gazebo_pi = declare('gazebo_pi', False)
        if self.gazebo_pi and (env != 'gazebo' or p0 or once
                               or not self.get_parameter('use_sim_time').value):
            type_problems.append('gazebo_pi requires Gazebo clock, no P0 and no demo approval')
        if (haiku or locker) and not p0:
            type_problems.append('simulation options require p0_enabled')
        if p0 and (env != 'gazebo' or not self.get_parameter('use_sim_time').value
                   or not onboard_control.ros_local_only(os.environ)
                   or (tcp['enable'] and not onboard_control.loopback(tcp['host']))):
            type_problems.append('P0 requires local Gazebo with simulation time')
        if dispatch and env != 'real':
            type_problems.append('cctv_dispatch requires real profile')
        if (not isinstance(tcp['port'], int) or isinstance(tcp['port'], bool)
                or not 0 <= tcp['port'] <= 65535):
            type_problems.append(f'd_tcp_port must be 0..65535, got {tcp["port"]!r}')
        elif env == 'real' and tcp['enable'] is True and tcp['port'] == 0:
            # Port 0 binds a random port, which D cannot know (mock tests rely on it).
            type_problems.append('d_tcp_port must be 1..65535 when env=real and '
                                 'd_tcp_enable is true, got 0')
        defaults = asdict(SimConfig())
        given = given_parameters(self)
        config = SimConfig(**{name: declare('sim_' + name, default)
                              for name, default in defaults.items()})
        for name in ('redispatch_ns', 'auto_cooldown_ns', 'receipt_grace_ns'):
            value = getattr(config, name)
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or not math.isfinite(value) or value < 0):
                type_problems.append(f'sim_{name} must be a number >= 0, got {value!r}')
        grace = config.receipt_stale_grace_ns
        if type(grace) is not int or not 0 <= grace <= NS_PER_SEC or (grace and not p0):
            type_problems.append('sim_receipt_stale_grace_ns requires P0 Gazebo and 0..1 s')
        problem = receipt_timeout_problem(env, config)
        if problem:
            type_problems.append(problem)
        problem = locker_problem(env, config)
        if problem:
            type_problems.append(problem)
        a = {
            # Follows A's current implementation (A proposal v0.1), not yet agreed (OPEN-07).
            'nav_action': declare('nav_action', '/navigate_to_pose'),
            'robot_status_topic': declare('robot_status_topic', '/robot/status'),
            'odom_topic': declare('odom_topic', '/odom'),  # A bridge.yaml; namespace C-A5
            'map_frame': declare('map_frame', 'map'),
            # C provisional, not agreed with A (C-A1 #6).
            'status_timeout_sec': declare('status_timeout_sec', 2.0),
            # C provisional stop judgement, not agreed with A (C-A1 #4).
            'stop_speed_mps': declare('stop_speed_mps', 0.02),
            'stop_turn_radps': declare('stop_turn_radps', 0.05),
            'stop_hold_sec': declare('stop_hold_sec', 0.5),
            # Off until A agrees that only C sends goals (C-A1 #9).
            'cancel_all_on_unknown_goal': declare('cancel_all_on_unknown_goal', False),
            # Watchdog link: A's implemented names (A reply fdbfb6ff), not team-agreed.
            'heartbeat_enable': declare('heartbeat_enable', True),
            'heartbeat_topic': declare('heartbeat_topic', '/mission/heartbeat'),
            'stalled_topic': declare('stalled_topic', '/nav/stalled'),
            'stop_reason_topic': declare('stop_reason_topic', '/safety/stop_reason'),
        }
        # Config-file values, provisional until A confirms them (C-A2, C-A4 #5).
        points = {name: declare('point_' + name, None) for name in a_link.POINTS}
        locker = declare('point_locker', list(LOCKER_POINT))
        if config.locker_enabled is True:
            if a_link.pose_of(locker, a['map_frame'] or 'map') is None:
                type_problems.append('point_locker must be [x, y, yaw_rad]')
            else:
                points['locker'] = locker
        # A's battery_sim dock values (battery.yaml), copied by whoever configures C: not
        # agreed with A (C-A6). Unset is fine: the arrival is then shown as unset.
        self.dock, problem = dock_evidence.dock_of(
            declare('dock_point', None), declare('dock_radius_m', None))
        if problem:
            type_problems.append(problem)

        problems = a_link.startup_problems(
            env, sim_defaults=[n for n in GUARDED if getattr(config, n) == defaults[n]],
            sim_unset=[n for n in EXPLICIT if 'sim_' + n not in given],
            points=points, map_frame=a['map_frame'], nav_action=a['nav_action'],
            status_timeout_sec=a['status_timeout_sec'],
            stop_speed_mps=a['stop_speed_mps'], stop_hold_sec=a['stop_hold_sec'],
            stop_turn_radps=a['stop_turn_radps'],
            use_sim_time=self.get_parameter('use_sim_time').value,
            demo_approve_once=once)
        problems = type_problems + problems
        # P3-1: nothing of a simulation may reach the robot, whatever file, launch
        # argument or --ros-args override it came from (real_guard, shared with the launch
        # file and real_preflight). Only values given on purpose count, never a default.
        if env == 'real' and not real_guard.persistent_path(db_path):
            problems.append('db_path must be an absolute SQLite file path for env=real')
        problems += real_guard.unseen(real_guard.problems(
            env, {name: self.get_parameter(name).value
                  for name in given if self.has_parameter(name)}, os.environ), problems)
        if problems:
            for reason in problems:
                self.log('error', f'start refused: {reason}')
            raise StartRefused('; '.join(problems))

        self.env, self.link, self.events = env, None, deque()
        # One ID per run of this node, in the DB records and in D's hello alike.
        self.run_id = uuid.uuid4().hex
        # D disconnect policy; never blocks while the TCP link is off (see d_outage).
        self.d_outage, self._d_off_failed = d_outage.DOutage(), False
        d_policy = {'env': env, 'run_id': self.run_id,
                    'd_auto_blocked': self.d_outage.blocked}
        self._draining, self.closing = False, False
        self.odom_finite = False  # whether the newest odometry values were usable
        # True from the moment a stop signal arrives; main() connects the Stopper.
        self.stop_requested = lambda: False
        if env == 'mock':
            self.log(
                'info',
                f'SIMULATION ONLY, mock A, no motion. env=mock db_path={db_path} '
                f'demo_approve_once={once} settings={asdict(config)} '
                'signals: publish /mission_demo/command, subscribe /mission_demo/status')
            self.pub = self.create_publisher(String, '/mission_demo/command', 10)
            self.bridge = self._open_bridge(
                db_path, publish=self.publish_command, log=self._write_log,
                command_ready=lambda: self.pub.get_subscription_count() > 0,
                config=config, demo_approve_once=once, auto_allowed=self._auto_allowed,
                limit_abort_retry=env in ABORT_LIMIT_ENVS, **d_policy)
            self.create_subscription(String, '/mission_demo/status', self.on_status, 50)
        else:
            # A reports at 5 Hz; its status is alive for status_timeout_sec.
            config = replace(config, heartbeat_freshness_ns=int(
                a['status_timeout_sec'] * NS_PER_SEC))
            self._start_a(a, points, config)
            self.log('warn', PROVISIONAL_NOTE.format(
                odom=a['odom_topic'], cancel_all=a['cancel_all_on_unknown_goal'], **{
                    k: a[k] for k in ('stop_speed_mps', 'stop_turn_radps', 'stop_hold_sec',
                                      'status_timeout_sec')}))
            shown = {k: v for k, v in asdict(config).items() if k not in FROM_A}
            self.log(
                'info',
                f'env={env} db_path={db_path} settings={shown} '
                f'battery and sensors_ok from {a["robot_status_topic"]} (RobotStatus), '
                f'not sim_*. points={points} stop: speed {a["stop_speed_mps"]} m/s, '
                f'turn {a["stop_turn_radps"]} rad/s, hold {a["stop_hold_sec"]} s; '
                f'cancel_all_on_unknown_goal={a["cancel_all_on_unknown_goal"]} '
                f'signals: action {a["nav_action"]} (nav2_msgs/action/NavigateToPose, '
                f'frame {a["map_frame"]}), subscribe {a["robot_status_topic"]} '
                f'(RobotStatus) and {a["odom_topic"]} (Odometry), '
                f'{a["stalled_topic"]} (Bool, transient local) and '
                f'{a["stop_reason_topic"]} (UInt8); heartbeat {self.heartbeat_text()}. '
                'No velocity or e-stop output.')
            self.bridge = self._open_bridge(
                db_path, publish=self.publish_command, log=self._write_log,
                command_ready=self._a_ready, config=config,
                robot_inputs=self.link.readiness, on_close=self._closed_on_site,
                robot_moving=self.robot_moving, auto_allowed=self._auto_allowed,
                dock=self.dock_state, limit_abort_retry=self.env in ABORT_LIMIT_ENVS,
                **d_policy)
        # Newest dispatch_log row about auto mode already told or older than this run.
        self._d_off_seq = self.bridge.controller.auto['seq']
        # Real: ROS services other than cancel and auto_off run only while this ROS
        # graph cannot be reached from another machine (onboard_control.ros_local_only).
        self.onboard, self._onboard_told, self.ros_local = None, None, True
        self.p0 = self.dual = None
        if p0 or dispatch or self.gazebo_pi:
            from robot_mission.p0_observations import P0Observations
            self.dual = P0Observations()
            if p0:
                from robot_mission.p0_runtime import Simulation, p2_return_timeout_ns
                self.bridge.controller.return_timeout_ns = p2_return_timeout_ns(os.environ)
                self.p0 = Simulation(haiku, local_llm=os.getenv('P0_LOCAL_LLM') == '1')
        if env == 'real' or p0 or self.gazebo_pi:
            self._start_onboard(points, tcp)
        if p0 and os.getenv('P1_BATTERY') == '1':
            from robot_mission.p1_battery_gazebo import BatteryAdapter
            self.p1_battery = BatteryAdapter(self)
        # 진단 전용 (obs_interval): 판정·한도·명령에 쓰지 않는다.
        self.obs_diag = obs_interval.ObsIntervalDiag(
            receipt_limit_ns=config.frame_receipt_timeout_ns)
        self._obs_diag_summary_mono = time.monotonic_ns()
        self._obs_diag_event_mono = None
        self._obs_diag_suppressed = 0
        self._obs_diag_failed = False
        self._last_gazebo_health = None
        self._gazebo_diag_ns = None
        self.create_subscription(
            TargetObservationArray, '/perception/observations',
            self._robot_frame if self.dual else self.on_frame,
            OBSERVATION_QOS)
        # Operator console endpoints: C provisional, not agreed with D (C-D1).
        self.create_service(Trigger, '/mission_demo/approve', self.on_approve)
        self.create_service(Trigger, '/mission_demo/cancel', self.on_cancel)
        self.create_service(Trigger, '/mission_demo/recover', self.on_recover)
        self.create_service(Trigger, '/mission_demo/receive', self.on_receive)
        self.create_service(Trigger, '/mission_demo/return_unreceived',
                            self.on_return_unreceived)
        self.create_service(Trigger, '/mission_demo/resume', self.on_resume)
        self.create_service(Trigger, '/mission_demo/auto_on', self.on_auto_on)
        self.create_service(Trigger, '/mission_demo/auto_off', self.on_auto_off)
        # SetBool: data=true is the operator's on-site stop confirmation (C-D1).
        self.create_service(SetBool, '/mission_demo/close_on_site', self.on_close_on_site)
        self.state_pub = self.create_publisher(String, STATE_TOPIC, 10)
        self._state_text, self._state_mono = None, 0
        self.perf, self._tick_mono = d_link.Perf(), None
        self.perf_pub = self.create_publisher(String, PERF_TOPIC, 10)
        self.d_server, self.console, self._d_wake = None, None, None
        # TCP request lines handled until the next timer tick (d_link.REQUESTS_PER_TICK
        # per tick, shared by the timer and the wake-ups).
        self._d_budget = d_link.REQUESTS_PER_TICK
        if tcp['enable']:
            self._start_d_link(tcp, points, a['map_frame'])
        if config.locker_enabled:
            self._start_local_requests()
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.1, self.on_timer, clock=steady)
        self.create_timer(PERF_PERIOD_SEC, self.publish_perf, clock=steady)

    def _open_bridge(self, db_path, **kwargs):
        """Open the mission DB; refuse the start if it cannot be used (exit code 2)."""
        try:
            return MissionBridge(db_path, **kwargs)
        except sqlite3.Error as error:
            # A newer schema version, not a database, no such directory, locked...
            reason = f'mission database db_path={db_path} cannot be used: {error}'
            self.log('error', f'start refused: {reason}')
            raise StartRefused(reason) from error

    def _start_d_link(self, tcp, points, map_frame):
        """Open the D console TCP server last, so nothing after it can refuse the start."""
        protocol = d_link.Protocol(env=self.env, run_id=self.run_id,
                                   locker=self.bridge.config.locker_enabled)

        try:
            # Errors (busy, overload) are built when sent, so sent_ms is the sending time.
            self.d_server = d_link.Server(tcp['host'], tcp['port'], encode=protocol.encode,
                                          error=protocol.error, on_up=self.d_outage.up,
                                          on_down=self.d_outage.down)
        except OSError as error:
            reason = f'd_tcp {tcp["host"]}:{tcp["port"]} cannot be opened: {error}'
            self.log('error', f'start refused: {reason}')
            self.bridge.close()
            raise StartRefused(reason) from error

        def goal_pose(point):
            xyz = points.get(point)
            return (float(xyz[0]), float(xyz[1]), float(xyz[2]), map_frame) if xyz else None

        # Real, not bound to loopback: requests over TCP may only stop (cancel, auto_off).
        remote = self.onboard is not None and not onboard_control.loopback(tcp['host'])
        bridge = onboard_control.RemoteGuard(self.bridge) if remote else self.bridge
        self.console = d_link.Console(
            bridge, protocol, self.d_server.send, snapshot=self._state_data,
            goal_pose=goal_pose, log=self.log, perf=self.perf)
        # The server thread triggers this guard condition when a line arrives, so the
        # executor runs it at once instead of at the next 0.1 s tick. Triggering is
        # thread safe; a burst is one trigger (Server.woken).
        self._d_wake = self.create_guard_condition(self.on_d_wake)
        self.d_server.wake = self._d_wake.trigger
        host, port = self.d_server.address
        self.log(
            'warn',
            f'D console TCP link listening on {host}:{port}: line JSON v'
            f'{d_link.PROTOCOL_VERSION}, C proposal, not agreed with D (C-D1.6); '
            'no authentication, no encryption')

    def _start_onboard(self, points, tcp):
        """
        Onboard decision and CCTV input for real runs and the opt-in Gazebo profile.

        The robot decides by itself to refuse dispatches and to go back to base when the
        internet or the configured CCTV stream is lost; the server only gets a record. All of it is C
        provisional (C 임의, 다른 파트 미합의) and unverified on the real robot.
        """
        if self.p0:
            from robot_mission.p0_runtime import Diagnostics
            judge, feed = self.p0, Diagnostics(self, self.p0)
        elif self.gazebo_pi:
            from robot_mission.decision_feed import DecisionFeed
            from robot_mission.onboard_inference import pi_inference
            # Respect explicit opt-out on a shared bench. Never redirect to a remote host.
            target = ('off' if os.environ.get('C_DECISION_URL', '').strip().lower() == 'off'
                      else 'http://127.0.0.1:18770')
            judge, feed = pi_inference(), DecisionFeed(url=target)
        else:
            judge, feed = onboard_parts()
        base = points.get('base') or ()
        self.onboard = onboard_control.OnboardControl(
            judge, feed, base_xy=tuple(base[:2]) if len(base) >= 2 else None,
            start_mono=time.monotonic_ns(), require_position=self.gazebo_pi,
            require_consensus=self.gazebo_pi)
        if self.gazebo_pi:
            self.bridge.review_frame = self._onboard_tick
            self.bridge.before_auto_dispatch = self._gazebo_before_dispatch
        self.bridge.onboard = self.onboard.block
        if self.dual:
            self.ros_local = onboard_control.ros_local_only(os.environ)
            self.bridge.p0_idle_return = not self.gazebo_pi
            self.bridge.p0_base_xy = tuple(base[:2]) if len(base) >= 2 else None
            self.bridge.p0_target = self.dual.receipt_target
            self.onboard.cctv = self
            self.create_subscription(TargetObservationArray, '/perception/cctv/observations',
                                     self._fixed_frame, OBSERVATION_QOS)
            return
        self.create_subscription(CompressedImage, onboard_control.CCTV_TOPIC, self.on_cctv,
                                 qos_profile_sensor_data)
        self.ros_local = onboard_control.ros_local_only(os.environ)
        tcp_local = bool(tcp['enable']) and onboard_control.loopback(tcp['host'])
        self.log('warn',
                 'onboard decision on (real only, C provisional, not agreed with A, B or D, '
                 f'unverified on the robot): CCTV {onboard_control.CCTV_TOPIC}; a lost '
                 'internet or CCTV link refuses every dispatch, switches auto mode off and '
                 'returns to base. Requests other than cancel and auto_off are run only from '
                 f'the robot itself: ROS services {"yes" if self.ros_local else "refused"} '
                 '(ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST needed), D TCP '
                 f'{"yes (loopback)" if tcp_local else "refused or off"}')

    def on_cctv(self, msg):
        stamp = msg.header.stamp
        self.onboard.on_image(stamp.sec * NS_PER_SEC + stamp.nanosec, msg.data,
                              time.monotonic_ns())

    def state(self, mono):
        now = self.now()
        health = self.dual.health(now, mono)
        if getattr(self, 'gazebo_pi', False) and health != self._last_gazebo_health:
            self._log_gazebo_health(health, now, mono)
        if (health == 'stale' and self.p0 and self.p0.camera_up
                and self.bridge.controller.receipt_stale_pending(self.now())):
            return 'receipt_stale'
        return {'never': 'none', 'ok': 'ok'}.get(health, 'silent')

    # Gazebo와 Pi를 연결했을 때 CCTV 영상이 출동 판단 전에 만료되는 원인을 추적한다.
    # 촬영 후 경과 시간과 수신 후 경과 시간을 구분하고 아래에서 출동 조건도 기록한다.
    # 두 진단은 승인이나 출동 조건을 바꾸지 않는다. CCTV 없이 움직이는 시험은 별도 sync_01에서 다룬다.
    def _log_gazebo_health(self, health, now, mono):
        """Record the exact observation behind the decision, including expired frames
        that never reached on_frame. Keep simulation and monotonic times separate.
        """
        previous, self._last_gazebo_health = self._last_gazebo_health, health
        try:
            source = self.dual._cctv
            frame = source.frame
            stamp = time_to_ns(frame.header.stamp) if frame is not None else None
            event = dict(
                previous=previous, health=health, sim_ns=now, mono_ns=mono,
                session_id=frame.session_id if frame is not None else None,
                capture_ns=stamp, receipt_mono_ns=source.mono_ns if frame is not None else None,
                capture_age_ms=obs_interval.to_ms(now - stamp) if stamp is not None else None,
                since_receipt_ms=(obs_interval.to_ms(mono - source.mono_ns)
                                  if frame is not None else None),
                source_status=(obs_interval.status_name(frame.source_status)
                               if frame is not None else None))
            self.log('info', 'gazebo_cctv_health ' + json.dumps(event, sort_keys=True))
        except Exception:  # noqa: B902 - diagnostics must never alter the decision
            pass

    def _gazebo_before_dispatch(self, now, mono, inputs, attempt_id):
        # 주기 표본 사이에 CCTV 회복 대기가 끝날 수 있어 같은 프레임의 출동 입력을 기록한다.
        self._gazebo_dispatch_diag(now, mono, self._state_data(now, mono),
                                   inputs=inputs, attempt_id=attempt_id)

    def _gazebo_dispatch_diag(self, now, mono, data, *, inputs=None, attempt_id=None):
        """Read-only sample of bridge inputs, never an approval or a dispatch."""
        if attempt_id is None:
            if self._gazebo_diag_ns is not None and 0 <= now - self._gazebo_diag_ns < NS_PER_SEC:
                return
            self._gazebo_diag_ns = now
        try:
            from robot_mission import dispatch
            bridge = self.bridge
            if inputs is None:
                inputs = bridge.inputs(mono, ros_now=now)
            frame = bridge.frame
            valid = {}
            if frame is not None and now > 0:
                for ob in frame.observations:
                    key = (frame.camera_id, frame.session_id, ob.track_id)
                    found = candidate(frame, key, now)
                    if found is not None:
                        valid[key] = found
            confirmed = [key for key, ob in valid.items() if dispatch.helmet_confirmed(ob)]
            reasons = []
            if now <= 0:
                reasons.append('clock_unset')
            elif frame is None:
                reasons.append('no_frame')
            elif len(confirmed) != 1:
                reasons.append(bridge._select(now)[1])
            elif not data.get('open'):
                target, = confirmed
                reasons = bridge.controller._unmet(valid[target], target, bridge.session,
                                                   inputs, now, False, dispatch.FIXED)
            event = {k: data.get(k) for k in (
                'phase', 'mission_id', 'goal', 'estop', 'a_ready', 'auto_on', 'auto_hold_reasons',
                'onboard_block', 'onboard_return', 'onboard_hold', 'onboard_decision')}
            event.update(sim_ns=now, mono_ns=mono, battery=inputs.battery,
                         robot_xy=inputs.robot_xy, sensors_ok=inputs.sensors_ok,
                         source_ok=inputs.source_ok, loaded=data.get('loaded', inputs.loaded),
                         locker_enabled=bridge.config.locker_enabled,
                         capture_ns=time_to_ns(frame.header.stamp) if frame is not None else None,
                         session_id=frame.session_id if frame is not None else None,
                         candidates=len(valid), confirmed=len(confirmed), manual_checks=reasons)
            if attempt_id is not None:
                event.update(sample='before_auto_dispatch', attempt_id=attempt_id,
                             a_ready=inputs.robot_ready, onboard_hold=inputs.onboard_hold,
                             onboard_block=inputs.onboard_block, onboard_return=inputs.onboard_return)
                if len(confirmed) == 1 and inputs.confirmed == confirmed[0]:
                    target = confirmed[0]
                    event['auto_checks'] = bridge.controller._unmet(
                        valid[target], target, inputs.robot_session, inputs, now, True, dispatch.FIXED)
                    event['observation_id'] = valid[target].observation_id
            self.log('info', 'gazebo_dispatch_diag ' + json.dumps(event, sort_keys=True))
        except Exception as error:  # noqa: B902 - diagnostics must never alter the decision
            self.log('warn', f'gazebo_dispatch_diag failed: {type(error).__name__}')

    def _robot_frame(self, msg):
        now = self.now()
        mono = time.monotonic_ns()
        self.dual.onboard(msg, now, mono)
        if self.bridge.p0_bound and self.dual.latest_onboard(msg, now, mono):
            self.bridge._recheck_ppe(msg, now, self.bridge.p0_bound)

    def _fixed_frame(self, msg):
        if self.p0 and not self.p0.camera_up:
            return
        now = self.now()
        accepted = self.dual.cctv(msg, now, time.monotonic_ns())
        if accepted:
            self.on_frame(msg)
        if self.gazebo_pi:
            try:
                info = dict(session_id=msg.session_id, capture_ns=time_to_ns(msg.header.stamp),
                            sim_ns=now, accepted=accepted, intake=classify_frame(msg, now_ns=now),
                            tracks=[dict(track=ob.track_id, helmet=ob.helmet.state,
                                         confirmed=ob.helmet.confirmed_state,
                                         position_valid=ob.position_valid,
                                         valid_until_ns=time_to_ns(ob.valid_until))
                                    for ob in msg.observations])
                self.log('info', 'gazebo_intake ' + json.dumps(info))
            except Exception as error:  # noqa: B902 - optional diagnostics only
                self.log('warn', f'gazebo_intake failed: {type(error).__name__}')

    def _onboard_tick(self, now=None, mono=None):
        """One onboard decision per tick, before the bridge acts on it."""
        if self.onboard is None:
            return
        if now is None:
            now, mono = self.now(), time.monotonic_ns()
        try:
            m = self.bridge.controller.current()
            candidate = self.bridge.candidate_id(now)
        except sqlite3.Error:
            m, candidate = None, ''
        active = m is not None and m.phase not in CLOSED
        if self.p0:
            self.p0.check_link(self.bridge, now, mono)
        event = self.onboard.update(
            mono, mission_id=m.mid if active else '', phase=m.phase if active else '',
            robot_xy=self.link.readiness(mono)['robot_xy'],
            stopped=self.robot_moving(mono) is False if self.gazebo_pi else None,
            advice_allowed=bool(active and m.phase == 'operator_wait' and not m.recovering
                                and m.point != 'base' and m.reason != 'estop'
                                and self.bridge.estop_state(mono)[0] == 'released'),
            candidate_id='' if active else candidate)
        told = (event['action'], event['reason'])
        if told != self._onboard_told:
            self._onboard_told = told
            self.log('warn', f'onboard decision action={told[0]} reason={told[1]}')

    def close_onboard(self):
        if self.onboard is not None:
            self.onboard.close()

    def _start_local_requests(self):
        """
        Open C's own operator topics for the locker stop; none while it is off.

        D holds the only TCP connection, so C's operator tool sends the same JSON line
        here. C test path (C 임의, 다른 파트 미합의): D does not use it.
        """
        if self.console is None:
            self.log('warn', f'{LOCAL_TOPIC} not opened: it needs d_tcp_enable. Without it '
                             'the load cannot be confirmed and every trip returns unreceived')
            return
        self.local_pub = self.create_publisher(String, LOCAL_REPLY_TOPIC, 10)
        self.create_subscription(String, LOCAL_TOPIC, self.on_local_request, 10)

    def on_local_request(self, msg):
        """Handle one operator line like a TCP line, on this (the executor) thread."""
        if self.closing or self.stop_requested():
            self.console.shutting_down = True
        self._apply_d_outage()
        for answer in self.console.on_local(msg.data.encode('utf-8', 'replace'),
                                            self.now(), time.monotonic_ns()):
            self.local_pub.publish(String(data=json.dumps(answer, ensure_ascii=False)))
        self._drain()

    def close_d_link(self):
        """Refuse further TCP requests, then close the server and its thread."""
        if self.console is not None:
            self.console.shutting_down = True
        if self.d_server is not None:
            self.d_server.wake = None
            # Answer what is already queued with shutting_down, then send it out
            # (at most 0.1 s) before the sockets close.
            self.console.drain(self.d_server.inbox, self.now(), time.monotonic_ns(),
                               max_lines=d_link.MAX_PENDING_LINES,
                               live=self.d_server.live)
            self.d_server.close(flush_sec=0.1)
            self.d_server = None

    def d_link_status(self):
        """Return the TCP link health for the state topic; None when the link is off."""
        if self.console is None:
            return None
        server = self.d_server
        return {'alive': bool(server and server.alive),
                'connected': bool(server and server.connected),
                'errors': server.errors if server else 0}

    def _apply_d_outage(self):
        """
        Switch auto mode off once D has been lost for 10 s (d_outage), and save it.

        Until it is saved it is tried again every tick, and the bridge opens no automatic
        mission meanwhile (d_auto_blocked). The open mission is not touched.
        """
        if self.closing or self.stop_requested():
            return

        def turn_off():
            ok, self._d_off_text = self.bridge.d_disconnected(
                self.now(), time.monotonic_ns())
            return ok

        saved = self.d_outage.settle(time.monotonic_ns(), turn_off)
        if saved:
            self._log_d_off()
        elif saved is False and not self._d_off_failed:
            self.log('error', 'D link: lost, but auto mode off is not saved (retrying, no '
                              f'automatic dispatch meanwhile): {self._d_off_text}')
        if saved is not None:
            self._d_off_failed = not saved

    def _log_d_off(self):
        """Say what the outage did: switched auto mode off, or found it off already."""
        lost = f'D link: lost for {self.d_outage.limit_ns / NS_PER_SEC:g} s'
        try:
            auto = self.bridge.controller.auto
        except sqlite3.Error as error:
            self.log('warn', f'{lost}, auto mode is off (reason unreadable: {error})')
            return
        # The bridge may have switched it off itself just before this call, so its answer
        # does not tell; a new row with our reason does.
        reasons = auto.get('reasons', [])
        if reasons == ['d_disconnected'] and auto['seq'] > self._d_off_seq:
            self._d_off_seq = auto['seq']
            self.log('warn', f'{lost}, auto mode switched off; an open mission goes on')
        else:
            self.log('info', f'{lost}, nothing changed: auto mode was already off '
                             f'reasons={",".join(reasons)}')

    def _serve_d_link(self):
        """Timer part of the TCP link: restart a dead thread, drain with a new budget."""
        if self.console is None or self.d_server is None:
            return
        if not self.d_server.alive and self.d_server.start():
            self.log('error', 'D link: server thread had stopped; restarted')
        self._d_budget = d_link.REQUESTS_PER_TICK
        self._drain_d_link()

    def on_d_wake(self):
        """Guard condition: the TCP thread queued something; handle it now."""
        if self.console is not None and self.d_server is not None:
            self._drain_d_link()

    def _drain_d_link(self):
        """Handle what the TCP thread received, on this (the executor) thread."""
        self.d_server.woken()   # first: an event queued from here on wakes again
        if self.closing or self.stop_requested():
            self.console.shutting_down = True
        # At most d_link.REQUESTS_PER_TICK request lines per 0.1 s tick, counted across
        # the wake-ups: A supervision in the timer keeps its pace whatever the console
        # sends. Lines beyond it wait for the next tick.
        self._d_budget -= self.console.drain(
            self.d_server.inbox, self.now(), time.monotonic_ns(), after_line=self._drain,
            max_lines=max(0, self._d_budget), live=self.d_server.live,
            before=self._apply_d_outage)

    def _start_a(self, a, points, config):
        # Imported here so the mock run needs neither Nav2 nor the new interfaces.
        from action_msgs.srv import CancelGoal
        from nav2_msgs.action import NavigateToPose
        from nav_msgs.msg import Odometry
        from project_robot_interfaces.msg import RobotStatus
        from rclpy.action import ActionClient
        from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
        from std_msgs.msg import Bool, UInt8

        self.NavigateToPose = NavigateToPose
        self.link = a_link.ALink(
            points, map_frame=a['map_frame'], log=self.log,
            status_timeout_ns=int(a['status_timeout_sec'] * NS_PER_SEC),
            stop_speed_mps=a['stop_speed_mps'], stop_turn_radps=a['stop_turn_radps'],
            stop_hold_ns=int(a['stop_hold_sec'] * NS_PER_SEC),
            send_timeout_ns=config.response_timeout_ns,
            cancel_all_on_unknown_goal=a['cancel_all_on_unknown_goal'] is True)
        self.cancel_all_pending, self.cancel_all_waiting = [], False
        self.nav = ActionClient(self, NavigateToPose, a['nav_action'])
        self.cancel_all = self.create_client(
            CancelGoal, a['nav_action'].rstrip('/') + '/_action/cancel_goal')
        self.handles = {}
        # QoS: C provisional, not agreed with A (C-A1 #14, OPEN-07).
        self.create_subscription(RobotStatus, a['robot_status_topic'], self.on_robot, 10)
        # Best effort also matches a reliable publisher (Gazebo bridge or the robot).
        self.create_subscription(Odometry, a['odom_topic'], self.on_odom,
                                 qos_profile_sensor_data)
        # A publishes /nav/stalled latched (depth 1, transient local; A reply C-A8 #3).
        self.create_subscription(
            Bool, a['stalled_topic'], self.on_stalled,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(UInt8, a['stop_reason_topic'], self.on_stop_reason, 10)
        self.heartbeat, self.heartbeat_pub = None, None
        if a['heartbeat_enable'] is True:
            # A new session per start: A cancels every goal when it changes (C-A3.3 #2).
            self.heartbeat = a_link.Heartbeat(uuid.uuid4().hex[:8])
            self.heartbeat_pub = self.create_publisher(String, a['heartbeat_topic'], 10)
            # Steady clock: a /clock pause or jump in Gazebo never stops the signal.
            self.create_timer(a_link.HEARTBEAT_PERIOD_SEC, self.send_heartbeat,
                              clock=Clock(clock_type=ClockType.STEADY_TIME))

    def heartbeat_text(self):
        if self.heartbeat is None:
            return 'off (heartbeat_enable false)'
        return (f'on {self.heartbeat_pub.topic_name} session={self.heartbeat.session} '
                f'every {a_link.HEARTBEAT_PERIOD_SEC} s')

    def send_heartbeat(self):
        """Publish one liveness signal; none once the shutdown cleanup has started."""
        if self.heartbeat is None or self.closing or (self.p0 and not self.p0.heartbeat_up):
            return
        self.heartbeat_pub.publish(String(data=self.heartbeat.beat()))

    def _a_ready(self):
        """Nav2 action server up and /nav/stalled not true."""
        if self.p0 and (not self.p0.nav_ready or not self.p0.link_ok(time.monotonic_ns())):
            return False
        return self.link.ready(self.nav.server_is_ready())

    def on_stalled(self, msg):
        self.link.on_stalled(msg.data)

    def on_stop_reason(self, msg):
        self.link.on_stop_reason(msg.data, time.monotonic_ns())
        self._report_estop()

    def _report_estop(self):
        """
        Pass one actual A report to MissionBridge.on_estop(active, now, mono).

        Called only from the RobotStatus and /safety/stop_reason callbacks, never from a
        timer: when A falls silent no report goes out and the bridge's freshness decides.
        """
        mono = time.monotonic_ns()
        active = self.link.estop_report(mono)
        if active is None:
            return
        self.bridge.on_estop(active, self.now(), mono)
        self._drain()

    def now(self):
        return self.get_clock().now().nanoseconds

    def log(self, level, text):
        """Log one line, whatever an ID, a path or an error text in it contains."""
        self._write_log(level, one_line(text))

    def _write_log(self, level, text):
        """Log text that is escaped already (the bridge escapes its own lines)."""
        # rclpy rejects one call site that logs at different severities.
        logger = self.get_logger()
        if level == 'error':
            logger.error(text)
        elif level == 'warn':
            logger.warning(text)
        else:
            logger.info(text)

    # ------------------------------------------------------------ to A
    def publish_command(self, data):
        if self.closing and data.get('kind') == 'move':
            self.log('warn', f'shutting down, move not sent goal={data.get("goal")}')
            return
        if self.link is None:
            self.pub.publish(String(data=json.dumps(data)))
            return
        requests, events = self.link.command(
            data, self.now(), time.monotonic_ns(), server_ready=self.nav.server_is_ready())
        self._run(requests)
        self.events.extend(events)

    def _run(self, requests):
        for request in requests:
            if isinstance(request, a_link.Send):
                self._send_goal(request)
            elif isinstance(request, a_link.Cancel):
                handle = self.handles.get(request.goal)
                if handle is not None:
                    self._cancel_handle(request.goal, handle)
                else:
                    self.log('error', f'A link: no handle to cancel goal={request.goal}')
            elif isinstance(request, a_link.CancelAll):
                self.cancel_all_pending.append((request.reason, time.monotonic_ns()))
        self._send_cancel_all()

    def _send_cancel_all(self):
        """Send pending cancel-all requests; keep them until the service is ready."""
        mono = time.monotonic_ns()
        for reason, since in self.cancel_all_pending:
            if mono - since > CANCEL_ALL_EXPIRY_NS:
                self.log('error', f'A link: cancel-all dropped after {CANCEL_ALL_EXPIRY_NS} '
                                  f'ns without the service ({reason}). Stop the robot on site.')
        self.cancel_all_pending = [(r, t) for r, t in self.cancel_all_pending
                                   if mono - t <= CANCEL_ALL_EXPIRY_NS]
        if not self.cancel_all_pending:
            self.cancel_all_waiting = False
            return
        if not self.cancel_all.service_is_ready():
            if not self.cancel_all_waiting:  # log once per wait, retried every tick
                self.cancel_all_waiting = True
                self.log('warn', 'A link: cancel-all service not ready, will retry '
                                 f'({self.cancel_all_pending[-1][0]})')
            return
        reason = '; '.join(r for r, _ in self.cancel_all_pending)
        self.cancel_all_pending, self.cancel_all_waiting = [], False
        # Zero goal ID and zero stamp: the action server cancels every goal.
        self.cancel_all.call_async(self.cancel_all.srv_type.Request()).add_done_callback(
            lambda f: self._on_cancel_all_answer(reason, f))

    def _on_cancel_all_answer(self, reason, future):
        try:
            answer = future.result()
            code = a_link.CANCEL_CODES.get(answer.return_code, answer.return_code)
            self.log('info' if answer.return_code in (0, 3) else 'error',
                     f'A link: cancel-all answer return_code={code} '
                     f'goals_canceling={len(answer.goals_canceling)} ({reason})')
        except Exception as error:  # noqa: B902
            self.log('error', f'A link: cancel-all failed ({reason}): {error!r}')

    def _send_goal(self, request):
        p = request.pose
        msg = self.NavigateToPose.Goal()
        # stamp stays 0: A runs on another clock. C provisional, not agreed (C-A1 #2).
        msg.pose.header.frame_id = p.frame_id
        msg.pose.pose.position.x, msg.pose.pose.position.y = p.x, p.y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = p.qz, p.qw
        msg.behavior_tree = ''
        try:
            future = self.nav.send_goal_async(msg)
        except Exception as error:  # noqa: B902 - any failure means not sent
            self._feed(self.link.send_failed(
                request.goal, self.now(), time.monotonic_ns(), repr(error)))
            return
        future.add_done_callback(lambda f, g=request.goal: self._on_goal_answer(g, f))

    # ---------------------------------------------------------- from A
    def _on_goal_answer(self, goal, future):
        now, mono = self.now(), time.monotonic_ns()
        try:
            handle = future.result()
        except Exception as error:  # noqa: B902
            self._feed(self.link.send_failed(goal, now, mono, repr(error)))
            return
        uuid_hex = bytes(handle.goal_id.uuid).hex() if handle.accepted else ''
        if handle.accepted:
            self.handles[goal] = handle
            handle.get_result_async().add_done_callback(
                lambda f, g=goal: self._on_result(g, f))
        requests, events = self.link.goal_response(goal, handle.accepted, uuid_hex, now, mono)
        self._run(requests)
        self._feed(events)

    def _on_result(self, goal, future):
        handle = self.handles.pop(goal, None)
        try:
            status = future.result().status
        except Exception as error:  # noqa: B902
            self.log('error', f'A link: result unreadable goal={goal}: {error!r}; '
                              'treated as aborted and canceled')
            status = a_link.STATUS_ABORTED
            if handle is not None:
                self._cancel_handle(goal, handle)
        self._feed(self.link.result(goal, status, self.now(), time.monotonic_ns()))

    def _cancel_handle(self, goal, handle):
        try:
            handle.cancel_goal_async().add_done_callback(
                lambda f: self._on_cancel_answer(goal, f))
        except Exception as error:  # noqa: B902
            self.log('error', f'A link: cancel not sent goal={goal}: {error!r}')

    def cancel_own_goals(self, wait_sec=0.5):  # 0.5 s: C provisional, no request
        """
        On shutdown, cancel every goal this node still holds a handle for.

        No move goes out from here on. After the wait, the handles still held (a
        goal accepted meanwhile, or a lost first cancel) are canceled once more.
        """
        self.closing = True
        if self.console is not None:
            self.console.shutting_down = True   # the TCP link closes only after this
        if self.link is None:
            # mock: a move that went out just before the stop signal is canceled too.
            goal = self.bridge.shutdown_cancel()
            if goal:
                self.log('warn', f'mock A: shutting down, canceled own goal={goal}')
                time.sleep(MOCK_CANCEL_WAIT_SEC)   # let the cancel leave before exit
            return
        for goal, handle in list(self.handles.items()):
            self.log('warn', f'A link: shutting down, canceling own goal={goal}')
            self._cancel_handle(goal, handle)
        end = time.monotonic() + wait_sec
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
        for goal, handle in list(self.handles.items()):
            self._cancel_handle(goal, handle)

    def _on_cancel_answer(self, goal, future):
        try:
            self.link.cancel_response(goal, future.result().return_code)
        except Exception as error:  # noqa: B902
            self.log('warn', f'A link: cancel answer unreadable goal={goal}: {error!r}')

    def on_robot(self, msg):
        requests, events = self.link.on_status(msg, self.now(), time.monotonic_ns())
        self._run(requests)
        self._feed(events)
        self._report_estop()

    def on_odom(self, msg):
        t = msg.twist.twist
        self.odom_finite = all(math.isfinite(v) for v in (
            t.linear.x, t.linear.y, t.angular.z))
        self.link.on_odom(t.linear.x, t.linear.y, t.angular.z, time.monotonic_ns())

    def robot_moving(self, mono):
        """
        Whether C's own odometry judgement says the robot moves; None if it cannot tell.

        False only after the robot stood still for stop_hold_sec, so a speed passing
        through zero still counts as moving. None without odometry, when the newest one
        is older than the link's odom timeout, or when its values are not finite.
        C provisional stop judgement, not agreed with A (C-A1 #4).
        """
        link = self.link
        if (link is None or link.odom_mono is None or not self.odom_finite
                or not 0 <= mono - link.odom_mono <= link.odom_timeout_ns):
            return None
        return link.still_since is None or mono - link.still_since < link.stop_hold_ns

    def dock_state(self, mono):
        """Return (dock_evidence.judge result, its inputs) from A's status and /odom."""
        a = self.link.readiness(mono)
        seen = {'fresh': self.link.fresh(mono), 'charging': a['charging'],
                'robot_xy': a['robot_xy'], 'moving': self.robot_moving(mono)}
        found = dock_evidence.judge(**seen, dock=self.dock, simulated=self.env == 'gazebo')
        return found, seen | {'dock': self.dock, 'battery': a['battery']}

    def _feed(self, events):
        self.events.extend(events)
        self._drain()

    def _drain(self):
        """Hand queued A events to the bridge, never from inside a bridge call."""
        if self._draining:
            return
        self._draining = True
        try:
            while self.events:
                self.bridge.on_status(self.events.popleft(), self.now(), time.monotonic_ns())
        finally:
            self._draining = False

    # ------------------------------------------------------- B, timer, operator
    def on_frame(self, msg):
        mono = time.monotonic_ns()
        self._obs_diag_frame(msg, mono)
        if getattr(self, 'p1_battery', None):
            self.p1_battery.observe(msg)
        self.bridge.on_frame(msg, self.now(), time.monotonic_ns())
        # input_lost can arise inside bridge.on_frame itself: look right after it.
        self._obs_diag_mission(None, 'frame')
        self._drain()

    # ---------------------------------------------- B 수신 진단 (결정에 쓰지 않음)
    def _obs_diag_limit(self):
        return getattr(getattr(self.bridge, 'config', None), 'frame_timeout_ns', None)

    def _obs_diag_guard(self, error):
        """진단 실패는 노드를 멈추지 않는다. 처음 한 번만 남기고 진단을 끈다."""
        if not self._obs_diag_failed:
            self._obs_diag_failed = True
            self.log('warn', f'obs_rx_diag disabled after an error: {error!r}')

    def _obs_diag_log(self, event, mono):
        """사건 한 줄. tick_cause는 최소 OBS_DIAG_EVENT_NS 간격(그 사이 것은 개수만 셈)."""
        if event is None:
            return
        if event.get('kind') == 'tick_cause':
            last = self._obs_diag_event_mono
            if last is not None and mono - last < OBS_DIAG_EVENT_NS:
                self._obs_diag_suppressed += 1
                return
            self._obs_diag_event_mono = mono
            event = event | {'suppressed_before': self._obs_diag_suppressed}
            self._obs_diag_suppressed = 0
        self.log('info', 'obs_rx_diag event '
                 + json.dumps(event, sort_keys=True, ensure_ascii=False))

    def _obs_diag_frame(self, msg, mono):
        """콜백에 도착한 순간(단조 시계)과 그 source_status를 기록한다."""
        if self._obs_diag_failed:
            return
        try:
            self._obs_diag_log(self.obs_diag.on_frame(
                mono, self.now(), msg.source_status, len(msg.observations),
                self._obs_diag_limit()), mono)
        except Exception as error:  # noqa: B902 - diagnostics never affect the node
            self._obs_diag_guard(error)

    def _obs_diag_mission(self, data, where):
        """
        C 임무의 실제 reason·phase·mission_id가 바뀌면 그때의 수신 정황과 함께 남긴다.

        data: 이 틱의 mission_state dict, 또는 None (on_frame 뒤: 마지막 커밋 상태를 본다).
        accepted: fixed_mission이 대상 카메라에서 받아들인 최신 프레임의 ROS 시각(읽기만).
        """
        if self._obs_diag_failed:
            return
        try:
            mono, now = time.monotonic_ns(), self.now()
            controller = self.bridge.controller
            if data is None:
                # No DB read here: only the last committed mission held in memory. After a
                # storage failure current() would read the DB, so leave it to the tick.
                if not getattr(controller, '_known_ok', False) or controller.alarm is not None:
                    return
                m = controller.current()
                data = {} if m is None else {
                    'mission_id': m.mid, 'phase': m.phase, 'point': m.point,
                    'reason': m.reason, 'target': list(m.target)}
            target = data.get('target') if data.get('mission_id') else None
            accepted = (getattr(controller, '_rx_ns', {}).get(target[0])
                        if target else None)
            self._obs_diag_log(self.obs_diag.on_mission(
                mono, now, self._obs_diag_limit(), data, where, accepted), mono)
        except Exception as error:  # noqa: B902 - diagnostics never affect the node
            self._obs_diag_guard(error)

    def _obs_diag_tick(self, now, mono, data):
        """틱마다 수신 정황을 분류하고 임무 사유 변화를 본다. 30 s마다 요약."""
        if self._obs_diag_failed:
            return
        try:
            self._obs_diag_log(self.obs_diag.on_tick(
                mono, now, self._obs_diag_limit(), active=bool(data.get('open'))), mono)
            self._obs_diag_mission(data, 'tick')
            if mono - self._obs_diag_summary_mono >= OBS_DIAG_SUMMARY_NS:
                self._obs_diag_summary_mono = mono
                self.log_obs_diag('summary', mono)
        except Exception as error:  # noqa: B902 - diagnostics never affect the node
            self._obs_diag_guard(error)

    def obs_diag_report(self, mono=None):
        mono = time.monotonic_ns() if mono is None else mono
        return {'summary': self.obs_diag.summary(mono),
                'limit_ms': obs_interval.to_ms(self._obs_diag_limit()),
                'receipt_limit_ms': obs_interval.to_ms(
                    self.obs_diag.receipt_limit(self._obs_diag_limit())),
                'recent_events': self.obs_diag.recent_events(10),
                'note': 'C diagnostic only; not used by any decision (C provisional)'}

    def log_obs_diag(self, label, mono=None):
        """요약 한 줄 (label: summary 또는 final)."""
        report = self.obs_diag_report(mono)
        report.pop('recent_events')
        self.log('info', f'obs_rx_diag {label} '
                 + json.dumps(report, sort_keys=True, ensure_ascii=False))

    def on_status(self, msg):
        self.bridge.on_status(msg.data, self.now(), time.monotonic_ns())

    def on_timer(self):
        start = time.monotonic_ns()
        if self._tick_mono is not None:
            self.perf.sample('tick_gap_ms', start - self._tick_mono)
        self._tick_mono = start
        self._apply_d_outage()   # before anything of this tick can dispatch
        if self.link is not None:
            requests, events = self.link.tick(self.now(), time.monotonic_ns())
            self._run(requests)
            self.events.extend(events)
            self._send_cancel_all()
        self._onboard_tick()
        self.bridge.tick(self.now(), time.monotonic_ns())
        self._drain()
        self._serve_d_link()
        # One mission state read per tick, for D and for ROS alike.
        now, mono = self.now(), time.monotonic_ns()
        data = self._state_data(now, mono)
        if self.gazebo_pi:
            self._gazebo_dispatch_diag(now, mono, data)
        self._obs_diag_tick(now, mono, data)
        state = (data, d_link.change_key(data))
        if self.console is not None and self.d_server is not None:
            self.console.step(now, mono, state=state)
        self.publish_state(state, mono)
        self.perf.sample('tick_ms', time.monotonic_ns() - start)

    def publish_perf(self):
        """Publish the maxima of the last period, only while someone subscribes."""
        data = self.perf.take()
        if self.perf_pub.get_subscription_count() > 0:
            self.perf_pub.publish(String(data=json.dumps(data, sort_keys=True)))

    def _state_data(self, now, mono):
        data = self.bridge.mission_state(now, mono)
        if self.onboard is not None and 'onboard_reasons' in data:
            # The opinion belongs to the tick before the bridge advanced. Keep its
            # original mission and phase. Never forward free text or a stale opinion.
            event = self.onboard.event
            if event and data['onboard_return'] != onboard_control.STALE:
                data['onboard_decision'] = {k: event.get(k) for k in (
                    'action', 'api', 'local', 'internet_ok', 'cctv_ok', 'mission_id', 'phase')}
            else:
                data['onboard_decision'] = None
            if getattr(self, 'p1_battery', None):
                data['battery_mode'] = self.p1_battery.sample(mono)[0]
        data['env'] = self.env
        # Where stop_ns comes from: C's own /odom judgement outside mock (C-A1 #4).
        data['stop_source'] = 'mock_a' if self.link is None else 'c_odom_judgement'
        # D console TCP link health (C provisional, C-D1.6); null when the link is off.
        data['d_link'] = self.d_link_status()
        return data

    def publish_state(self, state=None, mono=None):
        """
        Publish mission_state when it changed, or every STATE_PERIOD_NS.

        state is (data, change_key) taken this tick (see on_timer), or None to read it.
        """
        if state is None:
            mono = time.monotonic_ns()
            data = self._state_data(self.now(), mono)
            # Time fields count only as present or not (d_link.change_key): a stop
            # evidence refreshed every 0.1 s is not a change.
            state = (data, d_link.change_key(data))
        data, text = state
        mono = time.monotonic_ns() if mono is None else mono
        if text == self._state_text and mono - self._state_mono < STATE_PERIOD_NS:
            return
        self._state_text, self._state_mono = text, mono
        self.state_pub.publish(String(data=json.dumps(data, sort_keys=True)))

    def on_approve(self, request, response):
        if self._shutting_down(response):
            return response
        response.success, response.message = self.bridge.approve(
            self.now(), time.monotonic_ns())
        self._drain()
        return response

    def on_recover(self, request, response):
        if self._shutting_down(response):
            return response
        response.success, response.message = self.bridge.recover(
            self.now(), time.monotonic_ns())
        self._drain()
        return response

    def on_cancel(self, request, response):
        if self._shutting_down(response, stops=True):
            return response
        response.success, response.message = self.bridge.cancel(
            self.now(), time.monotonic_ns())
        self._drain()
        return response

    def _closed_on_site(self, mid):
        """Stop supervising a mission closed on site; its cancel was already sent."""
        self.link.close_mission(mid, time.monotonic_ns())

    def _auto_allowed(self):
        return not (self.closing or self.stop_requested())

    def _shutting_down(self, response, stops=False):
        """
        Refuse an operator request during the shutdown cleanup: never a false accept.

        Real: also refuse a request that is not a stop (stops False) while the ROS
        services can be called from another machine, so no server or remote screen
        decides a dispatch, an approval or a resume of the real robot.
        """
        stopping = self.closing or self.stop_requested()
        if stopping:
            response.success, response.message = False, 'refused: shutting_down'
        elif not (stops or self.ros_local):
            response.success, response.message = False, onboard_control.REFUSED
            return True
        return stopping

    def _operator(self, call, response, *args, stops=False):
        if self._shutting_down(response, stops):
            return response
        response.success, response.message = call(*args, self.now(), time.monotonic_ns())
        self._drain()
        return response

    def on_receive(self, request, response):
        return self._operator(self.bridge.receive, response)

    def on_return_unreceived(self, request, response):
        return self._operator(self.bridge.return_unreceived, response)

    def on_resume(self, request, response):
        return self._operator(self.bridge.resume, response)

    def on_auto_on(self, request, response):
        if not self._shutting_down(response):
            self._apply_d_outage()   # save an owed off first, so it cannot undo this one
        return self._operator(self.bridge.auto_on, response)

    def on_auto_off(self, request, response):
        return self._operator(self.bridge.auto_off, response, stops=True)

    def on_close_on_site(self, request, response):
        return self._operator(self.bridge.close_on_site, response, request.data is True)


class Stopper:
    """
    SIGINT and SIGTERM handling of the node process.

    The handler never raises: an exception raised while rclpy converts a message in
    C++ comes out as a TypeError or RuntimeError instead (seen in Gazebo). The first
    signal only sets requested; main's spin loop checks it every SPIN_SEC and starts
    the cleanup (cancel own goals, wait, cancel again, close the DB) on the normal
    path. Later signals are counted and do not cut the cleanup: ros2 launch sends
    SIGINT to the process group and again to the process. If the cleanup itself
    hangs, a signal that comes GIVE_UP_SEC after the cleanup began, or the
    GIVE_UP_EXTRA-th extra signal, ends the process at once with that signal's
    default action.
    """

    GIVE_UP_SEC = 3.0
    GIVE_UP_EXTRA = 3

    def __init__(self, clock=time.monotonic, kill=None):
        self.clock, self.kill = clock, kill or self._default_kill
        self.requested = False   # the first signal asked for the shutdown
        self.cleaning_since = None
        self.extra = 0           # signals after the shutdown began

    def install(self):
        signal.signal(signal.SIGINT, self)
        signal.signal(signal.SIGTERM, self)

    def cleanup(self):
        """Mark the start of the cleanup: from here every signal is an extra one."""
        if self.cleaning_since is None:
            self.cleaning_since = self.clock()

    def __call__(self, signum, frame):
        if not self.requested and self.cleaning_since is None:
            self.requested = True
            return
        self.extra += 1
        since = self.cleaning_since
        if self.extra >= self.GIVE_UP_EXTRA or (
                since is not None and self.clock() - since >= self.GIVE_UP_SEC):
            self.kill(signum)

    @staticmethod
    def _default_kill(signum):
        signal.signal(signum, signal.SIG_DFL)
        os.kill(os.getpid(), signum)

    @staticmethod
    def restore():
        signal.signal(signal.SIGTERM, signal.SIG_DFL)
        signal.signal(signal.SIGINT, signal.default_int_handler)


# The spin loop wakes at least this often to see a stop request. Python runs a signal
# handler only between bytecodes, so this bounds the reaction time; callbacks and
# timers run exactly as with rclpy.spin.
SPIN_SEC = 0.1
# mock: wait after the shutdown cancel so the message leaves the process. C provisional.
MOCK_CANCEL_WAIT_SEC = 0.05


def main(args=None):
    # Handle Ctrl+C ourselves so the context is still valid to cancel our goals.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stopper = Stopper()
    stopper.install()
    node, refused = None, False
    executor = rclpy.get_global_executor()
    try:
        node = MissionNode()
        # Only reads the flag the signal handler sets; the handler itself still only
        # sets flags.
        node.stop_requested = lambda: stopper.requested
        executor.add_node(node)
        while not stopper.requested and executor.context.ok():
            executor.spin_once(timeout_sec=SPIN_SEC)
    except StartRefused:
        refused = True
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        stopper.cleanup()
        if node is not None:
            # The cancel goes out before anything that may wait. TCP requests that still
            # arrive meanwhile are answered shutting_down (closing), never run.
            try:
                node.cancel_own_goals()
            except Exception as error:  # noqa: B902 - never block shutdown
                node.get_logger().error(f'shutdown cancel failed: {error!r}')
            try:
                node.close_d_link()
            except Exception as error:  # noqa: B902 - never block shutdown
                node.get_logger().error(f'D link close failed: {error!r}')
            if stopper.extra:
                node.get_logger().info(
                    f'{stopper.extra} more stop signal(s) during the shutdown cleanup; '
                    'the cleanup was finished first')
            onboard = getattr(node, 'onboard', None)
            if onboard is not None:
                onboard.close()
            try:
                node.log_obs_diag('final')
            except Exception as error:  # noqa: B902 - never block shutdown
                node.get_logger().error(f'obs_rx_diag final failed: {error!r}')
            node.bridge.close()
            executor.remove_node(node)
            node.destroy_node()
        rclpy.try_shutdown()
        stopper.restore()
    if refused:
        raise SystemExit(2)


if __name__ == '__main__':
    main()
