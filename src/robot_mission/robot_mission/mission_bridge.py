"""
Glue between B frames, mock A status JSON and the Controller. No ROS imports.

Simulation-only rehearsal: every SIM_ONLY_* value is made up for the mock run and
must not be used for Gazebo or hardware. Mission decisions stay in the Controller;
this module builds its inputs, feeds it events and forwards the commands it returns.
Only a fixed handover point is supported.

Every method takes now (ROS clock ns) and mono (monotonic ns) from the caller and
must be called from one thread. A ROS clock that has not started (now <= 0) makes
every method do nothing. The heartbeat also has to be fresh on the monotonic clock,
so a frozen or jumping ROS clock cannot keep the robot state alive.
"""

from dataclasses import dataclass
import json
import sqlite3
import uuid

from . import dispatch, dock_evidence, hold_inputs, mission_db, ppe_recheck
from .fixed_mission import candidate, CLOSED, Command, Controller, Mission, RESULTS
from .observation_intake import DEFAULT_MAX_FUTURE_NS, SOURCE_CAMERA_OK, time_to_ns
from .onboard_control import at_base

WARN_EVERY_NS = 10_000_000_000  # a repeated warning is logged at most this often
# SIM_ONLY_*: C provisional values for the mock test, not agreed with A, B or D (see the
# table in docs/parts/C_임무_운영_통합/협업요청.md).
SIM_ONLY_HANDOVER_POINT = 'sim_handover_1'
SIM_ONLY_MAP_VERSION = 'sim_map_v0'
SIM_ONLY_CONFIG_VERSION = 'sim_config_v0'
SIM_ONLY_LOADED = True
SIM_ONLY_SENSORS_OK = True
SIM_ONLY_BATTERY = 1.0
SIM_ONLY_MIN_BATTERY = 0.2
SIM_ONLY_HEARTBEAT_FRESHNESS_NS = 500_000_000
SIM_ONLY_FRAME_TIMEOUT_NS = 1_000_000_000
# Highest wall-clock receipt limit of B frames that the Gazebo demo may set
# (SimConfig.frame_receipt_timeout_ns). C provisional, not agreed with B (C-B1 #4).
MAX_FRAME_RECEIPT_TIMEOUT_NS = 2_000_000_000
SIM_ONLY_RESPONSE_TIMEOUT_NS = 2_000_000_000
SIM_ONLY_STOP_TIMEOUT_NS = 2_000_000_000
# Auto mode only. C provisional, not agreed with any part (OPEN-08): no automatic trip
# to the same target key for the first, to anyone for the second, after a mission ended.
SIM_ONLY_REDISPATCH_NS = 300_000_000_000
SIM_ONLY_AUTO_COOLDOWN_NS = 30_000_000_000

# Locker stop before the handover (user decision 12-21, asked by A), off unless switched on.
# How long the robot waits there for the operator to confirm the load: C provisional
# (C 임의, 다른 파트 미합의), loading was never timed.
SIM_ONLY_LOAD_TIMEOUT_NS = 120_000_000_000

# Self-approval is limited to the camera ID of B's fake publisher.
DEMO_CAMERA_ID = 'fake_cctv_0'

# Session and goal IDs that A reports, same limit as a_link.MAX_ID_CHARS. Wider than
# d_link.MAX_ID_CHARS (128) on purpose: that one is the console protocol's limit for IDs
# typed or made by D (C-D1.6), this one only guards the log against a broken A status.
MAX_ID_CHARS = 256
# A hold keeps its hold_id if the same target is approvable again within this time, so
# one flickering B frame does not void the item on the console. C provisional, not
# agreed with B or D.
HOLD_KEEP_NS = 2_000_000_000
# Auto mode: the same wait for an input is recorded again in hold_inputs at most this
# often, as the Controller does for its hold rows. C provisional, no request.
WAIT_REPEAT_NS = 10_000_000_000
# Least time between two dock_evidence rows. C provisional, no request.
DOCK_RECORD_NS = 1_000_000_000
# Operator requests come over std_srvs services, which carry no request ID, operator or
# mission ID: each call gets a fresh request ID and this placeholder operator.
# C provisional, not agreed with D (C-D1).
CONSOLE_OPERATOR = 'console_no_identity'
# Onboard return (real and P0, see onboard_return). C provisional (C 임의, 다른 파트 미합의):
# the name recorded as the operator, and how often a refused return is tried again.
ONBOARD_OPERATOR = 'onboard'
ONBOARD_RETRY_NS = 5_000_000_000
# What close_on_site records as the operator's on-site evidence, by the SetBool value.
# C provisional (C-D1).
CLOSE_EVIDENCE = ('operator confirmed on site through /mission_demo/close_on_site '
                  '(SetBool data=true); the request carries no evidence text or identity')
CLOSE_NOT_CONFIRMED = ('operator did not confirm the stop on site: /mission_demo/'
                       'close_on_site called with SetBool data=false; the request carries '
                       'no evidence text or identity')
EVENTS = {'heartbeat', 'accepted', 'success', 'aborted', 'canceled', 'rejected', 'stopped'}


@dataclass(frozen=True)
class SimConfig:
    """Simulation-only Inputs and Settings values. The node exposes each as sim_<name>."""

    handover_point: str = SIM_ONLY_HANDOVER_POINT
    map_version: str = SIM_ONLY_MAP_VERSION
    config_version: str = SIM_ONLY_CONFIG_VERSION
    loaded: bool = SIM_ONLY_LOADED
    sensors_ok: bool = SIM_ONLY_SENSORS_OK
    battery: float = SIM_ONLY_BATTERY
    min_battery: float = SIM_ONLY_MIN_BATTERY
    heartbeat_freshness_ns: int = SIM_ONLY_HEARTBEAT_FRESHNESS_NS
    frame_timeout_ns: int = SIM_ONLY_FRAME_TIMEOUT_NS
    response_timeout_ns: int = SIM_ONLY_RESPONSE_TIMEOUT_NS
    stop_timeout_ns: int = SIM_ONLY_STOP_TIMEOUT_NS
    redispatch_ns: int = SIM_ONLY_REDISPATCH_NS
    auto_cooldown_ns: int = SIM_ONLY_AUTO_COOLDOWN_NS
    receipt_stale_grace_ns: int = 0
    receipt_grace_ns: int = 0  # 0: off. Set in the mock and Gazebo files only.
    # Gazebo demo only, see MissionBridge._receipt_ok. None: frame_timeout_ns on both clocks.
    frame_receipt_timeout_ns: int | None = None
    # mock and Gazebo only, see locker_problem. While on, loaded above is ignored: only
    # confirm_load says that the helmet is on the robot.
    locker_enabled: bool = False
    load_timeout_ns: int = SIM_ONLY_LOAD_TIMEOUT_NS


def receipt_timeout_problem(env, config):
    """Return why frame_receipt_timeout_ns must refuse the start, or ''."""
    value, age = config.frame_receipt_timeout_ns, config.frame_timeout_ns
    name = 'sim_frame_receipt_timeout_ns'
    if value is None:
        return ''
    if env != 'gazebo':
        return f'{name} is for the Gazebo demo only, refused for env={env}'
    if (type(value) is not int or type(age) is not int
            or not 0 < age <= value <= MAX_FRAME_RECEIPT_TIMEOUT_NS):
        return (f'{name} must be an integer from sim_frame_timeout_ns ({age!r}) to '
                f'{MAX_FRAME_RECEIPT_TIMEOUT_NS}, got {value!r}')
    return ''


def locker_problem(env, config):
    """Return why the locker settings must refuse the start, or ''."""
    # Checked while off too: the Controller takes no other value.
    if type(config.load_timeout_ns) is not int or config.load_timeout_ns <= 0:
        return f'sim_load_timeout_ns must be an integer > 0, got {config.load_timeout_ns!r}'
    if config.locker_enabled is False:
        return ''
    if config.locker_enabled is not True:
        return f'sim_locker_enabled must be true or false, got {config.locker_enabled!r}'
    if env not in ('mock', 'gazebo'):
        return f'sim_locker_enabled is for mock and Gazebo only, refused for env={env}'
    return ''


def one_line(text):
    """
    Return text with every non-printable character escaped, so it logs as one line.

    Same rule as the ID checks (str.isprintable): line breaks, terminal escapes, NUL and
    text-direction marks become escape codes; letters of any script and spaces stay. A
    backslash is doubled, so a typed backslash-n differs from an escaped line break.
    Apply it once per line.
    """
    text = str(text)
    if text.isprintable() and '\\' not in text:
        return text
    return ''.join(c if c.isprintable() and c != '\\'
                   else c.encode('unicode_escape').decode('ascii') for c in text)


def parse_status(text):
    """Return (event, session, goal, stamp_ns), or None for anything malformed."""
    try:
        data = json.loads(text)
    except (TypeError, ValueError, RecursionError):
        return None
    if not isinstance(data, dict):
        return None
    event, session = data.get('event'), data.get('session')
    goal, stamp = data.get('goal'), data.get('stamp_ns')
    if not isinstance(event, str) or event not in EVENTS:
        return None
    if not isinstance(session, str) or not session or not isinstance(goal, str):
        return None
    # IDs go to the log: a lone surrogate would raise there, a newline would forge lines.
    if any(len(v) > MAX_ID_CHARS or not v.isprintable() for v in (session, goal)):
        return None
    if type(stamp) is not int or not 0 < stamp < 2 ** 63:
        return None
    if (event == 'heartbeat') != (goal == ''):
        return None
    return event, session, goal, stamp


# Marks "no state recorded" for MissionBridge._estop_idle (None is a valid state).
_IDLE_UNSET = object()


class MissionBridge:
    """Keeps a Controller, the newest B frame and the newest mock A heartbeat."""

    # P0 opt-ins, set on the instance by the node; all off by default. C provisional
    # (C 임의, 다른 파트 미합의).
    p0_idle_return = False   # go back to base on a lost link with no open mission
    p0_base_xy = None        # base (x, y) in the map frame; unset: no idle return
    p0_target = None
    p0_bound = None
    p0_receipt_ok = None     # p0_receipt_ok(now, mono): only True lets receive go on

    def __init__(self, db_path, *, publish, log, command_ready, config=SimConfig(),
                 demo_approve_once=False, robot_inputs=None, on_close=None,
                 robot_moving=None, auto_allowed=None, dock=None, limit_abort_retry=False,
                 env='mock', run_id=None, d_auto_blocked=None, onboard=None):
        """
        Take publish(command_dict) and log(level, text) callables.

        robot_inputs(mono), if given, returns A's battery, sensors_ok and robot_xy and
        replaces the SIM_ONLY battery and sensors values (None means unknown).
        on_close(mission_id), if given, is called after a mission was closed on site, so
        the A link can stop supervising its goals.
        robot_moving(mono), if given, returns True or False from fresh motion evidence,
        or None when C cannot tell; True refuses close_on_site.
        auto_allowed(), if given, must return True for an automatic dispatch; the node
        uses it to open no mission while it shuts down.
        dock(mono), if given, returns (dock_evidence.judge result, its inputs); only
        shown and recorded, never used to decide.
        limit_abort_retry is passed on to the Controller (simulation only).
        env and run_id name this run in the database (table runs), nothing else. run_id
        must be new for every start of C; None: made here, see self.run_id.
        d_auto_blocked(mono), if given, returns True while D has been gone too long for
        auto mode (user decision 12-22: 10 s, timed by the node); auto mode is then
        switched off, cannot be switched on, and opens no mission.
        onboard(mono), if given (real and P0), returns (hold, block, lost) reasons, '' for
        none: hold keeps auto mode from opening a mission, block refuses every dispatch,
        lost (internet or CCTV) also ends an approach and sends the robot back to base
        (onboard_return).
        """
        self.config = config
        self.publish, self.command_ready = publish, command_ready
        # Every line may hold IDs from B, A or the operator: none can forge a second line.
        self.log = lambda level, text: log(level, one_line(text))
        self.robot_inputs = robot_inputs
        self.on_close = on_close
        self.robot_moving = robot_moving
        self.auto_allowed = auto_allowed or (lambda: True)
        self.d_auto_blocked = d_auto_blocked or (lambda mono: False)
        self.onboard = onboard or (lambda mono: ('', '', ''))
        self.review_frame = None
        self.before_auto_dispatch = None  # Optional Gazebo observer, never a gate.
        self._onboard_tried = None   # (mono, number) of the newest onboard return request
        self._p0_returned = False    # an idle return was opened in this loss of the link
        self._p0_estop_ns = 0        # ROS ns of the newest active e-stop report
        self.dock = dock or (lambda mono: (dock_evidence.NOTHING, {}))
        self._dock_last = dict(dock_evidence.NOTHING)   # newest recorded judgement
        self._dock_mono = None   # when it was recorded by this process
        self._auto_mid = None   # ID of the next auto mission, kept until it is opened
        self._auto_wait = []    # why auto mode, while on, opened no mission on the last frame
        self._held = None       # the open approval hold, see holds
        self._held_mono = 0     # when its target was last approvable
        self.controller = Controller(
            db_path, freshness_ns=config.heartbeat_freshness_ns,
            settings=dispatch.Settings(
                min_battery=config.min_battery,
                response_timeout_ns=config.response_timeout_ns,
                stop_timeout_ns=config.stop_timeout_ns,
                frame_timeout_ns=config.frame_timeout_ns,
                redispatch_ns=config.redispatch_ns,
                cooldown_ns=config.auto_cooldown_ns,
                receipt_stale_grace_ns=config.receipt_stale_grace_ns or None,
                receipt_grace_ns=config.receipt_grace_ns),
            limit_abort_retry=limit_abort_retry, env=env, run_id=run_id,
            config_version=config.config_version, locker_enabled=config.locker_enabled,
            load_timeout_ns=config.load_timeout_ns)
        self.run_id = self.controller.run_id
        self.frame, self.frame_mono = None, 0
        self._frame_ns = 0      # ROS time at which self.frame arrived
        self._wait_last, self._wait_seen = None, {}   # see _record_wait
        self.session, self.heartbeat_ns, self.heartbeat_mono = None, None, None
        self._estop = None     # (active, mono of the newest report, ROS ns it began), on_estop
        # Mission state on which Controller.estop(True) last did nothing (_IDLE_UNSET: none).
        self._estop_idle = _IDLE_UNSET
        m = self.controller.state
        # Any history, open or closed, uses up the one demo approval.
        self.demo_pending = bool(demo_approve_once) and m is None
        self.restart_cancel = bool(m) and m.phase not in CLOSED and m.live
        self.undelivered = ''  # cancelled goal whose cancel A may have missed
        self._last_trace = None
        self._last_note = None
        self._raw_result = {}  # goal -> the stamp A put on its final result
        self._warned = {}      # repeated warning -> (last mono, suppressed count)
        self._recheck = None   # newest ppe_rechecks row as a dict, see _recheck_ppe
        self._load_recheck()
        self._load_dock()
        # Answers to console requests, see stored_request. C provisional, not agreed with D.
        self.controller.db.execute(
            'CREATE TABLE IF NOT EXISTS d_replies(request TEXT PRIMARY KEY, now INTEGER, '
            'key TEXT, c_reply TEXT, a_result TEXT, watch TEXT)')
        # What each refused or waiting dispatch rested on. Nothing reads it to decide; the
        # layout is C provisional, not agreed with B or D.
        self.controller.db.execute(
            'CREATE TABLE IF NOT EXISTS hold_inputs(seq INTEGER PRIMARY KEY AUTOINCREMENT, '
            'now INTEGER, kind TEXT, request TEXT, log_seq INTEGER, reasons TEXT, '
            'causes TEXT, captured_ns INTEGER, data TEXT)')
        self._log_seq = self.controller.db.execute(
            'SELECT coalesce(max(seq), 0) FROM dispatch_log').fetchone()[0]
        self._report()

    def close(self):
        self.controller.close()

    def _receipt_ok(self, mono, ros_now):
        """
        Whether the newest B frame arrived recently enough.

        Less than frame_timeout_ns ago on the monotonic clock. Only with
        frame_receipt_timeout_ns set (Gazebo demo: simulated time runs slower than wall
        time) also up to that wall limit, while the same frame is younger than
        frame_timeout_ns on the ROS clock. An unknown or reversed ROS clock gives no
        extension, and a frozen one ends at the wall limit.
        """
        c, wall = self.config, mono - self.frame_mono
        if 0 <= wall < c.frame_timeout_ns:
            return True
        return (c.frame_receipt_timeout_ns is not None
                and 0 <= wall < c.frame_receipt_timeout_ns
                and ros_now is not None and ros_now > 0 and self._frame_ns > 0
                and 0 <= ros_now - self._frame_ns < c.frame_timeout_ns)

    def inputs(self, mono, now=None, *, ros_now=None):
        """
        Return the dispatch inputs; with now also the target B confirms right now.

        ros_now is only for _receipt_ok; without it the strict wall limit applies.
        """
        c, f = self.config, self.frame
        alive = (self.heartbeat_mono is not None
                 and 0 <= mono - self.heartbeat_mono < c.heartbeat_freshness_ns)
        robot = self.robot_inputs(mono) if self.robot_inputs else {
            'battery': c.battery, 'sensors_ok': c.sensors_ok, 'robot_xy': None}
        hold, block, lost = self.onboard(mono)
        return dispatch.Inputs(
            onboard_hold=hold, onboard_block=block, onboard_return=lost,
            confirmed=self._select(now)[0] if now is not None and f is not None else None,
            source=(f.camera_id, f.session_id) if f is not None else None,
            source_ok=(f is not None and f.source_status == SOURCE_CAMERA_OK
                       and self._receipt_ok(mono, ros_now)),
            handover_point=c.handover_point, map_version=c.map_version,
            config_version=c.config_version,
            # With the locker stop only the mission's own confirmed load counts.
            loaded=None if c.locker_enabled else c.loaded,
            sensors_ok=robot['sensors_ok'], battery=robot['battery'],
            robot_ready=alive and self.session is not None and bool(self.command_ready()),
            robot_session=self.session,
            robot_stamp_ns=self.heartbeat_ns if alive else None,
            robot_xy=robot['robot_xy'])

    # C-A9 #8. The caller (the node) maps A's stop reason to active and calls on_estop on
    # every report, not only on a change. Reports older than heartbeat_freshness_ns make
    # the state unknown, which refuses a return resume. C provisional, not agreed with A.
    def on_estop(self, active, now, mono):
        """A's emergency stop is on (True) or off (False) as of now."""
        if now <= 0:
            return
        if not isinstance(active, bool):
            self.log('warn', f'emergency stop report ignored: {active!r}')
            return
        if active:
            self._p0_estop_ns = now
        old = self._estop
        fresh = old is not None and 0 <= mono - old[1] < self.config.heartbeat_freshness_ns
        same = fresh and old[0] == active
        # A gap or a change starts a new period: a release counts from its own report.
        self._estop = (active, mono, old[2] if same else now)
        if not same:
            self._estop_idle = _IDLE_UNSET   # a new period always reaches the Controller
            self.log('warn' if active else 'info',
                     f'A emergency stop {"on" if active else "off"}')
        if active:
            self._estop_on(now, mono)

    def _estop_on(self, now, mono):
        """
        Pass one e-stop-on report to the Controller, skipping a repeat that cannot act.

        A reports every 0.04 to 0.2 s while its e-stop is on. Controller.estop(True) on
        the very state it last left untouched does nothing again, so such a repeat costs
        one read here instead of a write transaction. The read sees other writers; any
        change of the mission (even a timestamp) and every case in
        Controller.estop_repeat_idle (clock, storage alarm, lock with auto on) call the
        Controller again. The bridge's own e-stop freshness (_estop) is refreshed by
        on_estop before this either way.

        late_inputs only lets the Controller refuse its late-report exception while A is
        silent on the monotonic clock and no tick has seen that yet. If they cannot be
        built, the report still goes through, without that exception.
        """
        c = self.controller
        try:
            m = c.state
        except sqlite3.Error:
            m = _IDLE_UNSET   # never idle: the Controller call below handles the failure
        if m is not _IDLE_UNSET and m == self._estop_idle and c.estop_repeat_idle(m, now):
            return
        try:
            late_inputs = self.inputs(mono, ros_now=now)
        except Exception as error:  # noqa: B902 - nothing may hold back an e-stop report
            late_inputs = dispatch.Inputs()   # all unknown: A counts as lost
            self.log('error', f'cannot build the inputs for a late e-stop report: {error!r}')
        try:
            command = c.estop(True, now=now, late_inputs=late_inputs)
        except sqlite3.Error as error:
            self._estop_idle = _IDLE_UNSET
            self.log('error', f'storage_failure recording the emergency stop: {error}')
            self._report()
            return
        # Idle only if nothing was sent or written: the committed state is the one read.
        after = c._known if c._known_ok else _IDLE_UNSET
        idle = (m is not _IDLE_UNSET and command is None and after == m
                and c.alarm is None and not c._clock_fault)
        self._estop_idle = m if idle else _IDLE_UNSET
        self._send(command)
        self._report()

    def estop_state(self, mono):
        """Return ('active' | 'released' | 'unknown', ROS ns the state began, 0 if unknown)."""
        e = self._estop
        if e is None or not 0 <= mono - e[1] < self.config.heartbeat_freshness_ns:
            return 'unknown', 0
        return ('active' if e[0] else 'released'), e[2]

    def _note(self, text):
        """Log a waiting or refusal reason once per change."""
        if text != self._last_note:
            self._last_note = text
            self.log('info', text)

    def _report(self, committed=False):
        """
        Log new hold reasons and any change of goal or phase.

        Return how many hold or refusal rows of the Controller were new; their inputs are
        recorded here. committed: the caller's transactions have just committed in this
        process (end of _step), so the trace uses that state without another read.
        """
        db, held = self.controller.db, 0
        try:
            rows = db.execute(
                'SELECT seq,kind,data,now,request FROM dispatch_log WHERE seq>? ORDER BY seq',
                (self._log_seq,)).fetchall()
            m = self.controller.current() if committed else self.controller.state
        except sqlite3.Error as error:
            self.log('error', f'storage_failure {error}')
            return held
        for seq, kind, data, at, request in rows:
            self._log_seq = seq
            if kind in ('hold', 'refused'):
                held += 1
                reasons = json.loads(data)['reasons']
                self.log('warn', f'held reasons={",".join(reasons)}')
                self._record_inputs(at, kind, reasons, request, seq)
            elif kind == 'on':
                self.log('warn', 'auto mode on: C may dispatch without an approval')
            elif kind == 'off':
                self.log('warn', f'auto mode off '
                                 f'reasons={",".join(json.loads(data)["reasons"])}')
        if m is None:
            return held
        trace = (f'trace observation_id={m.basis.get("observation_id", "")} '
                 f'mission_id={m.mid} goal={m.goal} phase={m.phase} '
                 f'recovering={str(m.recovering).lower()} reason={m.reason}')
        if trace != self._last_trace:
            self._last_trace = trace
            self.log('info', trace)
        return held

    def _describe(self, now):
        """Return hold_inputs.describe() of the newest frame; it must never stop a decision."""
        try:
            return hold_inputs.describe(self.frame, self._frame_ns, now,
                                        self.config.frame_timeout_ns)
        except Exception as error:  # noqa: B902 - an explanation only
            self.log('error', f'cannot describe the inputs: {error!r}')
            return ['describe_failed'], None

    def _record_inputs(self, now, kind, reasons, request=None, log_seq=None):
        """
        Record the inputs behind a refusal in hold_inputs; a failure changes nothing else.

        log_seq is the dispatch_log row it explains, None if the selection ended it before
        the Controller saw a target.
        """
        causes, data = self._describe(now)
        try:
            self.controller.db.execute(
                'INSERT INTO hold_inputs(now,kind,request,log_seq,reasons,causes,'
                'captured_ns,data) VALUES (?,?,?,?,?,?,?,?)',
                (now, kind, request, log_seq, json.dumps(reasons), json.dumps(causes),
                 data and data['captured_ns'],
                 json.dumps({'input': data, 'robot_session': self.session,
                             'robot_stamp_ns': self.heartbeat_ns})))
        except (sqlite3.Error, OverflowError) as error:
            self.log('error', f'storage_failure recording the inputs of a {kind}: {error}')

    def _record_wait(self, now, reasons):
        """
        Record why auto mode found nobody to dispatch to: once per change, not per frame.

        A reason that comes back within WAIT_REPEAT_NS (flickering input) adds no row.
        """
        key = (tuple(reasons), tuple(self._describe(now)[0]))
        if key == self._wait_last:
            return
        self._wait_seen = {k: at for k, at in self._wait_seen.items()
                           if 0 <= now - at < WAIT_REPEAT_NS}
        if key in self._wait_seen:
            return
        self._wait_last, self._wait_seen[key] = key, now
        self.log('warn', f'auto wait reasons={",".join(reasons)} causes={",".join(key[1])}')
        self._record_inputs(now, 'auto_wait', reasons)

    def _send(self, command):
        if command is None:
            return
        try:
            m = self.controller.state
        except sqlite3.Error:
            m = None
        # A cancel can be returned while storage fails; use the last committed mission.
        m = m or self.controller._known
        data = {'kind': command.kind, 'goal': command.goal, 'session': command.session,
                'point': command.point, 'mission_id': m.mid if m else '',
                'observation_id': m.basis.get('observation_id', '') if m else ''}
        self.log('info', f'command kind={command.kind} observation_id='
                         f'{data["observation_id"]} mission_id={data["mission_id"]} '
                         f'goal={command.goal}')
        self.publish(data)
        if command.kind == 'cancel':
            self.undelivered = ''

    def _resend_cancel(self, now, mono):
        """
        Send the cancel again, once per reconnection, if A was unreachable meanwhile.

        The Controller cancels a goal automatically only once. Without this, a cancel
        sent during an outage is lost and A keeps driving after it comes back.
        """
        m = self.controller._known
        if not m or m.phase in CLOSED or not m.live or not m.cancel_sent:
            self.undelivered = ''
            return
        fault = dispatch.robot_fault(
            self.inputs(mono, ros_now=now), m.session, now, self.config.heartbeat_freshness_ns)
        if fault == 'robot_session_changed':
            self.undelivered = ''  # That A is gone; the new one never had this goal.
        elif fault or not self.command_ready():
            if self.undelivered != m.goal:
                self.undelivered = m.goal
                self.log('warn', f'A unreachable, will resend the stop request goal={m.goal}')
        elif self.undelivered == m.goal:
            self._send(Command('cancel', m.goal, m.session, m.point, goal_seq=m.goal_seq))

    def _claim(self, now, mono):
        try:
            # _step's watch has just committed: its state, without another read. The
            # claim itself re-reads inside its own transaction.
            m = self.controller.current()
            if not m or m.phase != 'pending' or m.recovering:
                return
            if self.estop_state(mono)[0] == 'active':
                # Never queue a goal behind the emergency stop: the Controller turns it
                # into an operator wait (or drops a first goal never issued).
                self._send(self.controller.estop(True, now=now))
                return
            if self.frame is None and 'idle_return' not in m.basis:
                return   # An idle return needs no B frame: the CCTV may be what was lost.
            inputs = self.inputs(mono, now, ros_now=now)
            # Only the return goal to base (after a receipt or an unreceived return)
            # takes A's readiness here; the Controller still checks robot_unmet and the
            # stop evidence. A handover or locker claim sets its own readiness after its full
            # checks, so a mission opened without inputs (old DB) never starts on it.
            self._send(self.controller.handle(
                'claim', m.goal, m.session, now=now, frame=self.frame, inputs=inputs,
                ready=inputs.robot_ready if m.point == 'base' else False))
        except sqlite3.Error as error:
            self.log('error', f'storage_failure during claim: {error}')

    def _step(self, now, mono, frame=None):
        if self.d_auto_blocked(mono):
            # Before anything is claimed: an auto mission not yet sent must not start.
            self.d_disconnected(now, mono)
        self._send(self.controller.watch(self.inputs(mono, ros_now=now), now=now, frame=frame))
        if self.restart_cancel and self.session is not None and self.command_ready():
            m = self.controller._known
            result = self.controller.cancel(m.mid, now=now)
            self.log('warn', f'restart with a live goal: cancel status={result.status}')
            self._send(result.command)
            self.restart_cancel = result.command is None and result.status == 'not_recorded'
        self._resend_cancel(now, mono)
        if self.demo_pending:
            self._demo_approve(now, mono)
        if frame is not None:
            self._auto_dispatch(now, mono)
        self._claim(now, mono)
        # Every write of this step has just committed in this process: no second read.
        self._report(committed=True)

    def _auto_dispatch(self, now, mono):
        """
        Let the Controller open one auto mission on the newest frame, if auto mode is on.

        Every condition is the Controller's. The move itself is claimed like the one of
        an approved mission. One mission ID is reused until it is opened, so a waiting
        dispatch is one hold record per change of its reasons, not one per frame.
        """
        try:
            if not self.controller.auto['on']:
                self._auto_wait, self._wait_last = [], None
                return
            m = self.controller.state
            target = None
            if m and m.phase not in CLOSED:
                reasons = ['active_mission']
            elif not self.auto_allowed():
                reasons = ['shutting_down']
            elif self.d_auto_blocked(mono):
                # Only when _step could not record the switch-off.
                reasons = ['d_disconnected']
            elif self.estop_state(mono)[0] == 'active':
                reasons = ['estop_active']
            else:
                target, reason = self._select(now)
                reasons = [reason]
            if target is None:
                self._record_wait(now, reasons)
            else:
                self._wait_last = None
            if target is not None:
                # C provisional format like an approved mission's (C-D1); mode says auto.
                self._auto_mid = self._auto_mid or 'demo-' + uuid.uuid4().hex
                inputs = self.inputs(mono, now, ros_now=now)
                if self.before_auto_dispatch is not None:
                    try:
                        self.before_auto_dispatch(now, mono, inputs, self._auto_mid)
                    except Exception as error:  # Diagnostic failures must not change approval.
                        self.log('warn', f'pre-dispatch diagnostic failed: {type(error).__name__}')
                reasons = self.controller.auto_dispatch(
                    self._auto_mid, target, self.frame, inputs, now=now)
                if not reasons:
                    self.log('info', f'auto dispatch mission_id={self._auto_mid}')
                    self._auto_mid, self.demo_pending = None, False
            elif reasons != self._auto_wait:
                self._warn_every(('auto', *reasons), mono,
                                 f'auto dispatch waiting reasons={reasons[0]}')
            self._auto_wait = reasons if self.controller.auto['on'] else []
        except sqlite3.Error as error:
            self.log('error', f'storage_failure during auto dispatch: {error}')

    def auto_on(self, now, mono, *, request_id=None, operator=None):
        """
        Operator switches auto mode on. Return (success, message).

        The Controller refuses it while locked or without B, A, map or config version,
        and records the request, the baseline, the inputs and the settings.
        """
        self._who('auto_on', request_id, operator)
        if now <= 0:
            return False, 'refused: clock_unset'
        if self.d_auto_blocked(mono):
            return self._refused('auto_on', ['d_disconnected'])
        try:
            self._start(now, mono)
            reasons = self.controller.enable_auto(
                request_id or uuid.uuid4().hex, operator or CONSOLE_OPERATOR,
                self.inputs(mono, now, ros_now=now), now=now)
            if reasons:
                return self._refused('auto_on', reasons)
            self._report()
            return True, 'auto mode on'
        except sqlite3.Error as error:
            return False, f'refused: storage_failure {error}'

    def auto_off(self, now, mono, *, request_id=None, operator=None):
        """
        Operator switches auto mode off; never refused. Return (success, message).

        An open mission goes on: ending it is a separate cancel.
        """
        self._who('auto_off', request_id, operator)
        try:
            was_on = self.controller.auto['on']
            self.controller.disable_auto(operator or CONSOLE_OPERATOR, now=now)
            self._auto_wait = []
            self._report()
            return True, 'auto mode off' if was_on else 'auto mode was already off'
        except sqlite3.Error as error:
            # The Controller switches it off before any later write, so before any move.
            return False, f'refused: storage_failure {error}'

    def d_disconnected(self, now, mono):
        """
        Switch auto mode off because D is gone. Return (success, message).

        Like auto_off: an open mission goes on, and only an operator switches auto mode
        on again, not a reconnection. Writes nothing while it is off, so a timer may
        repeat it.
        """
        try:
            if not self.controller.auto['on']:
                return True, 'auto mode was already off'
            self.controller.d_disconnected(now=now)
            self._auto_wait = []
            self._report()
            return True, 'auto mode off'
        except sqlite3.Error as error:
            self._warn_every(('d_disconnected',), mono,
                             f'storage_failure switching auto mode off: {error}')
            return False, f'refused: storage_failure {error}'

    def holds(self, now, mono):
        """
        Return what waits for an operator approval because auto mode is off.

        At most one item: the single target an approve call would take right now, judged
        with the approval's own conditions and without writing anything. Same hold_id
        and since_ns while it stays or comes back within HOLD_KEEP_NS; another target,
        a mission or auto mode ends it. [C proposal], not agreed with D.
        """
        c = self.controller
        try:
            m = c.state
            ended = c.auto['on'] or (m is not None and m.phase not in CLOSED)
            target = None if ended else self._approvable(now, mono)
        except sqlite3.Error:
            ended, target = False, None
        if ended or not 0 <= mono - self._held_mono <= HOLD_KEEP_NS:
            self._held = None
        if target is None:
            return []
        if self._held is None or self._held['target'] != target:
            self._held = {'hold_id': 'hold-' + uuid.uuid4().hex, 'target': target,
                          'reason': 'auto_off', 'since_ns': now}
        self._held_mono = mono
        return [dict(self._held)]

    def hold_known(self, hold_id, now, mono):
        """
        Whether hold_id is the open hold, or the one whose target just flickered.

        In the second case an approval is still judged on the newest frame and refused
        with its own reason.
        """
        self.holds(now, mono)
        return self._held is not None and self._held['hold_id'] == hold_id

    def _approvable(self, now, mono):
        c = self.controller
        if now <= 0 or self.frame is None or c.alarm:
            return None
        target, _ = self._select(now)
        if target is None or self._used(target, now) or c._conflict(target[0]):
            return None
        unmet = c._unmet(candidate(self.frame, target, now), target, self.session,
                         self.inputs(mono, ros_now=now), now, False, dispatch.FIXED)
        return None if unmet else target

    def on_frame(self, frame, now, mono):
        if now <= 0:
            return
        self.frame, self.frame_mono, self._frame_ns = frame, mono, now
        # Gazebo-Pi must invalidate the previous candidate's votes before auto dispatch.
        if self.review_frame is not None:
            self.review_frame(now, mono)
        self._step(now, mono, frame)
        if self.p0_target is None:
            self._recheck_ppe(frame, now)

    def _load_recheck(self):
        db = self.controller.db
        if not db.execute("SELECT 1 FROM sqlite_master WHERE name='ppe_rechecks'").fetchone():
            return
        row = db.execute('SELECT mission,observation,captured_ns,result FROM ppe_rechecks '
                         'ORDER BY seq DESC LIMIT 1').fetchone()
        if row:
            self._recheck = dict(zip(('mission', 'observation', 'captured_ns', 'result'), row))

    def _recheck_ppe(self, frame, now, bound=None):
        """
        Record the helmet state seen after the receipt, once per change of the result.

        Own table ppe_rechecks ([C proposal], not agreed with B or D); nothing reads it
        to decide. The mission and its receipt stay as they are. Runs until the mission
        closes (C provisional: no recheck deadline is agreed).
        """
        try:
            m = self.controller.state
            if not m or not m.received or m.phase in CLOSED or 'receipt' not in m.basis:
                return
            last = self._recheck if (self._recheck or {}).get('mission') == m.mid else None
            after = m.basis['receipt']['received_ns']
            if bound and bound[0] != m.mid:
                return
            found = ppe_recheck.judge(
                frame, bound[1] if bound else m.target, now_ns=now,
                after_ns=max(after, last['captured_ns']) if last else after)
            if found is None or (last and found[0] == last['result']):
                return
            result, ob = found
            row = {'mission': m.mid, 'observation': ob.observation_id,
                   'captured_ns': time_to_ns(ob.last_seen), 'result': result}
            with self.controller.db as db:
                db.execute(
                    'CREATE TABLE IF NOT EXISTS ppe_rechecks(seq INTEGER PRIMARY KEY '
                    'AUTOINCREMENT, now INTEGER, mission TEXT, observation TEXT, '
                    'captured_ns INTEGER, result TEXT)')
                db.execute('INSERT INTO ppe_rechecks(now,mission,observation,captured_ns,'
                           'result) VALUES (?,?,?,?,?)', (now, *row.values()))
            self._recheck = row
            self.log('info', f'helmet recheck after the receipt result={result} '
                             f'observation_id={ob.observation_id} mission_id={m.mid}')
        except sqlite3.Error as error:
            self.log('error', f'storage_failure recording the helmet recheck: {error}')

    def _load_dock(self):
        db = self.controller.db
        if db.execute("SELECT 1 FROM sqlite_master WHERE name='dock_evidence'").fetchone():
            row = db.execute('SELECT arrival,contact,charging FROM dock_evidence '
                             'ORDER BY seq DESC LIMIT 1').fetchone()
            if row:
                self._dock_last = dict(zip(('arrival', 'contact', 'charging'), row))

    def _record_dock(self, now, mono):
        """
        Record the dock judgement when it changes, with what it rests on.

        At most one row per DOCK_RECORD_NS; a change within it is recorded afterwards if
        it still holds. Own table dock_evidence ([C proposal], not agreed with A or D).
        """
        found, basis = self.dock(mono)
        if found == self._dock_last or (
                self._dock_mono is not None and 0 <= mono - self._dock_mono < DOCK_RECORD_NS):
            return
        try:
            m = self.controller.state
            basis = basis | {
                'mission_id': m.mid if m else '', 'goal': m.goal if m else '',
                # C's own goal ended in success: kept apart, it is no arrival by itself.
                'goal_succeeded': bool(m) and m.result == 'success'}
            db = self.controller.db
            db.execute('CREATE TABLE IF NOT EXISTS dock_evidence(seq INTEGER PRIMARY KEY '
                       'AUTOINCREMENT, now INTEGER, arrival TEXT, contact TEXT, '
                       'charging TEXT, data TEXT)')
            db.execute('INSERT INTO dock_evidence(now,arrival,contact,charging,data) '
                       'VALUES (?,?,?,?,?)', (now, found['arrival'], found['contact'],
                                              found['charging'], json.dumps(basis)))
            self._dock_last, self._dock_mono = found, mono
            self.log('info', 'dock evidence ' + ' '.join(f'{k}={v}' for k, v in found.items()))
        except sqlite3.Error as error:
            self._warn_every(('dock',), mono, f'storage_failure recording dock: {error}')

    def tick(self, now, mono):
        if now > 0:
            self._step(now, mono)
            self.onboard_return(now, mono)
            self._p0_idle(now, mono)
            self._record_dock(now, mono)

    def onboard_return(self, now, mono):
        """
        Send a robot that waits away from base back on a lost internet or CCTV link.

        Real and P0 runs decide here without the server or a model.
        It is the operator's return_unreceived with every check of that path (A
        ready under the mission's session, fresh stop evidence, then the base claim), and
        stricter before it: only from operator_wait away from base, never out of a
        recovery lock or an emergency stop wait, only with A's emergency stop reported
        off since before the last goal (a stop or a silence of A in between leaves the
        robot to the operator), and only with a valid pose and no safety stop reason. A
        mission halted for a lost link goes back even if the link returned meanwhile. A
        return under way is never repeated (point base). Nothing is released by this
        path. Rules and names are C provisional (C 임의, 다른 파트 미합의).
        Return (success, message), or None when there was nothing to try.
        """
        try:
            lost = self.onboard(mono)[2]
            m = self.controller.current()
            if (not m or m.phase != 'operator_wait' or m.recovering or m.point == 'base'
                    or m.reason == 'estop'
                    or not (lost or m.reason in dispatch.ONBOARD_LOST)):
                return None
            tried = self._onboard_tried
            if tried and 0 <= mono - tried[0] < ONBOARD_RETRY_NS:
                return None
            estop, since = self.estop_state(mono)
            inputs = self.inputs(mono, ros_now=now)
            reasons = [] if estop == 'released' else ['estop_' + estop]
            if estop == 'released' and since > (m.claim_ns or m.ended_ns or m.since_ns):
                reasons.append('estop_seen')
            if inputs.robot_xy is None or inputs.sensors_ok is not True:
                reasons.append('robot_position' if inputs.robot_xy is None else 'sensors')
            if reasons:
                self._note(f'onboard return waiting reasons={",".join(reasons)}')
                return False, 'refused: ' + ','.join(reasons)
            number = tried[1] + 1 if tried else 1
            self._onboard_tried = (mono, number)
            self.log('warn', f'onboard return: {lost or m.reason}, mission_id={m.mid}')
            return self.return_unreceived(
                now, mono, request_id=f'onboard-{self.run_id}-{number}',
                operator=ONBOARD_OPERATOR)
        except sqlite3.Error as error:
            self._warn_every(('onboard',), mono, f'storage_failure in onboard return: {error}')
            return False, f'refused: storage_failure {error}'

    def _p0_idle(self, now, mono):
        """
        P0-6: with no open mission, go back to base once per loss of internet or CCTV.

        Only with p0_idle_return. Needs A's emergency stop reported released, a valid
        pose away from p0_base_xy, sensors ok, C's own evidence that the robot stands
        (robot_moving False; unknown waits) and A ready. Nothing is queued: the mission
        is opened only when all hold and its goal is claimed at once. The rest of the
        rules are in Controller.open_idle_return. C provisional (C 임의, 다른 파트 미합의).
        """
        if self.p0_idle_return is not True:
            return
        try:
            lost = self.onboard(mono)[2]
            if not lost:
                self._p0_returned = False
                return
            m = self.controller.current()
            if self._p0_returned or (m and m.phase not in CLOSED):
                return
            inputs = self.inputs(mono, ros_now=now)
            estop = self.estop_state(mono)[0]
            reasons = [] if estop == 'released' else ['estop_' + estop]
            if self.p0_base_xy is None:
                reasons.append('base_unset')
            elif inputs.robot_xy is None:
                reasons.append('robot_position')
            elif at_base(inputs.robot_xy, self.p0_base_xy):
                return
            if inputs.sensors_ok is not True:
                reasons.append('sensors')
            if not self.robot_moving or self.robot_moving(mono) is not False:
                reasons.append('stop_evidence')
            if not reasons:
                mid = 'onboard-idle-' + uuid.uuid4().hex
                reasons = self.controller.open_idle_return(
                    mid, inputs, now=now, lost=lost, estop_ns=self._p0_estop_ns)
            if reasons:
                self._note(f'idle return waiting reasons={",".join(reasons)}')
                return
            self._p0_returned = True
            self.log('warn', f'idle return to base: {lost}, mission_id={mid}')
            self._claim(now, mono)
            self._report()
        except sqlite3.Error as error:
            self._warn_every(('p0_idle',), mono, f'storage_failure in idle return: {error}')

    def on_status(self, text, now, mono):
        if now <= 0:
            return
        parsed = parse_status(text)
        if parsed is None:
            self.log('warn', 'status ignored: malformed')
            return
        event, session, goal, stamp = parsed
        if stamp > now + DEFAULT_MAX_FUTURE_NS:
            self.log('warn', f'status ignored: future stamp event={event}')
            return
        if event == 'heartbeat':
            last = self.heartbeat_ns
            if now - stamp > self.config.heartbeat_freshness_ns or (
                    last is not None and stamp <= last):
                return
            if session != self.session:
                self.log('info', f'{"A" if self.robot_inputs else "mock A"} '
                                 f'session={session}')
            self.session, self.heartbeat_ns, self.heartbeat_mono = session, stamp, mono
            self._step(now, mono)
            return
        try:
            m = self.controller.state
        except sqlite3.Error:
            m = self.controller._known
        # Events of the open mission's goals keep that mission's session after A
        # restarts: they report the goal C sent (its result, its stop), and the
        # Controller still refuses any session but the mission's own.
        own = m is not None and m.phase not in CLOSED and session == m.session
        if session != self.session and not own:
            if event == 'stopped' and not (m and m.phase not in CLOSED and m.owns(goal)):
                return  # C's odometry stop of a goal no open mission needs: nothing to do
            self._warn_every(('session', event, session, goal), mono,
                             f'status ignored: wrong session event={event} goal={goal}')
            return
        try:
            m = self.controller.state
            raw = stamp
            stamp = self._skewed(m, event, goal, stamp, self._raw_result, now)
            if stamp is None:
                self._note(f'status ignored: stale event={event} goal={goal}')
                return
            self._send(self.controller.handle(
                event, goal, session, now=now, stamp=stamp, inputs=self.inputs(mono, ros_now=now)))
            m = self.controller.state
            if m and event in RESULTS | {'rejected'} and goal == m.goal and m.result == event:
                self._raw_result.setdefault(goal, raw)
        except sqlite3.Error as error:
            self.log('error', f'storage_failure during {event}: {error}')
        self._step(now, mono)

    def _warn_every(self, key, mono, text):
        """Log a repeated warning the first time, then at most every WARN_EVERY_NS."""
        last, count = self._warned.get(key, (None, 0))
        if last is not None and 0 <= mono - last < WARN_EVERY_NS:
            self._warned[key] = (last, count + 1)
            return
        if len(self._warned) > 64:
            self._warned.clear()
        self._warned[key] = (mono, 0)
        self.log('warn', text + (f' (repeated {count} more times)' if count else ''))

    @staticmethod
    def _skewed(m, event, goal, stamp, raw_result, now):
        """
        Return the stamp the Controller should see, or None for a stale status.

        Mock A and this node read the same ROS clock but not at the same instant. For
        the current goal a stamp up to DEFAULT_MAX_FUTURE_NS outside [claim_ns, now] is
        moved to the nearest end. Anything further out is stale or replayed. A stopped
        stamp is only capped at now and never raised. While a result is recorded it
        must also be newer than the raw stamp A put on that result, because clamping
        made the recorded result time earlier. An unknown raw stamp (after a restart)
        fails closed.
        """
        if not m:
            return None
        if event == 'stopped':
            if m.result and not stamp > raw_result.get(m.goal, 2 ** 63):
                return None
            return min(stamp, now)
        if goal != m.goal or not m.claim_ns or stamp < m.claim_ns - DEFAULT_MAX_FUTURE_NS:
            return None
        return min(max(stamp, m.claim_ns), now)

    def _select(self, now):
        """Return (target, '') for the single dispatchable person, or (None, reason)."""
        f = self.frame
        valid = {}
        for ob in f.observations:
            target = (f.camera_id, f.session_id, ob.track_id)
            found = candidate(f, target, now)
            if found is not None:
                valid[target] = found
        confirmed = [t for t, ob in valid.items() if dispatch.helmet_confirmed(ob)]
        # Approve only when exactly one confirmed target.
        # C provisional, not agreed with B (C-B1 #4).
        if len(confirmed) == 1:
            return confirmed[0], ''
        if len(confirmed) > 1:
            return None, 'ambiguous_target'
        return None, 'confirmed_state' if valid else 'no_valid_candidate'

    def candidate_id(self, now):
        """'camera/session/track' of the single dispatchable person now, or ''."""
        if self.frame is None or now <= 0:
            return ''
        target = self._select(now)[0]
        return '/'.join(str(part) for part in target) if target else ''

    def _approve(self, now, mono):
        """Return (True, mission_id) or (False, reason)."""
        if now <= 0:
            return False, 'clock_unset'
        try:
            m = self.controller.state
            if m and m.phase not in CLOSED:
                return False, 'active_mission'
            if self.session is None:
                return False, 'no_heartbeat'
            if self.estop_state(mono)[0] == 'active':
                return False, 'estop_active'   # C provisional name (C-A9 #8)
            if self.frame is None:
                return False, 'no_frame'
            target, reason = self._select(now)
            if target is None:
                return False, reason
            # C provisional format, D reads it from the DB, not agreed (C-D1).
            mid = 'demo-' + uuid.uuid4().hex
            if self.controller.approve(mid, target, self.frame, session=self.session,
                                       now=now, inputs=self.inputs(mono, ros_now=now)):
                self._held = None
                return True, mid
            row = self.controller.db.execute(
                "SELECT data FROM dispatch_log WHERE kind='hold' "
                "AND json_extract(data,'$.mid')=? ORDER BY seq DESC LIMIT 1", (mid,)).fetchone()
            if row:
                return False, ','.join(json.loads(row[0])['reasons'])
            return False, self._used(target, now) or 'refused'
        except sqlite3.Error as error:
            return False, f'storage_failure: {error}'

    def _used(self, target, now):
        """Name why a refused approval had no hold reason, if it is a reused observation."""
        ob = candidate(self.frame, target, now)
        if ob is None:
            return ''
        key = json.dumps([self.frame.camera_id, self.frame.session_id, ob.observation_id])
        used = self.controller.db.execute('SELECT 1 FROM approvals WHERE obs=?',
                                          (key,)).fetchone()
        return 'observation_already_used' if used else ''

    def _demo_approve(self, now, mono):
        if self.frame is None or self.frame.camera_id != DEMO_CAMERA_ID:
            self._note('demo approval waiting: no frame from the fake B camera')
            return
        ok, detail = self._approve(now, mono)
        if ok:
            self.demo_pending = False
            self.log('info', f'demo approval (fake B, simulation only) mission_id={detail}')
        else:
            self._note(f'demo approval waiting: {detail}')

    def approve(self, now, mono, *, request_id=None, operator=None):
        """Operator approval. Return (success, message)."""
        self._who('approve', request_id, operator)
        if now > 0:
            self._send(self.controller.watch(self.inputs(mono, ros_now=now), now=now))
        ok, detail = self._approve(now, mono)
        if ok:
            self.demo_pending = False
            self._report()
            self._claim(now, mono)
        else:
            self.log('warn', f'approve refused reasons={detail}')
        held = self._report()
        if not ok and not held and now > 0:
            self.log('warn', f'approve refused causes={",".join(self._describe(now)[0])}')
            self._record_inputs(now, 'approve', detail.split(','), request_id)
        return ok, detail

    def recover(self, now, mono, *, request_id=None, operator=None):
        """
        Operator release of the recovery lock. Return (success, message).

        It follows the Controller's recover rule and only closes the mission as
        cancelled: nothing is sent and the interrupted trip never resumes. Refused
        unless the mission is locked, its goal has a final result, the stop evidence is
        fresh, and A is reachable again. A new trip needs a new approval.
        """
        self._who('recover', request_id, operator)
        if now <= 0:
            return False, 'refused: clock_unset'
        try:
            inputs = self.inputs(mono, ros_now=now)
            self._send(self.controller.watch(inputs, now=now))
            m = self.controller.state
            if not m or m.phase in CLOSED:
                return False, 'refused: no_open_mission'
            if not m.recovering:
                return False, f'refused: not_locked phase={m.phase}'
            reasons = []
            if m.live:
                reasons.append('result_pending')
            if not self.controller._stopped(m, now):
                reasons.append('stop_evidence')
            if not inputs.robot_ready:
                reasons.append('robot_not_ready')
            if not reasons:
                self._send(self.controller.handle(
                    'recover', m.goal, m.session, now=now, ready=True, inputs=inputs))
                m = self.controller.state
                if m and not m.recovering and m.phase == 'cancelled':
                    self.log('warn', f'recovery lock released by the operator '
                                     f'mission_id={m.mid}; a new trip needs a new approval')
                    self._report()
                    return True, f'recovered: mission {m.mid} closed as cancelled'
                reasons.append('refused_by_controller')
        except sqlite3.Error as error:
            return False, f'refused: storage_failure {error}'
        self.log('warn', f'recover refused reasons={",".join(reasons)}')
        self._report()
        return False, 'refused: ' + ','.join(reasons)

    def _who(self, kind, request_id, operator):
        """Log who asked, when the request came with an ID (the D TCP link)."""
        if request_id is not None:
            self.log('info', f'operator request kind={kind} request_id={request_id} '
                             f'operator={operator or CONSOLE_OPERATOR}')

    def last_event_seq(self):
        """Newest row of the Controller's events table, 0 when empty."""
        try:
            return self.controller.db.execute(
                'SELECT coalesce(max(seq), 0) FROM events').fetchone()[0]
        except sqlite3.Error:
            return 0

    def events_since(self, seq):
        """Return [(seq, event, mission_id, goal_id)] of rows after seq, oldest first."""
        try:
            rows = self.controller.db.execute(
                'SELECT seq,event,snapshot FROM events WHERE seq>? ORDER BY seq',
                (seq,)).fetchall()
        except sqlite3.Error:
            return []
        out = []
        for row_seq, event, snapshot in rows:
            data = json.loads(snapshot)
            data['target'] = tuple(data['target'])
            m = Mission(**data)
            out.append((row_seq, event, m.mid, m.goal))
        return out

    def shutdown_cancel(self):
        """
        Send a cancel for the open mission's live goal; return its ID, or None.

        For shutdown in mock, the counterpart of the real A link canceling its own
        goal handles. Nothing is recorded: the mission stays open and the restart
        rule (recovering, restart cancel) takes it from there.
        """
        try:
            m = self.controller.state
        except sqlite3.Error:
            m = self.controller._known
        if not m or m.phase in CLOSED or not m.live:
            return None
        self._send(Command('cancel', m.goal, m.session, m.point))
        return m.goal

    def audit(self, now, request_id, data):
        """
        Record a console request in its own table d_requests for the audit trail.

        Kept out of dispatch_log, whose rows the Controller reads for its decisions
        (last-row hold check, request_id reuse). Nothing reads d_requests to decide.
        C provisional, not agreed with D (C-D1.6).
        """
        try:
            with self.controller.db:
                self.controller.db.execute(mission_db.D_REQUESTS)
                self.controller.db.execute(
                    'INSERT INTO d_requests(now,request,data,wall_ms,run_id) '
                    'VALUES (?,?,?,?,?)',
                    (now, request_id, json.dumps(data), mission_db.wall_ms(), self.run_id))
        except sqlite3.Error as error:
            self.log('error', f'storage_failure recording console request {request_id}: '
                              f'{error}')

    # Answers to console requests (table d_replies), kept so that a request_id resent after
    # a restart of C, or after d_link.KEEP_REQUESTS later ones, never runs again. The user
    # asked for it on 12-20 (D's answer to C-D1.6 #5); the layout, and keeping every row,
    # are C provisional, not agreed with D. All four raise sqlite3.Error.
    def begin_request(self, now, request_id, key):
        """Commit that a request is about to run: a row without an answer."""
        self.controller.db.execute('INSERT INTO d_replies(request,now,key) VALUES (?,?,?)',
                                   (request_id, now, key))

    def store_reply(self, now, request_id, key, c_reply, watch):
        """Store the c_reply, and what its a_result waits for (or None)."""
        self.controller.db.execute(
            'INSERT OR REPLACE INTO d_replies(request,now,key,c_reply,watch) '
            'VALUES (?,?,?,?,?)',
            (request_id, now, key, json.dumps(c_reply), json.dumps(watch)))

    def store_a_result(self, request_id, a_result):
        self.controller.db.execute('UPDATE d_replies SET a_result=? WHERE request=?',
                                   (json.dumps(a_result), request_id))

    def stored_request(self, request_id):
        """Return {'key', 'c_reply', 'a_result', 'watch'} or None; c_reply None: unfinished."""
        row = self.controller.db.execute(
            'SELECT key,c_reply,a_result,watch FROM d_replies WHERE request=?',
            (request_id,)).fetchone()
        if row is None:
            return None
        return {'key': row[0], **{name: json.loads(text) if text else None for name, text
                                  in zip(('c_reply', 'a_result', 'watch'), row[1:])}}

    def _start(self, now, mono):
        """Start an operator request: return (inputs, mission) after a watch."""
        inputs = self.inputs(mono, ros_now=now)
        self._send(self.controller.watch(inputs, now=now))
        return inputs, self.controller.state

    def _refused(self, name, reasons):
        self.log('warn', f'{name} refused reasons={",".join(reasons)}')
        self._report()
        return False, 'refused: ' + ','.join(reasons)

    def receive(self, now, mono, *, request_id=None, operator=None):
        """
        Operator receipt in the receipt phase. Return (success, message).

        It feeds the Controller's receive event, which checks the stop evidence and that
        the target was seen again after the stop was confirmed, and stores what the
        receipt rests on. The return goal to base is then claimed as after any receipt;
        nothing else moves.
        """
        self._who('receive', request_id, operator)
        if now <= 0:
            return False, 'refused: clock_unset'
        try:
            inputs, m = self._start(now, mono)
            # Before every branch: no receipt is recorded unless the interlock agrees.
            if self.p0_receipt_ok is not None and self.p0_receipt_ok(now, mono) is not True:
                return self._refused('receive', ['p0_receipt_interlock'])
            if not m or m.phase in CLOSED:
                return self._refused('receive', ['no_open_mission'])
            if m.phase != 'receipt' or m.recovering:
                why = [m.reason] if m.reason and (
                    m.recovering or m.phase == 'operator_wait') else []
                return self._refused('receive', [f'not_receipt phase={m.phase} '
                                                 f'recovering={str(m.recovering).lower()}', *why])
            reasons = []
            if not self.controller._stopped(m, now):
                reasons.append('stop_evidence')
            if not inputs.robot_ready:
                reasons.append('robot_not_ready')
            if self.frame is None:
                reasons.append('no_frame')
            if reasons:
                return self._refused('receive', reasons)
            if self.p0_target:
                track = self.p0_target(now, mono, m.since_ns)
                if track is None:
                    return self._refused('receive', ['p0_post_stop_observation'])
            self.controller.receive_refusal = []
            self._send(self.controller.handle(
                'receive', m.goal, m.session, now=now, ready=True, frame=self.frame,
                inputs=inputs))
            m = self.controller.state
            if not (m and m.received):
                return self._refused('receive', self.controller.receive_refusal
                                     or ['refused_by_controller'])
            if self.p0_target:
                self.p0_bound = (m.mid, track)
            self.log('info', f'receipt recorded by the operator mission_id={m.mid}; '
                             'return goal to base next')
            self._report()
            self._claim(now, mono)
            self._report()
            return True, f'received: mission {m.mid}, return to base next'
        except sqlite3.Error as error:
            return False, f'refused: storage_failure {error}'

    def confirm_load(self, request_id, operator, mission_id, now, mono):
        """
        Operator says the helmet is on the robot at the locker. Return (success, message).

        The Controller decides (the mission named, waiting there, standing still, in
        time) and then opens the handover goal, which is claimed here at once with its
        own checks. Only reachable with locker_enabled. The request and its reason names
        are C proposals, not agreed with A or D (C 제안, 다른 파트 미합의).
        """
        self._who('confirm_load', request_id, operator)
        if not self.config.locker_enabled:
            return self._refused('confirm_load', ['locker_disabled'])
        if now <= 0:
            return False, 'refused: clock_unset'
        try:
            inputs, _ = self._start(now, mono)
            if self.estop_state(mono)[0] == 'active':
                return self._refused('confirm_load', ['estop_active'])
            ok, reason = self.controller.confirm_load(
                request_id, operator, mission_id, inputs, now=now)
            if not ok:
                # The watch above may have ended the wait: send the robot back now.
                self._claim(now, mono)
                return self._refused('confirm_load', [reason])
            self.log('info', f'load confirmed by the operator mission_id={mission_id}')
            self._report()
            self._claim(now, mono)
            self._report()
            return True, f'loaded: mission {mission_id}, handover goal next'
        except sqlite3.Error as error:
            return False, f'refused: storage_failure {error}'

    def reconfirm_target(self, request_id, operator, mission_id, track_id, now, mono):
        """
        Operator names the worker again at the handover point. Return (success, message).

        On the way over the locker the robot loses sight of the worker, and B may give a
        new track ID. C never picks one itself: the operator names it, and the Controller
        takes it only on its own conditions and records the old and the new target. Moves
        nothing and records no receipt; receive stays a request of its own. Only with
        locker_enabled. Name and rules are C provisional (C 임의, 다른 파트 미합의).
        """
        self._who('reconfirm_target', request_id, operator)
        if not self.config.locker_enabled:
            return self._refused('reconfirm_target', ['locker_disabled'])
        if now <= 0:
            return False, 'refused: clock_unset'
        try:
            inputs, _ = self._start(now, mono)
            if self.estop_state(mono)[0] == 'active':
                return self._refused('reconfirm_target', ['estop_active'])
            if self.frame is None:
                return self._refused('reconfirm_target', ['no_frame'])
            ok, reason = self.controller.reconfirm_target(
                request_id, operator, mission_id, track_id, self.frame, inputs, now=now)
            if not ok:
                return self._refused('reconfirm_target', [reason])
            self.log('warn', f'target named again by the operator mission_id={mission_id} '
                             f'track_id={track_id}; the receipt is still open')
            self._report()
            return True, f'reconfirmed: mission {mission_id}, track {track_id}, not received yet'
        except sqlite3.Error as error:
            return False, f'refused: storage_failure {error}'

    def return_unreceived(self, now, mono, *, request_id=None, operator=None):
        """Operator approval in operator_wait to go back without receipt."""
        self._who('return_unreceived', request_id, operator)
        if now <= 0:
            return False, 'refused: clock_unset'
        try:
            inputs, m = self._start(now, mono)
            if self.estop_state(mono)[0] == 'active':
                return self._refused('return_unreceived', ['estop_active'])
            reasons = self.controller.return_unreceived(
                request_id or uuid.uuid4().hex, operator or CONSOLE_OPERATOR, inputs,
                now=now)
            if reasons:
                return self._refused('return_unreceived', reasons)
            m = self.controller.state
            self.log('info', f'return without receipt approved by the operator '
                             f'mission_id={m.mid}')
            self._report()
            self._claim(now, mono)
            self._report()
            return True, f'returning: mission {m.mid} goes back without receipt'
        except sqlite3.Error as error:
            return False, f'refused: storage_failure {error}'

    def resume(self, now, mono, *, request_id=None, operator=None):
        """
        Operator resume in operator_wait: a new handover or locker goal.

        A return waiting after an emergency stop (point base) is resumed instead with
        _resume_return, which needs no B frame (C-A9 #8).
        """
        self._who('resume', request_id, operator)
        if now <= 0:
            return False, 'refused: clock_unset'
        try:
            inputs, m = self._start(now, mono)
            if m and m.phase == 'operator_wait' and m.point == 'base' and not m.recovering:
                return self._resume_return(now, mono, inputs, request_id, operator)
            if self.estop_state(mono)[0] == 'active':
                # A would not cancel a goal sent now; it would drive off on the release.
                return self._refused('resume', ['estop_active'])
            if self.frame is None:
                return self._refused('resume', ['no_frame'])
            reasons = self.controller.resume(
                request_id or uuid.uuid4().hex, operator or CONSOLE_OPERATOR, self.frame,
                inputs, now=now)
            if reasons:
                return self._refused('resume', reasons)
            m = self.controller.state
            self.log('info', f'resume approved by the operator mission_id={m.mid}')
            self._report()
            self._claim(now, mono)
            self._report()
            return True, f'resumed: mission {m.mid}, new {m.point} goal next'
        except sqlite3.Error as error:
            return False, f'refused: storage_failure {error}'

    def _resume_return(self, now, mono, inputs, request_id, operator):
        """C-A9 #8: one operator resume sends the return goal again; no B frame needed."""
        estop, since = self.estop_state(mono)
        reasons, command = self.controller.resume_return(
            request_id or uuid.uuid4().hex, operator or CONSOLE_OPERATOR, inputs, now=now,
            estop=estop, estop_since_ns=since)
        if reasons:
            return self._refused('resume', reasons)
        self._send(command)
        m = self.controller.state
        self.log('info', f'return resumed by the operator after the emergency stop '
                         f'mission_id={m.mid} goal={m.goal}')
        self._report()
        return True, f'resumed: mission {m.mid}, return goal {m.goal} sent'

    def close_on_site(self, confirmed, now, mono, *, request_id=None, operator=None):
        """
        Operator close of a locked mission after an on-site check. Return (success, message).

        confirmed is the operator's statement that the robot stands still on site; it
        replaces A's stop evidence, so the Controller records the request as an operator
        action (dispatch_log close_on_site, basis closed_on_site). It keeps every other
        Controller condition (locked, cancel sent, result lost or timed out). If the goal
        had no final result, one more cancel is sent (towards a stop, in case the
        operator was wrong); no move is ever sent and nothing restarts.
        Refused as robot_moving while C's own fresh odometry says the robot moves; with
        no fresh odometry the operator's statement decides.
        """
        self._who('close_on_site', request_id, operator)
        if now <= 0:
            return False, 'refused: clock_unset'
        try:
            inputs, m = self._start(now, mono)
            live = m if m and m.phase not in CLOSED and m.live else None
            reasons = self.controller.close_on_site(
                request_id or uuid.uuid4().hex, operator or CONSOLE_OPERATOR,
                CLOSE_EVIDENCE if confirmed is True else CLOSE_NOT_CONFIRMED,
                stop_confirmed=confirmed is True, now=now, inputs=inputs,
                robot_moving=self.robot_moving(mono) if self.robot_moving else None)
            if reasons:
                return self._refused('close_on_site', reasons)
            m = self.controller.state
            if live is not None:
                self._send(Command('cancel', live.goal, live.session, live.point,
                                   goal_seq=live.goal_seq))
            if self.on_close is not None:
                self.on_close(m.mid)
            self.log('warn', f'mission closed on site by the operator mission_id={m.mid}: '
                             'stop taken from the operator, not from A; '
                             f'{"cancel sent again, " if live else ""}no move sent')
            self._report()
            # Answer text: C provisional, not agreed with D (C-D1).
            return True, (f'closed on site: mission {m.mid} closed as cancelled on the '
                          "operator's stop confirmation, not A's; "
                          f'{"cancel sent again, " if live else ""}no move sent')
        except sqlite3.Error as error:
            return False, f'refused: storage_failure {error}'

    def mission_state(self, now, mono):
        """
        C's mission state for the operator console, as a JSON-ready dict.

        Field names and meanings are C provisional, not agreed with D (C-D1). phase is
        the Controller phase; 'idle' when no mission was ever opened.
        """
        data = {'stamp_ns': now}
        try:
            m, auto = self.controller.state, self.controller.auto
        except sqlite3.Error as error:
            return data | {'storage_failure': str(error)}
        inputs = self.inputs(mono, ros_now=now)
        # C-D extension. Never conflate an auto-only hold with a manual veto.
        reasons = (inputs.onboard_return, inputs.onboard_block, inputs.onboard_hold)
        data.update(onboard_return=inputs.onboard_return, onboard_block=inputs.onboard_block,
                    onboard_hold=inputs.onboard_hold,
                    onboard_reasons=list(dict.fromkeys(r for r in reasons if r)))
        # dock_*: [C proposal], not agreed with A or D; judged now, never from a cache.
        data |= {f'dock_{k}': v for k, v in self.dock(mono)[0].items()}
        data |= {'storage_alarm': (self.controller.alarm or {}).get('reason', ''),
                 'a_ready': bool(inputs.robot_ready), 'a_session': self.session or '',
                 'auto_on': auto['on'], 'auto_off_reasons': auto.get('reasons', []),
                 # [C proposal], not agreed with D: why auto mode, while on, waits.
                 'auto_hold_reasons': self._auto_wait if auto['on'] else [],
                 # [C proposal], not agreed with A or D (C-A9 #8): active, released, unknown.
                 'estop': self.estop_state(mono)[0],
                 'mission_id': '', 'phase': 'idle'}
        if self.config.locker_enabled:
            # Absent while the feature is off, so that state stays as it was.
            # [C proposal], not agreed with D.
            data |= {'locker_enabled': True, 'loaded': False, 'load_started_ns': 0,
                     'load_timeout_ns': self.config.load_timeout_ns}
        if m is None:
            return data
        recheck = self._recheck if (self._recheck or {}).get('mission') == m.mid else {}
        # ppe_recheck*, a_session_changed: [C proposal], not agreed with D. ppe_recheck is
        # '' before the receipt and 'unknown' until a later observation says otherwise.
        data |= {'ppe_recheck': recheck.get('result', ppe_recheck.UNKNOWN if m.received
                                            else ''),
                 'ppe_recheck_ns': recheck.get('captured_ns', 0),
                 'ppe_recheck_observation_id': recheck.get('observation', ''),
                 'a_session_changed': (m.phase not in CLOSED and self.session is not None
                                       and self.session != m.session)}
        closed = m.basis.get('closed_on_site')
        # [C proposal]; D asked for it on 12-20, name not agreed. Whether C's own odometry
        # judgement saw the robot still when the operator closed on site; False: C could
        # not tell (no fresh /odom, or mock). None: not closed on site.
        data['close_stop_checked'] = closed.get('robot_moving') is False if closed else None
        if self.config.locker_enabled:
            data |= {'loaded': m.loaded, 'load_started_ns': m.load_started_ns}
        return data | {
            'mission_id': m.mid, 'phase': m.phase, 'open': m.phase not in CLOSED,
            'point': m.point, 'recovering': m.recovering, 'reason': m.reason,
            'goal': m.goal, 'goal_seq': m.goal_seq, 'mode': m.mode,
            'delivery': m.delivery, 'target': list(m.target),
            'observation_id': m.basis.get('observation_id', ''),
            'a_result': m.result, 'a_result_ns': m.result_ns, 'stop_ns': m.stop_ns,
            'cancel_sent': m.cancel_sent, 'received': m.received,
            'unreceived': m.unreceived, 'closed_on_site': 'closed_on_site' in m.basis}

    def cancel(self, now, mono, *, request_id=None, operator=None):
        """
        Operator cancel of the open mission. Return (success, message).

        Success means the request was taken, never that A received it or stopped.
        """
        if now <= 0:
            return False, 'clock_unset'
        try:
            m = self.controller.state
        except sqlite3.Error:
            m = self.controller._known
        if not m or m.phase in CLOSED:
            return False, 'no_open_mission'
        self._who('cancel', request_id, operator)
        result = self.controller.cancel(m.mid, now=now,
                                        request_id=request_id or uuid.uuid4().hex)
        self.demo_pending = False
        self._send(result.command)
        self._resend_cancel(now, mono)
        self._report()
        return result.status in ('requested', 'recorded', 'repeated'), result.status
