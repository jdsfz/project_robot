"""
Translate between MissionBridge commands and part A's Nav2 interface. No ROS imports.

MissionBridge sends command dicts (kind move/cancel, goal, session, point, ...) and
reads A status JSON events (heartbeat, accepted, success, aborted, canceled, rejected,
stopped). The real A (Gazebo or the Raspbot) instead takes the Nav2 action
/navigate_to_pose and reports /robot/status (RobotStatus) and /odom. ALink keeps the
state between the two: it turns a command into requests for the ROS wrapper to run
(send a goal, cancel a goal, cancel every goal) and turns what A answered into events.

Rules (see the C-A survey of 2026-12-18):
- A goal is a pose in the map frame built from a fixed table of named points. An
  unknown point, a stale A session or a missing action server is answered with
  rejected and nothing is sent.
- Every event is stamped with C's own ROS time at reception. RobotStatus carries A's
  wall clock, so its stamp is never compared with C's clock; freshness is judged by
  the monotonic time at which C received it.
- Results come from the action result of the goal handle C sent, never from
  RobotStatus.nav_state: CANCELED there already shows while Nav2 is still canceling.
- stopped is reported only after the goal reached a final state and /odom has stayed
  below the stop thresholds for stop_hold_ns since then. Without fresh odometry
  nothing is reported and the bridge's stop timeout decides. This is C's provisional
  reading of A's odometry (collaboration request C-A1 #4), not a stop report of A.
- A cancel is sent again every time the bridge asks (Nav2 cancels are idempotent).
- A goal request that A does not answer within send_timeout_ns is ended as rejected;
  if A accepts it later, it is canceled at once.
- Events of a goal carry the A session the goal was sent under. After A restarted
  (new session) the bridge passes them only for the open mission's own goal, as
  evidence under its recovery lock, so a goal of the old session never succeeds.

Provisional items. C chose the following on its own to test the link. They are NOT
agreed with A (or B, D) and must be replaced when the named collaboration request is
answered (docs/parts/C_임무_운영_통합/협업요청.md):
- Stop judgement: stopped is C's reading of /odom, not a stop report of A. Its
  thresholds stop_speed_mps 0.02 m/s, stop_turn_radps 0.05 rad/s, stop_hold 0.5 s and
  the odometry freshness 0.5 s are C's test values (C-A1 #4).
- Points: point_handover and point_base come from C's configuration file and are
  provisional until A confirms them (C-A2 for Gazebo, C-A4 #5 for the robot). The node
  adds point_locker (A's simulation value) only with sim_locker_enabled, never for real.
- Readiness: reading RobotStatus.battery_percent / 100 as the dispatch battery (NaN
  means unknown, which refuses dispatch) and reading charging are C's interpretation
  (C-A6, C-A4 #3). sensors_ok = pose_valid and stop_reason == STOP_NONE is C's
  interpretation too (C-A1 #8, C-A4 #2).
- Timing: status_timeout 2.0 s (C-A1 #6); the goal answer deadline send_timeout_ns,
  which the node takes from sim_response_timeout_ns (C-A1 #4); re-cancel of a late
  goal every RECANCEL_NS 1 s (C-A1 #12); a clock jump back of more than 1 s treated
  as a reset (C-A1 #13); stopped repeated every 0.5 s at most (C internal).
- Results: only GoalStatus 4/5/6 are final; any other status is read as aborted and
  error_code is not read (C-A1 #5). A refused cancel (CancelGoal 1 or 2) of a live
  goal is logged as an error and nothing else is done (C-A1 #11).
- A restart: a changed RobotStatus.session cancels C's own live goals (C-A1 #7);
  cancel_all_on_unknown_goal stays false until A agrees (C-A1 #9).
- Watchdog link (12-21, A reply fdbfb6ff C-A3.3 · C-A8 #3 · C-A9 #4): the heartbeat
  /mission/heartbeat std_msgs/String "<session> <seq>" at 5 Hz is A's implemented
  format (mission_watchdog), not a team-agreed message. /nav/stalled true blocks
  readiness and goal sends; so does a fresh stop reason 2 (checked in command before a
  goal is sent). E-stop is read from RobotStatus.stop_reason == 2 or the
  direct /safety/stop_reason == 2; the direct value counts as fresh for
  STOP_REASON_FRESH_NS 0.5 s (C provisional, not agreed with A). Each actual report
  is passed on with its state; silence passes nothing, so the bridge sees it as unknown.
Follows A's current implementation (A proposal v0.1), not yet agreed (OPEN-07): the
action /navigate_to_pose (nav2_msgs/action/NavigateToPose) with goals in the map
frame, /odom, RobotStatus on /robot/status at 5 Hz and its field meanings
(RobotStatus.msg A v0.1; docs/interfaces/ros_interfaces.md 4장 is still unagreed).
ROS standard: GoalStatus 4/5/6 and CancelGoal 0-3 codes (action_msgs).

Every time argument is int nanoseconds: now on C's ROS clock, mono on the monotonic
clock. All methods must be called from one thread.
"""

from dataclasses import dataclass
import json
import math

NS_PER_SEC = 1_000_000_000

# action_msgs/msg/GoalStatus (ROS standard)
STATUS_SUCCEEDED = 4
STATUS_CANCELED = 5
STATUS_ABORTED = 6
RESULT_EVENTS = {STATUS_SUCCEEDED: 'success', STATUS_CANCELED: 'canceled',
                 STATUS_ABORTED: 'aborted'}

# action_msgs/srv/CancelGoal response (ROS standard)
CANCEL_CODES = {0: 'accepted', 1: 'rejected', 2: 'unknown_goal_id', 3: 'goal_terminated'}

# project_robot_interfaces/msg/RobotStatus: follows A proposal v0.1, not yet agreed (OPEN-07)
STOP_NONE = 0
STOP_ESTOP = 2   # RobotStatus.STOP_ESTOP, also the value of /safety/stop_reason (A sm)
# /safety/stop_reason (20 Hz) is fresh this long. C provisional, not agreed with A (C-A9 #4).
STOP_REASON_FRESH_NS = NS_PER_SEC // 2
# Heartbeat period for A's mission_watchdog (A reply C-A3.3 #1: 5 Hz, timeout 1.0 s).
HEARTBEAT_PERIOD_SEC = 0.2

POINTS = ('handover', 'base')
MAX_ENDED = 64        # final goals kept for late answers and the goal map (C internal)
# Cancel again this often until a late goal reports a result.
# C provisional, not agreed with A (C-A1 #12).
RECANCEL_NS = NS_PER_SEC
ENVS = ('mock', 'gazebo', 'real')
MAX_ID_CHARS = 256

# Goal states
SENDING, ACTIVE = 'sending', 'active'


@dataclass(frozen=True)
class GoalPose:
    """A Nav2 goal pose: map frame, z = 0, orientation from yaw only."""

    frame_id: str
    x: float
    y: float
    yaw: float
    qz: float
    qw: float


@dataclass(frozen=True)
class Send:
    goal: str
    pose: GoalPose


@dataclass(frozen=True)
class Cancel:
    goal: str


@dataclass(frozen=True)
class CancelAll:
    """Cancel every goal of the action server (zero goal ID and zero stamp)."""

    reason: str


def _finite(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(value))


def coerce(default, value):
    """
    Return a parameter value in its default's number type where that is lossless.

    YAML gives 2 for 2.0 and ROS would refuse it as a different type. Anything that
    is not a plain number is returned unchanged and checked by its user.
    """
    if not _finite(value) or default is None or isinstance(default, bool):
        return value
    if isinstance(default, float):
        return float(value)
    if isinstance(default, int) and float(value).is_integer():
        return int(value)
    return value


def pose_of(point, frame_id):
    """Return a GoalPose for (x, y, yaw_rad), or None if it is not three finite numbers."""
    if point is None or isinstance(point, (str, bytes)):
        return None
    try:
        values = list(point)
    except TypeError:
        return None
    if len(values) != 3 or not all(_finite(v) for v in values):
        return None
    x, y, yaw = (float(v) for v in values)
    qz, qw = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
    norm = math.hypot(qz, qw)
    return GoalPose(frame_id, x, y, yaw, qz / norm, qw / norm)


def startup_problems(env, *, sim_defaults, points, map_frame, nav_action,
                     status_timeout_sec, stop_speed_mps, stop_hold_sec,
                     stop_turn_radps=0.05, sim_unset=(), use_sim_time=False,
                     demo_approve_once=False):
    """
    Return the reasons the node must not start, or [] if it may.

    sim_defaults lists the names of SIM_ONLY settings still at their mock value,
    sim_unset those that must be set explicitly outside mock but were not.
    In mock nothing else is checked: the mock run never reaches A.
    """
    if env not in ENVS:
        return [f'env must be one of {",".join(ENVS)}, got {env!r}']
    if env == 'mock':
        return []
    out = [f'sim_{name} is still the SIM_ONLY mock value' for name in sim_defaults]
    out += [f'sim_{name} must be set explicitly for env={env}' for name in sim_unset]
    if demo_approve_once is True:
        out.append(f'demo_approve_once is mock only, refused for env={env}')
    if env == 'real' and use_sim_time is True:
        out.append('use_sim_time must be false for env=real')
    for name in POINTS:
        if pose_of(points.get(name), map_frame or 'map') is None:
            out.append(f'point_{name} must be [x, y, yaw_rad] in {map_frame or "map"}')
    for name, value in (('map_frame', map_frame), ('nav_action', nav_action)):
        if not isinstance(value, str) or not value.strip():
            out.append(f'{name} must not be empty')
    for name, value, low in (('status_timeout_sec', status_timeout_sec, False),
                             ('stop_speed_mps', stop_speed_mps, False),
                             ('stop_hold_sec', stop_hold_sec, True),
                             ('stop_turn_radps', stop_turn_radps, False)):
        if not _finite(value) or value < 0 or (not low and value == 0):
            out.append(f'{name} must be a {"non-negative" if low else "positive"} number')
    return out


class Heartbeat:
    """
    Text of C's liveness signal for A's mission_watchdog: "<session> <seq>".

    Format from A's implementation (A reply C-A3.3 #1, mission_watchdog parse_beat):
    a session token without spaces and a decimal counter. A new session (a C restart)
    makes A cancel every goal at once (C-A3.3 #2). Not a team-agreed message.
    """

    def __init__(self, session):
        """Take the session token; raise ValueError if it is empty or has spaces."""
        if not isinstance(session, str) or not session or any(c.isspace() for c in session):
            raise ValueError('heartbeat session must be a non-empty token without spaces')
        self.session, self.seq = session, 0

    def beat(self):
        """Return the next signal text; the counter starts at 0."""
        text = f'{self.session} {self.seq}'
        self.seq += 1
        return text


class ALink:
    """Bookkeeping of the goals C sent to A and of A's latest status and odometry."""

    # Defaults below are C provisional values, not agreed with A:
    # status_timeout (C-A1 #6), stop thresholds and odom freshness (C-A1 #4),
    # send_timeout (C-A1 #4), cancel_all_on_unknown_goal (C-A1 #9).
    def __init__(self, points, *, map_frame='map', log=None,
                 status_timeout_ns=2 * NS_PER_SEC, stop_speed_mps=0.02,
                 stop_turn_radps=0.05, stop_hold_ns=NS_PER_SEC // 2,
                 odom_timeout_ns=NS_PER_SEC // 2, send_timeout_ns=2 * NS_PER_SEC,
                 cancel_all_on_unknown_goal=False):
        """Take points {name: [x, y, yaw_rad]} in map_frame; raise ValueError if invalid."""
        self.poses = {}
        for name, point in points.items():
            pose = pose_of(point, map_frame)
            if pose is None:
                raise ValueError(f'point {name} must be [x, y, yaw_rad]')
            self.poses[name] = pose
        self.log = log or (lambda level, text: None)
        self.status_timeout_ns = status_timeout_ns
        self.stop_speed, self.stop_turn = stop_speed_mps, stop_turn_radps
        self.stop_hold_ns, self.odom_timeout_ns = stop_hold_ns, odom_timeout_ns
        self.send_timeout_ns = send_timeout_ns
        # stopped is repeated to keep the evidence fresh, well within status_timeout_ns.
        self.stop_repeat_ns = min(NS_PER_SEC // 2, max(1, status_timeout_ns // 4))  # C internal
        self.stopped_mono = None
        self.cancel_all = cancel_all_on_unknown_goal
        # C goal -> {'state', 'session', 'uuid', 'cancel', 'sent', 'late', 'stopped'}
        self.goals = {}
        self.uuids = {}          # Nav2 goal UUID hex -> C goal
        self.ended, self.ended_mono = None, None   # last goal with a final state
        self.session = None
        self.status, self.status_mono = None, None
        self.heartbeat_ns = 0
        self.odom_mono, self.still_since = None, None
        # /nav/stalled (A #63, transient local): None until A said anything.
        self.stalled = None
        # /safety/stop_reason (A sm, 20 Hz) and its reception time.
        self.direct_reason, self.direct_mono = None, None
        self.estop = False   # last e-stop state from estop_report (for the change log)

    # ---------------------------------------------------------------- events
    @staticmethod
    def _event(event, session, goal, stamp):
        return json.dumps({'event': event, 'session': session, 'goal': goal,
                           'stamp_ns': stamp})

    def _end(self, goal, event, now, mono):
        """Record goal's final state and return its event."""
        info = self.goals[goal]
        info['state'] = event
        self.ended, self.ended_mono = goal, mono
        self._prune()
        return self._event(event, info['session'], goal, now)

    def _prune(self):
        """Keep only the newest MAX_ENDED final goals (dicts keep insertion order)."""
        ended = [g for g, info in self.goals.items()
                 if info['state'] not in (SENDING, ACTIVE) and not info['late']
                 and g != self.ended]
        for goal in ended[:max(0, len(ended) - MAX_ENDED)]:
            self.uuids.pop(self.goals.pop(goal)['uuid'], None)

    def _live(self):
        """Goals that may still move the robot: sent, running, or accepted too late."""
        return [g for g, info in self.goals.items()
                if info['state'] in (SENDING, ACTIVE) or info['late']]

    def goal_map(self):
        """C goal -> Nav2 goal UUID hex ('' while not accepted), for logs and records."""
        return {goal: info['uuid'] for goal, info in self.goals.items()}

    def goal_of(self, uuid_hex):
        """Return the C goal of a Nav2 goal UUID, or '' if C did not send it."""
        return self.uuids.get(uuid_hex, '')

    # -------------------------------------------------------------- commands
    def command(self, data, now, mono, *, server_ready):
        """Handle one MissionBridge command. Return (requests, events)."""
        kind, goal = data.get('kind'), data.get('goal')
        session = data.get('session')
        if (kind not in ('move', 'cancel') or not isinstance(goal, str) or not goal
                or len(goal) > MAX_ID_CHARS or not goal.isprintable()):
            self.log('warn', f'A link: malformed command ignored kind={kind!r}')
            return [], []
        if kind == 'cancel':
            return self._cancel(goal), []
        if goal in self.goals:
            return [], []  # Duplicate delivery, or a move for a goal already handled.
        self.goals[goal] = {'state': SENDING, 'session': session or self.session or '',
                            'uuid': '', 'cancel': False, 'sent': mono, 'late': False,
                            'stopped': False}
        pose = self.poses.get(data.get('point'))
        reason = ''
        if pose is None:
            reason = f'unknown point {data.get("point")!r}'
        elif not session or session != self.session:
            # Answered under A's session, like a real A that never had this goal.
            self.goals[goal]['session'] = self.session or session or ''
            reason = f'session {session!r} is not the current A session {self.session!r}'
        elif not server_ready:
            reason = 'navigation action server not available'
        elif self.stalled is True:
            reason = 'navigation stalled (/nav/stalled true)'
        elif self.estop_seen(mono):
            # Checked here, before sending, on the newest reports: a goal A accepts
            # after its e-stop came on would drive on after the release (C-A9 #3).
            reason = 'emergency stop active (stop_reason 2)'
        if reason:
            self.log('warn', f'A link: move not sent goal={goal} reason={reason}')
            if not self.goals[goal]['session']:
                del self.goals[goal]  # No session to answer under; the bridge times out.
                return [], []
            return [], [self._end(goal, 'rejected', now, mono)]
        self.log('info', f'A link: send goal={goal} point={data.get("point")} '
                         f'x={pose.x:.3f} y={pose.y:.3f} yaw={pose.yaw:.3f} '
                         f'frame={pose.frame_id}')
        return [Send(goal, pose)], []

    def _no_handle(self, goal, why):
        """Cancel a goal C holds no handle for: every goal if allowed, else report it."""
        if self.cancel_all:
            self.log('warn', f'A link: {why} goal={goal}, canceling all navigation goals')
            return [CancelAll(f'{why} {goal}')]
        self.log('error', f'A link: cannot cancel goal={goal}: {why}; no handle and '
                          'cancel_all_on_unknown_goal is false. Stop the robot on site.')
        return []

    def _cancel(self, goal):
        info = self.goals.get(goal)
        if info is None:
            return self._no_handle(goal, 'cancel for a goal without a handle')
        if info['state'] == SENDING:
            info['cancel'] = True  # Sent as soon as A answers the goal request.
            return []
        if info['state'] == ACTIVE or info['late']:
            # Every request is sent: an earlier one may have been lost in an outage.
            info['cancel'] = True
            return [Cancel(goal)]
        return []

    def close_mission(self, mid, mono):
        """
        Stop supervising the goals of a mission the operator closed on site.

        The bridge has already sent one more cancel for the live goal. An active goal is
        then marked closed so it no longer counts as live and the stop judgement of the
        next mission works; its later result is ignored. A request still unanswered is
        ended like a timed-out one, so a late acceptance is canceled. A goal accepted too
        late keeps its cancel retries until it reports a result.
        """
        closed = []
        for goal, info in self.goals.items():
            if not goal.startswith(mid + '/'):
                continue
            if info['state'] == ACTIVE:
                info['state'] = 'closed'
            elif info['state'] == SENDING:
                info['state'], info['sent'], info['cancel'] = 'rejected', None, True
            else:
                continue
            closed.append(goal)
        if closed:
            self.log('warn', f'A link: goals of mission {mid} closed on site by the operator, '
                             f'no longer supervised: {",".join(closed)}')
        self._prune()
        return closed

    # ------------------------------------------------------- action answers
    def send_failed(self, goal, now, mono, reason):
        """Report that the goal request could not be sent or answered. Return events."""
        info = self.goals.get(goal)
        if info is None or info['state'] != SENDING:
            return []
        self.log('warn', f'A link: goal request failed goal={goal} reason={reason}')
        return [self._end(goal, 'rejected', now, mono)]

    def goal_response(self, goal, accepted, uuid_hex, now, mono):
        """Take A's answer to the goal request. Return (requests, events)."""
        info = self.goals.get(goal)
        if info is None and accepted:
            # Pruned from the bookkeeping, or never sent by this run: nobody supervises it.
            info = self.goals[goal] = {'state': 'rejected', 'session': '', 'uuid': '',
                                       'cancel': True, 'sent': None, 'late': False,
                                       'stopped': True}
        if info is not None and info['state'] == 'rejected' and info['sent'] is None:
            # Answered after send_timeout_ns: the bridge already saw rejected.
            if not accepted:
                return [], []
            info['late'], info['uuid'], info['recancel'] = True, uuid_hex, mono
            self.uuids[uuid_hex] = goal
            self.log('warn', f'A link: late acceptance goal={goal} nav2_goal_id={uuid_hex}, '
                             'canceling it until it reports a result')
            return [Cancel(goal)], []
        if info is None or info['state'] != SENDING:
            return [], []
        if not accepted:
            self.log('warn', f'A link: goal rejected by Nav2 goal={goal}')
            return [], [self._end(goal, 'rejected', now, mono)]
        info['state'], info['uuid'] = ACTIVE, uuid_hex
        self.uuids[uuid_hex] = goal
        self.log('info', f'A link: goal map goal={goal} nav2_goal_id={uuid_hex} '
                         f'session={info["session"]}')
        requests = [Cancel(goal)] if info['cancel'] else []
        return requests, [self._event('accepted', info['session'], goal, now)]

    def result(self, goal, status, now, mono):
        """Take the action result of goal's handle. Return events."""
        info = self.goals.get(goal)
        if info is not None and info['late']:
            # No event: the bridge already ended it as rejected. The robot may have
            # moved, so the stop hold of the last ended goal restarts from here.
            info['late'] = False
            if self.ended_mono is not None:
                self.ended_mono = max(self.ended_mono, mono)
            self.log('info', f'A link: late goal ended goal={goal} status={status}')
            return []
        if info is None or info['state'] != ACTIVE:
            return []
        event = RESULT_EVENTS.get(status)
        if event is None:
            # Only 4, 5 and 6 are final; anything else is treated as a failure.
            self.log('warn', f'A link: unexpected goal status {status} goal={goal}')
            event = 'aborted'  # C provisional reading, not agreed with A (C-A1 #5)
        self.log('info', f'A link: result goal={goal} nav2_goal_id={info["uuid"]} '
                         f'status={status} event={event}')
        return [self._end(goal, event, now, mono)]

    def cancel_response(self, goal, return_code):
        """
        Log A's answer to a cancel request and return True if it was refused.

        The goal's result still decides the mission. A refused or unknown cancel of a
        live goal is logged as an error; the bridge sends the next cancel request.
        """
        name = CANCEL_CODES.get(return_code, f'code_{return_code}')
        info = self.goals.get(goal)
        live = info is not None and (info['state'] == ACTIVE or info['late'])
        refused = return_code not in (0, 3)
        if info is not None:
            info['cancel_answer'] = name
        # C provisional handling, not agreed with A (C-A1 #11): log only.
        level = 'error' if refused and live else 'warn' if refused else 'info'
        self.log(level, f'A link: cancel answer goal={goal} return_code={name}'
                        + (' (goal may still be running)' if refused and live else ''))
        return refused

    # -------------------------------------------------------- robot status
    def on_status(self, msg, now, mono):
        """
        Take one RobotStatus (any object with its fields). Return (requests, events).

        A changed session means A restarted. Goals of the old session keep their
        session, so their events are dropped by the bridge; a goal still running in
        Nav2 is canceled because nobody supervises it any more.
        """
        session = getattr(msg, 'session', '')
        if not isinstance(session, str) or not session or not session.isprintable() \
                or len(session) > MAX_ID_CHARS:
            self.log('warn', 'A link: robot status without a valid session ignored')
            return [], []
        requests = []
        if session != self.session:
            if self.session is not None:
                self.log('warn', f'A link: A session changed {self.session} -> {session}')
                for goal in self._live():
                    if self.goals[goal]['session'] != session:
                        requests += self._cancel(goal)  # C provisional (C-A1 #7)
            else:
                self.log('info', f'A link: A session={session}')
            self.session = session
        self.status, self.status_mono = msg, mono
        if now + NS_PER_SEC < self.heartbeat_ns:  # 1 s: C provisional (C-A1 #13)
            # The ROS clock went back (e.g. a Gazebo world reset). The bridge keeps
            # rejecting older heartbeats; only a restart of this node clears that.
            self.log('error', f'A link: ROS clock went back from {self.heartbeat_ns} to '
                              f'{now} ns; heartbeats restart from now. Restart the '
                              'mission node after a simulation reset.')
            self.heartbeat_ns = now - 1
        stamp = max(now, self.heartbeat_ns + 1)
        self.heartbeat_ns = stamp
        return requests, [self._event('heartbeat', session, '', stamp)]

    # ------------------------------------------------ watchdog link (A #56, #63, C-A9)
    def on_stalled(self, value):
        """Take one /nav/stalled value; log only a change. Return True if it changed."""
        value = value is True
        if value == self.stalled:
            return False
        if value:
            self.log('error', 'A link: /nav/stalled true: bt_navigator is not answering; '
                              'no goal is sent and dispatch is not ready')
        elif self.stalled is not None:
            self.log('warn', 'A link: /nav/stalled false: navigation answers again')
        self.stalled = value
        return True

    def ready(self, server_ready):
        """Whether a goal may be sent: action server up and navigation not stalled."""
        return bool(server_ready) and self.stalled is not True

    def on_stop_reason(self, value, mono):
        """Take one /safety/stop_reason (UInt8) value."""
        self.direct_reason, self.direct_mono = value, mono

    def _direct(self, mono):
        """The fresh /safety/stop_reason value, or None."""
        if self.direct_mono is None or not (
                0 <= mono - self.direct_mono <= STOP_REASON_FRESH_NS):
            return None
        return self.direct_reason

    def estop_seen(self, mono):
        """Whether a fresh source (RobotStatus or /safety/stop_reason) says STOP_ESTOP."""
        status = getattr(self.status, 'stop_reason', None) if self.fresh(mono) else None
        return STOP_ESTOP in (self._direct(mono), status)

    def estop_report(self, mono):
        """
        Return the e-stop state to report now (True or False), or None if unknown.

        Called once per actual report from A (a RobotStatus or a /safety/stop_reason
        message), never from a timer. On: RobotStatus.stop_reason or the direct
        /safety/stop_reason is STOP_ESTOP. Off: at least one fresh source and none says
        STOP_ESTOP. Without any fresh source nothing is reported. A change is logged.
        C provisional reading, not agreed with A (C-A9 #3·#4).
        """
        reasons = [r for r in (self._direct(mono),
                               getattr(self.status, 'stop_reason', None)
                               if self.fresh(mono) else None) if r is not None]
        if not reasons:
            return None
        active = STOP_ESTOP in reasons
        if active != self.estop:
            self.estop = active
            self.log('error' if active else 'warn',
                     f'A link: e-stop {"ON" if active else "released"} (stop_reason '
                     f'status={getattr(self.status, "stop_reason", None)} '
                     f'direct={self._direct(mono)})')
        return active

    def fresh(self, mono):
        return (self.status_mono is not None
                and 0 <= mono - self.status_mono <= self.status_timeout_ns)

    def readiness(self, mono):
        """
        Return A's values for the dispatch inputs. Unknown is None and never satisfies a check.

        battery: fraction 0..1 (RobotStatus percent / 100), None if NaN or stale.
        sensors_ok: pose valid and no safety stop reason, None if stale.
        """
        s = self.status if self.fresh(mono) else None
        if s is None:
            return {'battery': None, 'sensors_ok': None, 'robot_xy': None,
                    'pose_valid': None, 'stop_reason': None, 'charging': None}
        percent = getattr(s, 'battery_percent', math.nan)
        # C provisional interpretation, not agreed with A (C-A6, C-A4 #3).
        battery = percent / 100.0 if _finite(percent) and 0 <= percent <= 100 else None
        pose_valid = getattr(s, 'pose_valid', False) is True
        stop_reason = getattr(s, 'stop_reason', None)
        xy = None
        if pose_valid:
            p = s.pose.position
            xy = (p.x, p.y) if _finite(p.x) and _finite(p.y) else None
        direct = self._direct(mono)
        return {'battery': battery,
                # C provisional interpretation, not agreed with A (C-A1 #8, C-A4 #2);
                # a fresh /safety/stop_reason other than 0 also counts (C-A9 #4).
                'sensors_ok': (pose_valid and stop_reason == STOP_NONE
                               and direct in (None, STOP_NONE)),
                'robot_xy': xy, 'pose_valid': pose_valid, 'stop_reason': stop_reason,
                'charging': getattr(s, 'charging', False) is True}

    def status_goal(self):
        """(C goal of RobotStatus.goal_id or '', nav_state) for the trace only."""
        s = self.status
        if s is None:
            return '', None
        return self.goal_of(getattr(s, 'goal_id', '')), getattr(s, 'nav_state', None)

    # ---------------------------------------------------------- odometry
    def on_odom(self, vx, vy, wz, mono):
        """
        Take the body velocity of one /odom message.

        The stop thresholds are C provisional values, not agreed with A (C-A1 #4).
        """
        values = (vx, vy, wz)
        still = (all(_finite(v) for v in values)
                 and math.hypot(vx, vy) <= self.stop_speed and abs(wz) <= self.stop_turn)
        if not still:
            self.still_since = None
        elif self.still_since is None or self.odom_mono is None or (
                mono - self.odom_mono > self.odom_timeout_ns):
            self.still_since = mono  # A gap in odometry restarts the hold.
        self.odom_mono = mono

    def _expire(self, now, mono):
        """End goal requests A has not answered within send_timeout_ns."""
        requests, events = [], []
        for goal in [g for g in self._live() if self.goals[g]['state'] == SENDING]:
            info = self.goals[goal]
            if mono - info['sent'] < self.send_timeout_ns:
                continue
            self.log('warn', f'A link: no answer to the goal request within '
                             f'{self.send_timeout_ns} ns goal={goal}, ended as rejected')
            if info['cancel']:
                requests += self._no_handle(goal, 'canceled before A answered')
            info['sent'] = None   # marks a timed-out request for a late answer
            events.append(self._end(goal, 'rejected', now, mono))
        return requests, events

    def tick(self, now, mono):
        """Expire unanswered requests; return (requests, events) incl. stopped."""
        requests, events = self._expire(now, mono)
        for goal, info in self.goals.items():
            if info['late'] and mono - info['recancel'] >= RECANCEL_NS:
                info['recancel'] = mono
                self.log('warn', f'A link: late goal still without a result goal={goal}, '
                                 'canceling again')
                requests.append(Cancel(goal))
        goal = self.ended
        if goal is None or self._live():
            return requests, events
        if (self.odom_mono is None or self.still_since is None
                or not 0 <= mono - self.odom_mono <= self.odom_timeout_ns):
            return requests, events
        if mono - max(self.still_since, self.ended_mono) < self.stop_hold_ns:
            return requests, events
        info = self.goals[goal]
        if not info['stopped']:
            info['stopped'] = True
            self.stopped_mono = None
            self.log('info', f'A link: stopped goal={goal} is C judgement from odometry '
                             '(provisional, collaboration request C-A1 #4), not an A report')
        if self.stopped_mono is not None and (
                0 <= mono - self.stopped_mono < self.stop_repeat_ns):
            return requests, events
        self.stopped_mono = mono
        return requests, events + [self._event('stopped', info['session'], goal, now)]
