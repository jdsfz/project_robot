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

from . import dispatch
from .fixed_mission import candidate, CLOSED, Command, Controller, RESULTS
from .observation_intake import DEFAULT_MAX_FUTURE_NS, SOURCE_CAMERA_OK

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
SIM_ONLY_RESPONSE_TIMEOUT_NS = 2_000_000_000
SIM_ONLY_STOP_TIMEOUT_NS = 2_000_000_000

# Self-approval is limited to the camera ID of B's fake publisher.
DEMO_CAMERA_ID = 'fake_cctv_0'

MAX_ID_CHARS = 256
# Operator requests come over std_srvs services, which carry no request ID, operator or
# mission ID: each call gets a fresh request ID and this placeholder operator.
# C provisional, not agreed with D (C-D1).
CONSOLE_OPERATOR = 'console_no_identity'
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


class MissionBridge:
    """Keeps a Controller, the newest B frame and the newest mock A heartbeat."""

    def __init__(self, db_path, *, publish, log, command_ready, config=SimConfig(),
                 demo_approve_once=False, robot_inputs=None, on_close=None):
        """
        Take publish(command_dict) and log(level, text) callables.

        robot_inputs(mono), if given, returns A's battery, sensors_ok and robot_xy and
        replaces the SIM_ONLY battery and sensors values (None means unknown).
        on_close(mission_id), if given, is called after a mission was closed on site, so
        the A link can stop supervising its goals.
        """
        self.config = config
        self.publish, self.log, self.command_ready = publish, log, command_ready
        self.robot_inputs = robot_inputs
        self.on_close = on_close
        self.controller = Controller(
            db_path, freshness_ns=config.heartbeat_freshness_ns,
            settings=dispatch.Settings(
                min_battery=config.min_battery,
                response_timeout_ns=config.response_timeout_ns,
                stop_timeout_ns=config.stop_timeout_ns,
                frame_timeout_ns=config.frame_timeout_ns))
        self.frame, self.frame_mono = None, 0
        self.session, self.heartbeat_ns, self.heartbeat_mono = None, None, None
        m = self.controller.state
        # Any history, open or closed, uses up the one demo approval.
        self.demo_pending = bool(demo_approve_once) and m is None
        self.restart_cancel = bool(m) and m.phase not in CLOSED and m.live
        self.undelivered = ''  # cancelled goal whose cancel A may have missed
        self._last_trace = None
        self._last_note = None
        self._raw_result = {}  # goal -> the stamp A put on its final result
        self._warned = {}      # repeated warning -> (last mono, suppressed count)
        self._log_seq = self.controller.db.execute(
            'SELECT coalesce(max(seq), 0) FROM dispatch_log').fetchone()[0]
        self._report()

    def close(self):
        self.controller.close()

    def inputs(self, mono):
        c, f = self.config, self.frame
        alive = (self.heartbeat_mono is not None
                 and 0 <= mono - self.heartbeat_mono < c.heartbeat_freshness_ns)
        robot = self.robot_inputs(mono) if self.robot_inputs else {
            'battery': c.battery, 'sensors_ok': c.sensors_ok, 'robot_xy': None}
        return dispatch.Inputs(
            source=(f.camera_id, f.session_id) if f is not None else None,
            source_ok=(f is not None and f.source_status == SOURCE_CAMERA_OK
                       and 0 <= mono - self.frame_mono < c.frame_timeout_ns),
            handover_point=c.handover_point, map_version=c.map_version,
            config_version=c.config_version, loaded=c.loaded,
            sensors_ok=robot['sensors_ok'], battery=robot['battery'],
            robot_ready=alive and self.session is not None and bool(self.command_ready()),
            robot_session=self.session,
            robot_stamp_ns=self.heartbeat_ns if alive else None,
            robot_xy=robot['robot_xy'])

    def _note(self, text):
        """Log a waiting or refusal reason once per change."""
        if text != self._last_note:
            self._last_note = text
            self.log('info', text)

    def _report(self):
        """Log new hold reasons and any change of goal or phase."""
        db = self.controller.db
        try:
            rows = db.execute(
                'SELECT seq,kind,data FROM dispatch_log WHERE seq>? ORDER BY seq',
                (self._log_seq,)).fetchall()
            m = self.controller.state
        except sqlite3.Error as error:
            self.log('error', f'storage_failure {error}')
            return
        for seq, kind, data in rows:
            self._log_seq = seq
            if kind in ('hold', 'refused'):
                self.log('warn', f'held reasons={",".join(json.loads(data)["reasons"])}')
        if m is None:
            return
        trace = (f'trace observation_id={m.basis.get("observation_id", "")} '
                 f'mission_id={m.mid} goal={m.goal} phase={m.phase} '
                 f'recovering={str(m.recovering).lower()} reason={m.reason}')
        if trace != self._last_trace:
            self._last_trace = trace
            self.log('info', trace)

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
            self.inputs(mono), m.session, now, self.config.heartbeat_freshness_ns)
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
            m = self.controller.state
            if not m or m.phase != 'pending' or m.recovering or self.frame is None:
                return
            inputs = self.inputs(mono)
            # Only the return goal to base (after a receipt or an unreceived return)
            # takes A's readiness here; the Controller still checks robot_unmet and the
            # stop evidence. A handover claim sets its own readiness after its full
            # checks, so a mission opened without inputs (old DB) never starts on it.
            self._send(self.controller.handle(
                'claim', m.goal, m.session, now=now, frame=self.frame, inputs=inputs,
                ready=inputs.robot_ready if m.point == 'base' else False))
        except sqlite3.Error as error:
            self.log('error', f'storage_failure during claim: {error}')

    def _step(self, now, mono, frame=None):
        self._send(self.controller.watch(self.inputs(mono), now=now, frame=frame))
        if self.restart_cancel and self.session is not None and self.command_ready():
            m = self.controller._known
            result = self.controller.cancel(m.mid, now=now)
            self.log('warn', f'restart with a live goal: cancel status={result.status}')
            self._send(result.command)
            self.restart_cancel = result.command is None and result.status == 'not_recorded'
        self._resend_cancel(now, mono)
        if self.demo_pending:
            self._demo_approve(now, mono)
        self._claim(now, mono)
        self._report()

    def on_frame(self, frame, now, mono):
        if now <= 0:
            return
        self.frame, self.frame_mono = frame, mono
        self._step(now, mono, frame)

    def tick(self, now, mono):
        if now > 0:
            self._step(now, mono)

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
                event, goal, session, now=now, stamp=stamp, inputs=self.inputs(mono)))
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
            if self.frame is None:
                return False, 'no_frame'
            target, reason = self._select(now)
            if target is None:
                return False, reason
            # C provisional format, D reads it from the DB, not agreed (C-D1).
            mid = 'demo-' + uuid.uuid4().hex
            if self.controller.approve(mid, target, self.frame, session=self.session,
                                       now=now, inputs=self.inputs(mono)):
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

    def approve(self, now, mono):
        """Operator approval. Return (success, message)."""
        if now > 0:
            self._send(self.controller.watch(self.inputs(mono), now=now))
        ok, detail = self._approve(now, mono)
        if ok:
            self.demo_pending = False
            self._report()
            self._claim(now, mono)
        else:
            self.log('warn', f'approve refused reasons={detail}')
        self._report()
        return ok, detail

    def recover(self, now, mono):
        """
        Operator release of the recovery lock. Return (success, message).

        It follows the Controller's recover rule and only closes the mission as
        cancelled: nothing is sent and the interrupted trip never resumes. Refused
        unless the mission is locked, its goal has a final result, the stop evidence is
        fresh, and A is reachable again. A new trip needs a new approval.
        """
        if now <= 0:
            return False, 'refused: clock_unset'
        try:
            inputs = self.inputs(mono)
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

    def _start(self, now, mono):
        """Start an operator request: return (inputs, mission) after a watch."""
        inputs = self.inputs(mono)
        self._send(self.controller.watch(inputs, now=now))
        return inputs, self.controller.state

    def _refused(self, name, reasons):
        self.log('warn', f'{name} refused reasons={",".join(reasons)}')
        self._report()
        return False, 'refused: ' + ','.join(reasons)

    def receive(self, now, mono):
        """
        Operator receipt in the receipt phase. Return (success, message).

        It feeds the Controller's receive event, which checks the stop evidence and the
        target in the newest frame. The return goal to base is then claimed as after any
        receipt; nothing else moves.
        """
        if now <= 0:
            return False, 'refused: clock_unset'
        try:
            inputs, m = self._start(now, mono)
            if not m or m.phase in CLOSED:
                return self._refused('receive', ['no_open_mission'])
            if m.phase != 'receipt' or m.recovering:
                return self._refused('receive', [f'not_receipt phase={m.phase} '
                                                 f'recovering={str(m.recovering).lower()}'])
            reasons = []
            if not self.controller._stopped(m, now):
                reasons.append('stop_evidence')
            if not inputs.robot_ready:
                reasons.append('robot_not_ready')
            if self.frame is None:
                reasons.append('no_frame')
            if reasons:
                return self._refused('receive', reasons)
            self._send(self.controller.handle(
                'receive', m.goal, m.session, now=now, ready=True, frame=self.frame,
                inputs=inputs))
            m = self.controller.state
            if not (m and m.received):
                return self._refused('receive', ['target_not_confirmed'])
            self.log('info', f'receipt recorded by the operator mission_id={m.mid}; '
                             'return goal to base next')
            self._report()
            self._claim(now, mono)
            self._report()
            return True, f'received: mission {m.mid}, return to base next'
        except sqlite3.Error as error:
            return False, f'refused: storage_failure {error}'

    def return_unreceived(self, now, mono):
        """Operator approval in operator_wait to go back without receipt."""
        if now <= 0:
            return False, 'refused: clock_unset'
        try:
            inputs, m = self._start(now, mono)
            reasons = self.controller.return_unreceived(
                uuid.uuid4().hex, CONSOLE_OPERATOR, inputs, now=now)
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

    def resume(self, now, mono):
        """Operator resume in operator_wait: a new handover goal on a new observation."""
        if now <= 0:
            return False, 'refused: clock_unset'
        try:
            inputs, m = self._start(now, mono)
            if self.frame is None:
                return self._refused('resume', ['no_frame'])
            reasons = self.controller.resume(
                uuid.uuid4().hex, CONSOLE_OPERATOR, self.frame, inputs, now=now)
            if reasons:
                return self._refused('resume', reasons)
            m = self.controller.state
            self.log('info', f'resume approved by the operator mission_id={m.mid}')
            self._report()
            self._claim(now, mono)
            self._report()
            return True, f'resumed: mission {m.mid}, new handover goal next'
        except sqlite3.Error as error:
            return False, f'refused: storage_failure {error}'

    def close_on_site(self, confirmed, now, mono):
        """
        Operator close of a locked mission after an on-site check. Return (success, message).

        confirmed is the operator's statement that the robot stands still on site; it
        replaces A's stop evidence, so the Controller records the request as an operator
        action (dispatch_log close_on_site, basis closed_on_site). It keeps every other
        Controller condition (locked, cancel sent, result lost or timed out). If the goal
        had no final result, one more cancel is sent (towards a stop, in case the
        operator was wrong); no move is ever sent and nothing restarts.
        """
        if now <= 0:
            return False, 'refused: clock_unset'
        try:
            inputs, m = self._start(now, mono)
            live = m if m and m.phase not in CLOSED and m.live else None
            reasons = self.controller.close_on_site(
                uuid.uuid4().hex, CONSOLE_OPERATOR,
                CLOSE_EVIDENCE if confirmed is True else CLOSE_NOT_CONFIRMED,
                stop_confirmed=confirmed is True, now=now, inputs=inputs)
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
        inputs = self.inputs(mono)
        data |= {'storage_alarm': (self.controller.alarm or {}).get('reason', ''),
                 'a_ready': bool(inputs.robot_ready), 'a_session': self.session or '',
                 'auto_on': auto['on'], 'auto_off_reasons': auto.get('reasons', []),
                 'mission_id': '', 'phase': 'idle'}
        if m is None:
            return data
        return data | {
            'mission_id': m.mid, 'phase': m.phase, 'open': m.phase not in CLOSED,
            'point': m.point, 'recovering': m.recovering, 'reason': m.reason,
            'goal': m.goal, 'goal_seq': m.goal_seq, 'mode': m.mode,
            'delivery': m.delivery, 'target': list(m.target),
            'observation_id': m.basis.get('observation_id', ''),
            'a_result': m.result, 'a_result_ns': m.result_ns, 'stop_ns': m.stop_ns,
            'cancel_sent': m.cancel_sent, 'received': m.received,
            'unreceived': m.unreceived, 'closed_on_site': 'closed_on_site' in m.basis}

    def cancel(self, now, mono):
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
        result = self.controller.cancel(m.mid, now=now, request_id=uuid.uuid4().hex)
        self.demo_pending = False
        self._send(result.command)
        self._resend_cancel(now, mono)
        self._report()
        return result.status in ('requested', 'recorded', 'repeated'), result.status
