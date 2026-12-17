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
EVENTS = {'heartbeat', 'accepted', 'success', 'canceled', 'rejected', 'stopped'}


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
                 demo_approve_once=False):
        """Take publish(command_dict) and log(level, text) callables."""
        self.config = config
        self.publish, self.log, self.command_ready = publish, log, command_ready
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
        self._log_seq = self.controller.db.execute(
            'SELECT coalesce(max(seq), 0) FROM dispatch_log').fetchone()[0]
        self._report()

    def close(self):
        self.controller.close()

    def inputs(self, mono):
        c, f = self.config, self.frame
        alive = (self.heartbeat_mono is not None
                 and 0 <= mono - self.heartbeat_mono < c.heartbeat_freshness_ns)
        return dispatch.Inputs(
            source=(f.camera_id, f.session_id) if f is not None else None,
            source_ok=(f is not None and f.source_status == SOURCE_CAMERA_OK
                       and 0 <= mono - self.frame_mono < c.frame_timeout_ns),
            handover_point=c.handover_point, map_version=c.map_version,
            config_version=c.config_version, loaded=c.loaded, sensors_ok=c.sensors_ok,
            battery=c.battery,
            robot_ready=alive and self.session is not None and bool(self.command_ready()),
            robot_session=self.session,
            robot_stamp_ns=self.heartbeat_ns if alive else None)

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
            self._send(self.controller.handle(
                'claim', m.goal, m.session, now=now, frame=self.frame,
                inputs=self.inputs(mono)))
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
                self.log('info', f'mock A session={session}')
            self.session, self.heartbeat_ns, self.heartbeat_mono = session, stamp, mono
            self._step(now, mono)
            return
        if session != self.session:
            self.log('warn', f'status ignored: wrong session event={event} goal={goal}')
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
            mid = 'demo-' + uuid.uuid4().hex
            if self.controller.approve(mid, target, self.frame, session=self.session,
                                       now=now, inputs=self.inputs(mono)):
                return True, mid
            row = self.controller.db.execute(
                "SELECT data FROM dispatch_log WHERE kind='hold' "
                "AND json_extract(data,'$.mid')=? ORDER BY seq DESC LIMIT 1", (mid,)).fetchone()
            return False, ','.join(json.loads(row[0])['reasons']) if row else 'refused'
        except sqlite3.Error as error:
            return False, f'storage_failure: {error}'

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
