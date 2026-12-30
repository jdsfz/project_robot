"""Single-controller mission rehearsal: fixed handover point or moving target.

No ROS actuator or automatic replay.
"""

from contextlib import contextmanager
from copy import deepcopy
from dataclasses import asdict, dataclass, field, replace
import json
import re
import sqlite3
import uuid

from . import dispatch, follow, mission_db, observation_intake as intake
from .dispatch import FIXED, FOLLOW
from .observation_intake import (
    DEFAULT_MAX_FUTURE_NS, PPE_NOT_WORN, PPE_WORN, SOURCE_CAMERA_OK, time_to_ns, VALID,
    classify_frame)


@dataclass(frozen=True)
class Command:
    kind: str
    goal: str
    session: str
    point: str
    pose: follow.GoalPose | None = None  # only for a follow_target move
    goal_seq: int = 0


@dataclass(frozen=True)
class CancelResult:
    """Outcome of an operator cancel; send command to A when there is one.

    status: requested (command to send), recorded (no live goal to cancel), repeated,
    closed, not_recorded (storage failed and nothing to send), other_mission or
    no_mission (ignored). duplicate means status is the earlier result of a resent request.
    """

    status: str
    command: Command | None = None
    duplicate: bool = False


@dataclass
class Mission:
    mid: str
    target: tuple
    session: str
    phase: str = 'pending'
    point: str = 'handover'
    claim_ns: int = 0
    cancel_sent: bool = False
    result: str = ''
    result_ns: int = 0
    stop_ns: int = 0
    received: bool = False
    unreceived: bool = False  # operator approved a return without receipt
    recovering: bool = False
    last_ns: int = 0
    mode: str = 'operator'  # operator | auto
    basis: dict = field(default_factory=dict)
    delivery: str = FIXED
    goal_seq: int = 0       # handover goals; 0 keeps the plain fixed goal ID
    issued: int = 0         # locker and handover moves sent so far
    pose: dict | None = None
    reference: tuple | None = None  # robot position the pose was computed from
    cancel_ns: int = 0      # latest cancel of the current goal
    last_goal: str = ''     # last issued goal that ended, and when
    ended_ns: int = 0
    since_ns: int = 0       # start of the current wait for A, or of operator_wait
    reason: str = ''        # why the goal was replaced, halted or locked
    return_seq: int = 0     # return goals re-issued by resume_return; 0 keeps <mid>/base
    estop_ns: int = 0       # first A emergency stop seen during the current goal (C-A9 #8)
    # Locker visit (simulation only). Recorded only for a mission that has one.
    locker: bool = False    # goes to the helmet locker before the handover point
    loaded: bool = False    # the operator confirmed the load there
    load_started_ns: int = 0  # start of the wait for that confirmation, ROS ns
    locker_seq: int = 0     # locker goals re-issued by resume; 0 keeps <mid>/locker

    def owns(self, ref):
        """Whether ref is this mission's ID or any of its goal IDs."""
        return ref == self.mid or bool(re.fullmatch(
            re.escape(self.mid) + r'/(base|handover|locker)(/\d+)?', ref or ''))

    def stop_goals(self):
        """Goal IDs whose stop evidence counts now."""
        if self.claim_ns or not self.last_goal:
            return {self.goal}
        # A does not know the next goal yet and reports the one that ended. While locked
        # the operator may reconcile under the current ID; that can only close the mission.
        return {self.last_goal, self.goal} if self.recovering else {self.last_goal}

    @property
    def live(self):
        """A move was issued and A has not reported its final result."""
        return bool(self.claim_ns) and not self.result

    @property
    def goal(self):
        # <mission ID>/handover[/n] or /base: C provisional format, D reads it from the
        # DB, not agreed (C-D1). <mission ID>/base/n (n >= 1) is a return goal re-issued
        # after an emergency stop (C-A9 #8): A ignores a goal ID it has seen, so the
        # second return needs its own. Same status: C provisional, not agreed with A or D.
        if self.point == 'handover' and self.goal_seq:
            return f'{self.mid}/handover/{self.goal_seq}'
        if self.point == 'locker' and self.locker_seq:
            return f'{self.mid}/locker/{self.locker_seq}'
        if self.point == 'base' and self.return_seq:
            return f'{self.mid}/base/{self.return_seq}'
        return f'{self.mid}/{self.point}'

    def next_goal(self):
        """Clear the finished goal. Its stop evidence stays until the next one."""
        if self.claim_ns:
            self.last_goal, self.ended_ns = self.goal, self.result_ns
        self.phase = 'pending'
        self.claim_ns = self.result_ns = self.cancel_ns = 0
        self.result = ''
        self.cancel_sent = False
        self.pose = self.reference = None

    def wait_operator(self, now, reason=''):
        self.phase, self.since_ns = 'operator_wait', now
        self.reason = reason or self.reason


# How long after A cancelled a return an emergency stop report may still explain that
# cancel (also never longer than freshness_ns). A's reports come at 5 Hz or faster and C
# needs 0.5 s of standstill for the stop. C provisional (C 임의, 다른 파트 미합의), C-A9 #8.
LATE_ESTOP_NS = 1_000_000_000
# C provisional, no request: how often the same hold reasons are recorded again.
HOLD_REPEAT_NS = 10_000_000_000
# Locker visit: names, limit and rules are C provisional (C 임의, 다른 파트 미합의).
LOCKER_ENVS = ('mock', 'gazebo')
LOAD_TIMEOUT_NS = 120_000_000_000
LOCKER_FIELDS = ('locker', 'loaded', 'load_started_ns', 'locker_seq')
# Details of follow.check_target that mean the target is out of the robot camera's view.
# INVALID_POSITION is part of it: B cannot place a person whose feet are cut off by the
# image edge, as while the robot turns away. Not in here, so still a stop: input loss,
# another session, a wrong frame and a duplicated track.
OUT_OF_VIEW = {intake.NO_TARGET, intake.TEMPORARILY_LOST, intake.EXPIRED,
               intake.INVALID_POSITION, 'track_missing'}
# Why a receipt wait ended that reconfirm_target may reopen: only the target was missing.
TARGET_MISSING = {follow.TARGET_CHANGED, follow.TARGET_LOST, follow.TARGET_EXPIRED,
                  follow.POSITION_INVALID}
CLOSED = {'completed', 'unreceived', 'cancelled', 'rejected'}
# C has ended the goal: replacing issues a new one after the stop, halting asks the operator.
ENDING = {'cancelling', 'replacing', 'halting'}
RESULTS = {'success', 'aborted', 'canceled'}


def locked(m):
    """
    Recovery lock: only recover or close_on_site ends the mission.

    One exception: Controller._late_estop turns the lock of a return that A cancelled
    into the operator wait when the emergency stop report came just after the stop.
    """
    return bool(m) and (m.recovering or m.phase == 'failed')


def _snapshot(m):
    """Return the recorded fields of m; without a locker visit exactly the ones before it."""
    data = asdict(m)
    if not m.locker:
        for name in LOCKER_FIELDS:
            del data[name]
    return data


def candidate(frame, target, now):
    """Require exactly one matching track, with a usable helmet observation."""
    # Exactly one matching track and a NOT_WORN helmet: C provisional, not agreed with B (C-B1 #4).
    decisions = classify_frame(frame, now_ns=now)
    if VALID not in decisions:
        return None
    matches = [(ob, code) for ob, code in zip(frame.observations, decisions)
               if (frame.camera_id, frame.session_id, getattr(ob, 'track_id', None)) == target]
    if len(matches) != 1:
        return None
    ob, code = matches[0]
    if (code == VALID and ob.helmet.state == PPE_NOT_WORN
            and ob.helmet.reason != 'not_in_scope'):
        return ob
    return None


class Controller:
    """One serialized mock event loop per SQLite file. Times are virtual ns."""

    def __init__(self, path, *, freshness_ns, settings=dispatch.Settings(),
                 mock_approval=False, limit_abort_retry=False, env='mock', run_id=None,
                 config_version=None, locker_enabled=False,
                 load_timeout_ns=LOAD_TIMEOUT_NS):
        """
        Open the mission database, upgrading an older one in place (see mission_db).

        env, run_id (new for every start of C; None: made here) and config_version go to
        the runs table. For the record only, no decision reads them.

        mock_approval allows approve without inputs. For rehearsal tests only.
        limit_abort_retry allows one resume per mission after an aborted handover goal:
        simulation policy, C provisional (C 임의, 다른 파트 미합의), never set for env=real.
        locker_enabled sends every new mission to the helmet locker first (point locker,
        then phase loading until confirm_load): simulation only, fixed handover only.
        load_timeout_ns after the start of that wait the robot goes back without a
        handover and auto mode goes off. C provisional (C 임의, 다른 파트 미합의).
        """
        if locker_enabled is not False and (
                locker_enabled is not True or env not in LOCKER_ENVS):
            raise ValueError(f'locker_enabled must be a bool, True only for {LOCKER_ENVS}')
        if type(load_timeout_ns) is not int or load_timeout_ns <= 0:
            raise ValueError('load_timeout_ns must be a positive integer')
        self.locker_enabled, self.load_timeout_ns = locker_enabled, load_timeout_ns
        if freshness_ns <= 0:
            raise ValueError('freshness_ns must be positive')
        self.return_timeout_ns = None  # opt-in from the isolated P2 Gazebo adapter only
        self.freshness = freshness_ns
        self.settings = settings
        self.mock_approval = mock_approval
        self.limit_abort_retry = limit_abort_retry is True
        # Set while storage fails. No move is possible; the next successful write locks
        # the mission and clears this.
        self.alarm = None
        self._known = None  # last committed mission, for cancelling without storage
        # Snapshot text of the newest events row as of the last committed transaction
        # (None: no mission), and of the newest row inside the open transaction.
        self._known_text, self._written = None, None
        self._known_ok = False  # whether _known_text matches the last commit
        self._seen_ns = 0
        self._clock_fault = False  # kept until watch or handle has locked the mission
        # Return goal just locked on A's cancel, for _late_estop. Only in memory: after a
        # restart of C nothing can lift that lock.
        self._estop_due = ''
        self._frames, self._rx_ns = {}, {}  # newest frame and its arrival, by camera
        # (receipt wait, since when) of the target loss that wait is sitting out, kept
        # until that wait is left once the grace ran out. Only in memory: a restart of C
        # locks the mission anyway.
        self._missed = None
        self._stale_wait = None  # ((goal, receipt start), first STALE arrival)
        self._conflicts = {}  # newest stamp that came with two contents, by camera
        self.receive_refusal = []  # why the latest receive event was refused
        self.db = sqlite3.connect(path, isolation_level=None)
        self.run_id = run_id or uuid.uuid4().hex
        try:
            mission_db.prepare(self.db, run_id=self.run_id, env=env,
                               config_version=config_version)
        except BaseException:
            self.db.close()
            raise
        with self._transaction() as m:
            if m and m.phase not in CLOSED:
                # Name the lock (reason 'restart': [C proposal], not agreed with D). An
                # earlier lock keeps its own reason; a reason left over from before the
                # lock (e.g. of an operator_wait) is replaced.
                if not locked(m) or not m.reason:
                    m.reason = 'restart'
                m.recovering = True
                m.stop_ns = 0
                self._record('restart', m)
            self._auto_off(['restart'], m.last_ns if m else 0)

    def close(self):
        self.db.close()

    @staticmethod
    def _mission(text):
        """A new Mission from an events snapshot text, or None."""
        if text is None:
            return None
        data = json.loads(text)
        data['target'] = tuple(data['target'])
        return Mission(**data)

    def _newest(self):
        row = self.db.execute('SELECT snapshot FROM events ORDER BY seq DESC LIMIT 1').fetchone()
        return row[0] if row else None

    @property
    def state(self):
        """The newest mission read from the database now (sees other writers)."""
        return self._mission(self._newest())

    def current(self):
        """
        The newest mission as of this connection's last committed transaction, without a read.

        Every MissionBridge entry point runs a transaction first (watch, handle, an
        operator call), so this is the state that transaction left. After a storage
        failure, or before any commit, it reads the database like state.
        """
        if self._known_ok and self.alarm is None:
            return self._mission(self._known_text)
        return self.state

    @contextmanager
    def _transaction(self, now=0):
        try:
            with self.db:
                self.db.execute('BEGIN IMMEDIATE')
                # _record and _refresh_stop keep _written at the newest row, so the
                # commit needs no second read of it.
                self._written = self._newest()
                m = self._mission(self._written)
                if self.alarm:
                    self._reconcile(m, now)
                yield m
            self._known_text = self._written
            self._known = self._mission(self._known_text)
            self._known_ok = True
            self.alarm = None
        except sqlite3.Error as error:
            self._known_ok = False
            self._estop_due = ''
            self.alarm = {'reason': 'storage_failure', 'error': str(error)}
            raise

    def _reconcile(self, m, now):
        """First write after a storage failure: what happened meanwhile is uncertain."""
        self._log('storage_failure', now, self.alarm)
        self._auto_off(['storage_failure'], now)
        if m and m.phase not in CLOSED:
            if self._known and self._known.goal == m.goal:
                m.cancel_sent |= self._known.cancel_sent
                m.cancel_ns = max(m.cancel_ns, self._known.cancel_ns)
            m.recovering, m.reason, m.stop_ns = True, 'storage_failure', 0
            self._record('storage_failure', m)

    def _record(self, event, m):
        text = json.dumps(_snapshot(m))
        self.db.execute('INSERT INTO events(event,snapshot,wall_ms,run_id) VALUES (?,?,?,?)',
                        (event, text, mission_db.wall_ms(), self.run_id))
        self._written = text

    def _refresh_stop(self, m):
        """
        Record a stopped event that only refreshed the evidence.

        A run of such events keeps two rows: the first one and the latest one, which is
        rewritten in place. The evidence itself (stop_ns) is unchanged in meaning.
        """
        rows = self.db.execute('SELECT seq,event,snapshot FROM events '
                               'ORDER BY seq DESC LIMIT 2').fetchall()
        if (len(rows) == 2 and all(event == 'stopped' for _, event, _ in rows)
                and all(self._same_stop(json.loads(snap), m) for _, _, snap in rows)):
            text = json.dumps(_snapshot(m))
            self.db.execute('UPDATE events SET snapshot=?,wall_ms=?,run_id=? WHERE seq=?',
                            (text, mission_db.wall_ms(), self.run_id, rows[0][0]))
            self._written = text   # rows[0] is the newest row
        else:
            self._record('stopped', m)

    @staticmethod
    def _same_stop(data, m):
        """Whether a recorded snapshot differs from m only in its stop evidence times."""
        mine = _snapshot(m)
        return all(data.get(k) == (list(v) if isinstance(v, tuple) else v)
                   for k, v in mine.items() if k not in ('stop_ns', 'last_ns'))

    # Dispatch log: on/off are the auto mode, hold/refused only explain a decision.
    def _log(self, kind, now, data, request=None):
        self.db.execute('INSERT INTO dispatch_log(kind,now,request,data,wall_ms,run_id) '
                        'VALUES (?,?,?,?,?,?)',
                        (kind, now, request, json.dumps(data), mission_db.wall_ms(),
                         self.run_id))

    @property
    def auto(self):
        """Auto mode as {'on', 'seq', 'now', ...}; an off entry carries its reasons."""
        row = self.db.execute("SELECT seq,kind,now,data FROM dispatch_log "
                              "WHERE kind IN ('on','off') ORDER BY seq DESC LIMIT 1").fetchone()
        if not row:
            return {'on': False, 'seq': 0, 'now': 0, 'reasons': ['default_off']}
        data = json.loads(row[3])
        if 'source' in data:
            data['source'] = tuple(data['source'])
        return {'on': row[1] == 'on', 'seq': row[0], 'now': row[2], **data}

    def _auto_off(self, reasons, now, **who):
        if reasons and self.auto['on']:
            self._log('off', now, {'reasons': reasons, **who})

    def _hold(self, reasons, now, mid, target):
        """
        Record why a dispatch was held, once per change rather than per frame.

        New reasons are recorded at once. In a run of hold rows, reasons this mission
        already had there (with another target, or alternating) are recorded again only
        HOLD_REPEAT_NS later, so a track ID that changes every frame adds no row each.
        """
        data = {'reasons': reasons, 'mid': mid, 'target': target}
        rows = self.db.execute('SELECT kind,data,now FROM dispatch_log '
                               'ORDER BY seq DESC LIMIT 50').fetchall()
        if rows and rows[0][:2] == ('hold', json.dumps(data)):
            return
        for kind, text, at in rows:
            if kind != 'hold' or not 0 <= now - at < HOLD_REPEAT_NS:
                break
            known = json.loads(text)
            if (known['reasons'], known['mid']) == (reasons, mid):
                return
        self._log('hold', now, data)

    def _watch(self, m, now, inputs=None, frame=None):
        """Turn auto mode off on a lock, clock reversal, lost input or changed baseline."""
        reasons = []
        if now < self._seen_ns or (m and m.phase not in CLOSED and now < m.last_ns):
            self._clock_fault = True
            self._frames.clear()  # Their stamps are not comparable any more.
            self._rx_ns.clear()
            self._conflicts.clear()
        if self._clock_fault:
            reasons.append('clock_reversed')
        if self._clock_fault or (self._estop_due and m and inputs is not None and
                                 dispatch.robot_fault(inputs, m.session, now, self.freshness)):
            self._estop_due = ''  # A restarted or fell silent: the cancel stays unexplained.
        self._seen_ns = now
        if locked(m):
            reasons.append('recovery_lock')
        auto = self.auto
        if inputs is not None:
            reasons += dispatch.lost(inputs, frame, now, self.freshness)
            if auto['on']:
                reasons += dispatch.changed(inputs, frame, auto)
        self._auto_off(reasons, now)
        return reasons

    def estop_repeat_idle(self, m, now):
        """
        Whether estop(True, now=now) may be skipped on m, a state it last left untouched.

        Only the clock bookkeeping of _watch remains to do, and it is done here: a clock
        behind what this Controller saw, a clock fault, a storage alarm, a clock behind
        the mission, or a lock while auto mode is on all need the full call instead.
        """
        if (self.alarm is not None or self._clock_fault or now < self._seen_ns
                or (m is not None and now < m.last_ns)):
            return False
        if locked(m) and self.auto['on']:
            return False   # _watch would switch auto mode off
        self._seen_ns = now   # as _watch records it
        return True

    def watch(self, inputs, *, now, frame=None):
        """Call on every B frame, A status and timer tick; send the returned command.

        Never turns auto mode on and never returns a move, only a cancel. A storage
        failure does not raise here: it sets alarm, and a due cancel is still returned.
        """
        try:
            with self._transaction(now) as m:
                self._watch(m, now, inputs, frame)
                command = self._supervise(m, inputs, frame, now)
        except sqlite3.Error:
            m = self._known
            if m and m.phase not in CLOSED and m.live and (
                    self._clock_fault or now < m.last_ns or self._lock_reason(m, inputs, now)
                    or self._loss(m, inputs, self._accept(frame, now, m.target[0]), now)):
                return self._cancel_goal(m, now)
            return None
        self._clock_fault = False
        return command

    def _order(self, frame):
        """Compare with the newest frame of the same camera: -1 older, 0 same, 1 newer.

        Sessions share the ROS clock, so a restarted session is newer by its stamp.
        """
        newest = self._frames.get(frame.camera_id)
        if newest is None:
            return 1
        stamp, last = time_to_ns(frame.header.stamp), time_to_ns(newest.header.stamp)
        if stamp != last:
            return 1 if stamp > last else -1
        # A source fault may repeat the stamp of the last good frame.
        if (getattr(frame, 'source_status', None) != SOURCE_CAMERA_OK
                or frame.session_id != newest.session_id):
            return 1
        return 0 if newest.source_status == SOURCE_CAMERA_OK else -1

    @staticmethod
    def _orderable(frame, now):
        stamp = time_to_ns(getattr(getattr(frame, 'header', None), 'stamp', None))
        return (isinstance(getattr(frame, 'camera_id', None), str)
                and bool(frame.camera_id.strip()) and hasattr(frame, 'session_id')
                and stamp is not None and stamp <= now + DEFAULT_MAX_FUTURE_NS)

    def _conflicting(self, frame):
        """Whether the newest stamp of this camera came with another content."""
        newest = self._frames.get(frame.camera_id)
        return (newest is not None and newest.header.stamp == frame.header.stamp
                and getattr(newest, 'source_status', None) == SOURCE_CAMERA_OK
                and getattr(frame, 'source_status', None) == SOURCE_CAMERA_OK
                and newest != frame)

    def _conflict(self, camera):
        """Neither content may start a move until a newer frame arrives."""
        newest = self._frames.get(camera)
        return (newest is not None
                and self._conflicts.get(camera) == time_to_ns(newest.header.stamp))

    def _accept(self, frame, now, camera):
        """Remember the newest frame per camera and return the one to judge for camera."""
        self._rx_ns.setdefault(camera, now)
        if frame is not None:
            if self._orderable(frame, now):
                if self._conflicting(frame):
                    self._conflicts[frame.camera_id] = time_to_ns(frame.header.stamp)
                if self._order(frame) > 0:
                    self._frames[frame.camera_id] = deepcopy(frame)
                    self._rx_ns[frame.camera_id] = now
            elif follow.check_target(frame, (camera, '', 0), now_ns=now).action != follow.KEEP:
                return frame  # Judged now, but must not block later frames.
        return self._frames.get(camera)

    def _loss(self, m, inputs, frame, now):
        """Return why the target or B input no longer supports the approach, or ''."""
        if m.point == 'base':
            return ''  # B loss does not affect the return trip.
        if inputs.onboard_return:
            return inputs.onboard_return    # real only: internet or CCTV lost (onboard_control)
        limit = self.settings.frame_timeout_ns
        if inputs.source_ok is not True or (
                limit is not None and now - self._rx_ns.get(m.target[0], now) >= limit):
            return follow.INPUT_LOST
        if inputs.source is not None and inputs.source != m.target[:2]:
            return follow.TARGET_CHANGED
        if frame is None and limit is not None:
            return ''  # Just restarted: wait for the first frame until the limit.
        seen = follow.check_target(frame, m.target, now_ns=now)
        if seen.action != follow.STOP or self._out_of_view(m, seen):
            return ''
        return seen.reason

    def receipt_stale_pending(self, now):
        """Only a previously checked STALE delay may defer the CCTV loss latch."""
        if not self._stale_wait or self.alarm is not None or self._clock_fault:
            return False
        wait, first = self._stale_wait
        m = self.current()
        return bool(m and not m.recovering and m.phase == 'receipt'
                    and wait == (m.goal, m.since_ns) and self._stopped(m, now)
                    and self.settings.receipt_stale_grace_ns
                    and 0 <= now - first < self.settings.receipt_stale_grace_ns)

    def _receipt_loss(self, m, inputs, frame, now):
        """An explicit short STALE report may keep a stationary receipt open.

        No timer restart on repeated STALE, no chaining with TEMPORARILY_LOST.
        Only a watch of a valid matching track can clear the interlock. Loss
        of the link, stop evidence or robot status always takes precedence.
        """
        reason = self._loss(m, inputs, frame, now)
        limit = self.settings.receipt_stale_grace_ns
        wait = (m.goal, m.since_ns)
        if self._stale_wait and (m.phase != 'receipt' or self._stale_wait[0] != wait):
            self._stale_wait = None
        stale = getattr(frame, 'source_status', None) == intake.SOURCE_STALE
        if not limit or m.phase != 'receipt' or (not stale and not self._stale_wait):
            return self._sit_out(m, frame, now, reason)

        timeout = self.settings.frame_timeout_ns
        if (inputs.onboard_return or inputs.source != m.target[:2]
                or inputs.robot_session != m.session
                or dispatch.robot_fault(inputs, m.session, now, self.freshness)
                or not self._stopped(m, now) or not timeout
                or now - self._rx_ns.get(m.target[0], now) >= timeout
                or (self._missed and self._missed[0] == wait)
                or (self._stale_wait and now - self._stale_wait[1] >= limit)):
            return reason or follow.INPUT_LOST
        seen = follow.check_target(frame, m.target, now_ns=now)
        if stale:
            if seen.detail != intake.STALE or frame.session_id != m.target[1]:
                return reason or follow.INPUT_LOST
            if not self._stale_wait:
                self._stale_wait = (wait, now)
            return ''
        if reason or seen.action is not None or self._conflict(m.target[0]):
            return reason or follow.INPUT_LOST
        self._stale_wait = None
        return ''

    def _sit_out(self, m, frame, now, reason):
        """
        Return reason as a receipt wait takes it: '' while it sits out a short target loss.

        Only while the robot stands in the receipt wait, only while B itself still reports
        this very track as TEMPORARILY_LOST, and for receipt_grace_ns at most. A receipt
        is still refused meanwhile (_receipt_observation), and nothing moves. Every other
        loss (input, session, expiry, another or no track) asks the operator at once.
        Agreed with B (12-20) and approved by the user (12-24); STALE is not part of it.

        The limit runs on the clock from the look that first saw the loss, not on how
        often C looks: only a look before the limit that finds the target back ends the
        loss. At or after it the wait ends as target_lost even when nothing looked in
        between and the same track is tracked again; another loss seen then keeps its name.
        """
        grace = self.settings.receipt_grace_ns
        if not grace or m.phase != 'receipt':
            self._missed = None
            return reason
        if self._overdue(m, now):
            return reason or follow.TARGET_LOST     # _missed stays: see _overdue
        if (reason != follow.TARGET_LOST
                or follow.check_target(frame, m.target, now_ns=now).detail
                != intake.TEMPORARILY_LOST):
            self._missed = None
            return reason
        wait = (m.goal, m.since_ns)     # a reconfirmed target starts a new wait
        if self._missed is None or self._missed[0] != wait:
            self._missed = (wait, now)
        return ''

    def _overdue(self, m, now):
        """
        Whether the loss this receipt wait sits out has used up receipt_grace_ns.

        True from the limit on until the wait is left, whatever B reports by then, so a
        look that fails to store its result and a receipt asked first change nothing. The
        goal ID and the start of the wait name the wait, so a loss of an earlier wait or
        mission never counts.
        """
        grace = self.settings.receipt_grace_ns
        return bool(grace and self._missed and m.phase == 'receipt'
                    and self._missed[0] == (m.goal, m.since_ns)
                    and now - self._missed[1] >= grace)

    @staticmethod
    def _out_of_view(m, seen):
        """
        Whether seen (follow.check_target) only says that a locker trip lost sight.

        The robot turns away from the worker on the way to the locker and drives to fixed
        points, so after the first move this alone stops nothing. The receipt still needs
        the same target in view (phase receipt, _receipt_observation).
        """
        return (m.locker and m.issued > 0 and m.phase != 'receipt'
                and seen.action == follow.STOP and seen.detail in OUT_OF_VIEW)

    def _return_expired(self, m, now):
        return (self.return_timeout_ns is not None and m.point == 'base'
                and m.phase == 'moving' and m.live and not m.cancel_sent
                and now - m.claim_ns >= self.return_timeout_ns)

    def _pending_stop_expired(self, m, now):
        # Only a previously issued goal requires renewed stop evidence.
        # Idle returns have no earlier goal and must not inherit this timer.
        limit = self.settings.stop_timeout_ns
        if not (self.return_timeout_ns and limit and m.phase == 'pending'
                and m.point == 'base' and m.issued and not self._stopped(m, now)):
            return False
        if m.received:
            return now - m.basis['receipt']['received_ns'] >= limit
        return m.unreceived and now - m.since_ns >= limit

    def _lock_reason(self, m, inputs, now):
        """Return why an issued goal can no longer be followed up, or ''."""
        if self._pending_stop_expired(m, now):
            return 'stop_timeout'
        if m.phase not in ENDING | {'sent', 'moving', 'await_stop'}:
            return ''
        reason = dispatch.robot_fault(inputs, m.session, now, self.freshness)
        if not reason and self._return_expired(m, now):
            return 'return_timeout'
        if reason or m.phase == 'moving':
            return reason
        limit, name = ((self.settings.stop_timeout_ns, 'stop_timeout') if m.result
                       else (self.settings.response_timeout_ns, 'response_timeout'))
        return name if limit is not None and now - m.since_ns >= limit else ''

    def _lock(self, m, now, reason):
        """Enter the recovery lock and cancel a live goal that was not cancelled yet."""
        m.recovering, m.reason = True, reason
        m.stop_ns, m.last_ns = 0, now
        self._auto_off(['recovery_lock'], now)
        return self._cancel_goal(m, now)

    def _reverse(self, m, now):
        """Clock reversal: drop an unissued approval, otherwise lock on the new clock."""
        command = None
        if m.phase == 'pending' and not m.issued and not m.recovering:
            m.phase, m.reason, m.last_ns = 'cancelled', 'clock_reversed', now
        else:
            if m.claim_ns:
                m.claim_ns = max(1, min(m.claim_ns, now))
            m.result_ns, m.since_ns = min(m.result_ns, now), now
            m.cancel_ns, m.ended_ns = min(m.cancel_ns, now), min(m.ended_ns, now)
            m.load_started_ns = min(m.load_started_ns, now)
            command = self._lock(m, now, 'clock_reversed')
        self._record('clock_reversed', m)
        return command

    def _supervise(self, m, inputs, frame, now):
        camera = m.target[0] if m else getattr(frame, 'camera_id', None)
        frame = self._accept(frame, now, camera)
        if not m or m.phase in CLOSED:
            return
        if self._clock_fault:
            return self._reverse(m, now)
        reason, event = self._lock_reason(m, inputs, now), 'lock'
        if m.recovering:
            # On a P2 deadline, one bounded retry if A is still healthy and no
            # terminal result or later operator cancel has arrived. Never reissue a move.
            timeout = self.settings.response_timeout_ns
            if (self.return_timeout_ns and timeout and m.reason == 'return_timeout'
                    and m.phase == 'failed' and m.point == 'base' and m.live and m.cancel_sent
                    and m.cancel_ns == m.since_ns and now - m.cancel_ns >= timeout
                    and not dispatch.robot_fault(inputs, m.session, now, self.freshness)):
                command = self._cancel_goal(m, now, again=True)
                m.last_ns = now
                self._record('return_cancel_retry', m)
                return command
            # Locked, but an issued goal still needs its one cancel when support is lost.
            if not m.live or m.cancel_sent or not (reason or self._loss(m, inputs, frame, now)):
                return
            command, event = self._cancel_goal(m, now), 'cancel_locked'
        elif reason:
            if reason == 'return_timeout':
                # Keep the outstanding goal until A supplies a result and fresh stop evidence.
                m.phase = 'failed'
            command = self._lock(m, now, reason)
        else:
            changed, command = self._follow(m, inputs, frame, now)
            if not changed:
                return
            event = ('load_timeout' if m.phase == 'pending' and m.reason == 'load_timeout'
                     else m.phase)
        m.last_ns = now
        self._record(event, m)
        return command

    def _follow(self, m, inputs, frame, now):
        """Apply target loss, wait limits, new goals: (changed, command)."""
        if (m.phase == 'pending' and not m.issued and m.point != 'base'
                and inputs.onboard_return):
            # Like an emergency stop: a first goal never issued is dropped, so a link that
            # comes back starts nothing by itself. C provisional (C 임의, 다른 파트 미합의).
            m.phase, m.reason = 'cancelled', inputs.onboard_return
            return True, None
        if not (m.phase in ('sent', 'moving', 'await_stop', 'replacing', 'receipt',
                            'loading')
                or (m.phase == 'pending' and m.issued)):
            return False, None
        reason = self._receipt_loss(m, inputs, frame, now)
        if m.phase in ('receipt', 'loading') and inputs.robot_session not in (None, m.session):
            # A restarted while the operator hands over: that A can take no return goal
            # of this mission. Ask the operator (cancel closes it) instead of waiting on.
            reason = 'robot_session_changed'
        elif m.phase == 'loading' and self._load_overdue(m, now):
            # Nothing was confirmed: go back without a handover. No automatic mission
            # follows, the operator has to switch auto mode on again.
            m.next_goal()   # before the point changes: it keeps the finished goal's ID
            m.point, m.unreceived, m.reason = 'base', True, 'load_timeout'
            if self.return_timeout_ns:
                m.since_ns = now
            self._auto_off(['load_timeout'], now)
            return True, None
        limit = self.settings.receipt_timeout_ns
        if (not reason and m.phase == 'receipt' and limit is not None
                and now - m.since_ns >= limit):
            reason = 'receipt_timeout'
        if reason:
            if m.phase in ('receipt', 'pending', 'loading'):
                m.wait_operator(now, reason)
                return True, None
            m.phase, m.reason = 'halting', reason
        elif m.phase == 'moving' and m.point == 'handover' and m.delivery == FOLLOW:
            # Reuse the reference of the issued goal: robot motion alone is no update.
            decision = follow.evaluate(
                frame, m.target, m.reference, follow.GoalPose(**m.pose), self.settings.follow,
                now_ns=now, last_replace_ns=m.claim_ns,
                hazard_zones=self.settings.hazard_zones,
                drivable_areas=self.settings.drivable_areas)
            if decision.action != follow.UPDATE:
                return False, None
            m.phase, m.reason = 'replacing', decision.reason
        else:
            return False, None
        return True, self._cancel_goal(m, now)

    @staticmethod
    def _cancel_goal(m, now, again=False):
        """Cancel the live goal: once automatically, again only for the operator."""
        if not m.live or (m.cancel_sent and not again):
            return
        if not m.cancel_sent:  # A resend does not postpone the response timeout.
            m.since_ns = now
        m.cancel_sent, m.cancel_ns = True, now
        return Command('cancel', m.goal, m.session, m.point, goal_seq=m.goal_seq)

    def cancel(self, mission_id, *, now, request_id=None):
        """Operator cancel of the current goal, by mission ID or any goal ID of it.

        Never raises on a storage failure. In receipt or loading it asks for the operator's
        decision (operator_wait); there a second cancel ends the mission.
        While A has not reported the final result, every call returns the cancel again.
        Otherwise a resent request_id only returns its earlier result and does not touch
        a later goal.
        """
        try:
            with self._transaction(now) as m:
                self._watch(m, now)
                outcome = self._cancel(m, mission_id, now, request_id)
        except sqlite3.Error:
            m = self._known
            try:
                earlier = self._earlier_cancel(m, request_id)
            except sqlite3.Error:
                earlier = None  # Unknown: cancelling is the safe side.
            if earlier:
                return earlier
            if not m or not m.owns(mission_id):
                return CancelResult('other_mission' if m else 'no_mission')
            if m.phase in CLOSED:
                return CancelResult('closed')
            command = self._cancel_goal(m, now, again=True)
            return CancelResult('requested' if command else 'not_recorded', command)
        self._clock_fault = False
        return outcome

    def _earlier_cancel(self, m, request_id):
        """Return the earlier result of a resent request unless its goal is still live."""
        row = request_id and self.db.execute(
            "SELECT data FROM dispatch_log WHERE request=? AND kind='cancel'",
            (request_id,)).fetchone()
        if not row:
            return None
        data = json.loads(row[0])
        if m and m.phase not in CLOSED and m.live and m.goal == data.get('goal'):
            return None
        return CancelResult(data.get('status', 'recorded'), duplicate=True)

    def _cancel(self, m, mission_id, now, request_id):
        active, command = bool(m) and m.phase not in CLOSED, None
        if active and self._clock_fault:
            command = self._reverse(m, now)
        earlier = self._earlier_cancel(m, request_id)
        if earlier:
            return replace(earlier, command=command)
        goal = m.goal if m else ''
        if not m or not m.owns(mission_id) or not active:
            status = ('no_mission' if not m else
                      'closed' if m.owns(mission_id) else 'other_mission')
            self._log('ignored_cancel', now, {'mission': mission_id, 'status': status})
        else:
            status, command = self._cancel_current(m, now)
        if request_id and not self._handled(request_id):
            self._log('cancel', now, {'mission': mission_id, 'goal': goal, 'status': status},
                      request_id)
        return CancelResult(status, command)

    def _cancel_current(self, m, now):
        if m.phase == 'cancelled':  # The reversal has just dropped the approval.
            return 'recorded', None
        self._estop_due = ''  # The operator ended the mission: no estop wait any more.
        command = self._cancel_goal(m, now, again=True)  # The earlier one may be lost.
        if m.phase == 'cancelling' and not command:
            return 'repeated', None
        if m.recovering:
            if m.phase != 'failed':
                m.phase = 'cancelling'
        elif m.phase in ('receipt', 'loading'):
            m.wait_operator(now, 'operator_cancel')
        elif not m.claim_ns or m.phase == 'operator_wait':
            m.phase = 'cancelled'
        else:
            m.phase = 'cancelling'
        m.last_ns = now
        self._record('cancel', m)
        return 'requested' if command else 'recorded', command

    def _handled(self, request_id):
        return self.db.execute('SELECT 1 FROM dispatch_log WHERE request=?',
                               (request_id,)).fetchone() is not None

    def enable_auto(self, request_id, operator, inputs, *, now):
        """Operator action only. Return the refusal reasons, or [] when switched on."""
        if not request_id or not operator:
            return ['operator_required']
        with self._transaction(now) as m:
            reasons = self._watch(m, now, inputs)
            # A resent request must not switch the mode back on after it went off.
            if self._handled(request_id):
                return ['duplicate_request']
            if self.auto['on']:
                return ['already_on']
            baseline = {name: getattr(inputs, name) for name in dispatch.BASELINE}
            reasons += [name for name, value in baseline.items() if not value]
            if now <= 0:
                reasons.append('clock_unset')
            if reasons:
                self._log('refused', now, {'reasons': reasons, 'operator': operator}, request_id)
            else:
                # inputs (target key, battery...) and settings are for the record only.
                self._log('on', now, {'operator': operator, **baseline,
                                      'inputs': asdict(inputs),
                                      'settings': asdict(self.settings)}, request_id)
            return reasons

    def disable_auto(self, operator, *, now):
        """Always allowed. An active mission is kept; the operator cancels it separately."""
        with self._transaction(now):
            self._auto_off(['operator_off'], now, operator=operator)

    def d_disconnected(self, *, now):
        """Auto mode off because the console is gone. An active mission is kept."""
        with self._transaction(now):
            self._auto_off(['d_disconnected'], now)

    def _unmet(self, ob, target, session, inputs, now, auto, delivery, m=None):
        """Return unmet dispatch conditions of the open mission m, or (None) a new one."""
        if inputs is None:
            return ['inputs']
        reasons = dispatch.unmet(ob, target, inputs, self.settings, now=now,
                                 freshness_ns=self.freshness, auto=auto, delivery=delivery)
        if inputs.robot_session != session and 'robot_ready' not in reasons:
            reasons.append('robot_session')
        if m.locker if m else self.locker_enabled:
            # The load is confirmed at the locker; what inputs assume about it is ignored.
            reasons = [r for r in reasons if r != 'load']
            if m and m.point == 'handover' and not m.loaded:
                reasons.append('load')
            if delivery != FIXED and 'delivery_mode' not in reasons:
                reasons.append('delivery_mode')
        return reasons

    def _closed_ns(self, target):
        return self.db.execute(
            "SELECT max(json_extract(snapshot,'$.last_ns')) FROM events "
            "WHERE json_extract(snapshot,'$.target')=json(?) "
            "AND json_extract(snapshot,'$.phase') "
            "IN ('completed','unreceived','cancelled','rejected')",
            (json.dumps(target),)).fetchone()[0]

    def _open(self, mid, target, frame, ob, session, now, mode, inputs, delivery,
              **basis):
        """The only place a mission is created, for both dispatch modes."""
        key = json.dumps([frame.camera_id, frame.session_id, ob.observation_id])
        if not self.db.execute('INSERT OR IGNORE INTO approvals VALUES (?,?)',
                               (mid, key)).rowcount:
            return False
        basis['observation_id'] = ob.observation_id
        if inputs is not None:
            basis.update(inputs=asdict(inputs), settings=asdict(self.settings))
        self._frames[frame.camera_id] = deepcopy(frame)
        self._rx_ns[frame.camera_id] = now
        self._record('approve' if mode == 'operator' else 'auto_dispatch',
                     Mission(mid, target, session, last_ns=now, mode=mode, basis=basis,
                             delivery=delivery, goal_seq=int(delivery == FOLLOW),
                             point='locker' if self.locker_enabled else 'handover',
                             locker=self.locker_enabled))
        return True

    def approve(self, mid, target, frame, *, session, now, ready=False, inputs=None,
                delivery=FIXED):
        """mid is the stable operator request ID. Every operator condition is in inputs.

        Without inputs only ready is checked. That needs mock_approval and a fixed point.
        """
        if inputs is None and (not self.mock_approval or self.locker_enabled):
            return False
        if not mid or not session or (inputs is None and ready is not True) or now <= 0:
            return False
        ob = candidate(frame, target, now)
        if inputs is None and (ob is None or delivery != FIXED):
            return False
        with self._transaction(now) as old:
            self._watch(old, now, inputs, frame if inputs is not None else None)
            if self._clock_fault or (old and old.phase not in CLOSED):
                return False
            old_frame = ob is not None and self._order(frame) < 0
            self._accept(frame, now, target[0])
            reasons = ['old_frame'] * old_frame
            if inputs is not None:
                reasons += self._unmet(ob, target, session, inputs, now, False, delivery)
            reasons += ['conflicting_frame'] * self._conflict(target[0])
            if reasons:
                self._hold(reasons, now, mid, target)
                return False
            return self._open(mid, target, frame, ob, session, now, 'operator', inputs,
                              delivery)

    def auto_dispatch(self, mid, target, frame, inputs, *, now, delivery=FIXED):
        """Open one auto mission. Return the hold reasons, or [] when dispatched."""
        with self._transaction(now) as old:
            reasons = self._watch(old, now, inputs, frame)
            auto = self.auto
            if not auto['on']:
                return ['auto_off'] + reasons
            if old and old.phase not in CLOSED:
                reasons.append('active_mission')
            ob = candidate(frame, target, now)
            if ob is not None and self._order(frame) < 0:
                reasons.append('old_frame')
            self._accept(frame, now, target[0])
            reasons += self._unmet(ob, target, inputs.robot_session, inputs, now,
                                   True, delivery)
            reasons += ['conflicting_frame'] * self._conflict(target[0])
            reasons += dispatch.redispatch_unmet(ob, self._closed_ns(target),
                                                 self.settings, now)
            if old and old.phase in CLOSED:
                reasons += [r for r in dispatch.cooldown_unmet(
                    old.last_ns, self.settings, now) if r not in reasons]
            if not mid:
                reasons.append('mission_id')
            if not reasons and not self._open(mid, target, frame, ob, inputs.robot_session,
                                              now, 'auto', inputs, delivery,
                                              auto_seq=auto['seq']):
                reasons.append('duplicate_observation')
            if reasons:
                self._hold(reasons, now, mid, target)
            return reasons

    def resume(self, request_id, operator, frame, inputs, *, now, delivery=None):
        """Operator choice in operator_wait. Return refusal reasons, or [] when reopened.

        delivery=None keeps the mode; fixed_handoff switches to the fixed point. The new
        goal still goes through claim. Ending the mission is handle('cancel').
        Before the load was confirmed a locker mission goes to the locker again.
        With limit_abort_retry, after A aborted a goal to this point only one more resume
        may move the robot there; any later one is refused as abort_retry_used (_abort_retried).
        Cancel and return_unreceived stay available.
        """
        if not request_id or not operator:
            return ['operator_required']
        with self._transaction(now) as m:
            self._watch(m, now, inputs, frame)
            if self._handled(request_id):
                return ['duplicate_request']
            # A return waiting after an emergency stop resumes only with resume_return.
            if (not m or m.phase != 'operator_wait' or m.recovering
                    or m.point == 'base'):
                reasons = ['not_waiting']
            elif self._clock_fault:
                reasons = ['clock_reversed']
            else:
                delivery = delivery or m.delivery
                frame = self._accept(frame, now, m.target[0])
                ob = candidate(frame, m.target, now)
                reasons = self._trip_unmet(m, ob, frame, inputs, now, False, delivery)
                reasons += ['conflicting_frame'] * self._conflict(m.target[0])
                if self.limit_abort_retry and self._abort_retried(m):
                    reasons.insert(0, 'abort_retry_used')
                if delivery not in (m.delivery, FIXED):
                    reasons.append('delivery_mode')
                if ob is not None and time_to_ns(ob.last_seen) <= m.since_ns:
                    reasons.append('old_observation')
                if not self._stopped(m, now):
                    reasons.append('stop_evidence')
            data = {'operator': operator, 'delivery': delivery}
            if reasons:
                self._log('refused', now, {'reasons': reasons, **data}, request_id)
                return reasons
            self._log('resume', now, {**data, 'waited_for': m.reason}, request_id)
            m.next_goal()
            m.reason = ''   # why it waited is over; the log above keeps it
            m.delivery, m.last_ns = delivery, now
            if m.point == 'locker':
                m.locker_seq += 1
            else:
                m.goal_seq += 1
            m.basis.update(inputs=asdict(inputs), resumed_by=operator)
            if ob is not None:   # None: a locker mission whose target is out of view
                m.basis['observation_id'] = ob.observation_id
            self._record('resume', m)
            return []

    def _abort_retried(self, m):
        """
        Whether a move to this point was issued after A had aborted one: retry used up.

        A aborts a goal it cannot finish, e.g. behind a near obstacle, and the next goal
        leads to the same place. Read from the recorded events, so the mission snapshot
        keeps its fields and a restart changes nothing.
        """
        first = self.db.execute(
            "SELECT min(json_extract(snapshot,'$.issued')) FROM events "
            "WHERE event='aborted' AND json_extract(snapshot,'$.mid')=? "
            "AND json_extract(snapshot,'$.point')=?", (m.mid, m.point)).fetchone()[0]
        return first is not None and m.issued > first

    def _stopped(self, m, now):
        # A rejected return must never inherit the handover stop, including on DB replay.
        if m.point == "base" and m.result == "rejected" and m.stop_ns <= m.result_ns:
            return False
        return bool(m.stop_ns) and now - m.stop_ns <= self.freshness

    # C-A9 #8 (A's request of 12-21, user request): a return stopped by A's emergency
    # stop continues on one operator resume. A cancels every Nav2 goal when its emergency
    # stop comes on (PR #58) and never moves again by itself, so C waits for the operator
    # instead of locking. The state names (operator_wait with point base, reasons estop
    # and estop_return) and every rule below are C provisional, not agreed with A or D.
    def estop(self, active, *, now, late_inputs=None):
        """
        Take A's report that its emergency stop is on (active True); else do nothing.

        Marks the issued goal as one an emergency stop has seen (estop_ns, checked when
        its stop is confirmed). A cancels only the goals live when its stop comes on, so a
        goal it accepts just after would drive on after the release; C therefore cancels a
        live goal once itself (C-A9 #3, double safety) and nothing starts by itself later:
        - return (base): the goal is cancelled, the phase kept, so A's canceled still
          leads to the estop wait (estop_return); a return not issued yet waits for the
          operator (reason estop).
        - handover: a live goal, or a follow replacement under way, becomes halting
          (reason estop), which ends in operator_wait instead of a new goal; a further
          handover goal not issued yet waits for the operator; a first goal never
          issued is dropped (cancelled, reason estop: there is no stop evidence to
          resume on, so a new approval is needed).
        - locker: like handover; the wait for the load also becomes operator_wait, so
          neither its timeout nor a late confirmation moves the robot after the release.
        Cancelling and halting phases and locks are kept, except the lock of a return
        whose cancel this report explains (_late_estop). late_inputs, the caller's inputs
        as of this report, serve only that exception: A lost or restarted by them keeps
        the lock even before the next watch sees it. Return the cancel, or None.
        """
        if active is not True or now <= 0:
            return None
        command = None
        with self._transaction(now) as m:
            self._watch(m, now)
            if self._late_estop(m, now, late_inputs):
                return None
            if (not m or m.phase in CLOSED or m.recovering or self._clock_fault
                    or now < m.last_ns):
                return None  # Any other lock stays; the next watch handles a reversal.
            handover, event = m.point != 'base', 'estop'
            seen = m.claim_ns and m.estop_ns < m.claim_ns
            if handover and m.phase in ('sent', 'moving', 'replacing'):
                # replacing: C's cancel is sent already; only the next goal is stopped.
                m.phase, m.reason = 'halting', 'estop'
                m.estop_ns = now
                command = self._cancel_goal(m, now)
            elif seen and (m.live or (m.phase == 'await_stop' and m.result == 'canceled')):
                m.estop_ns = now
                if not handover:
                    command = self._cancel_goal(m, now)
            elif m.phase == 'loading' or (
                    m.phase == 'pending' and (m.issued or not handover)):
                m.wait_operator(now, 'estop')
                event = 'estop_wait'
            elif m.phase == 'pending':
                m.phase, m.reason = 'cancelled', 'estop'
                event = 'estop_dropped'
            else:
                return None
            m.last_ns = now
            self._record(event, m)
        return command

    def _late_estop(self, m, now, inputs=None):
        """
        Turn the lock of a cancelled return into the operator wait: (whether it did).

        A's canceled and the confirmed stop can overtake its emergency stop report. The
        return is locked at once (return_failed), and only the first report within
        LATE_ESTOP_NS of that cancel lifts the lock, once. A cancel C asked for, any other
        result or lock, a missing stop, a restart or loss of A, a restart of C, an operator
        cancel, a storage failure and a clock reversal all keep it. Nothing is sent and
        auto mode stays off; the return continues only with resume_return.
        """
        due, self._estop_due = self._estop_due, ''
        if (not due or not m or now < m.last_ns
                or (m.goal, m.phase, m.recovering, m.reason, m.point, m.result) != (
                    due, 'failed', True, 'return_failed', 'base', 'canceled')
                or not 0 <= now - m.result_ns <= min(LATE_ESTOP_NS, self.freshness)
                or (inputs is not None and dispatch.robot_fault(
                    inputs, m.session, now, self.freshness))):
            return False
        m.estop_ns = m.last_ns = now
        m.recovering = False
        m.wait_operator(now, 'estop_return')
        self._record('estop_late', m)
        return True

    @staticmethod
    def _estop_cancel(m):
        """Whether A's cancel of this return can be the emergency stop's (seen since claim)."""
        return m.point == 'base' and m.result == 'canceled' and m.estop_ns >= m.claim_ns > 0

    def resume_return(self, request_id, operator, inputs, *, now, estop='unknown',
                      estop_since_ns=0):
        """
        Operator resume of a return waiting in operator_wait after an emergency stop.

        estop is A's emergency stop as the caller knows it now: 'released' (since
        estop_since_ns, C's ROS ns), 'active' or 'unknown'. Required: released, A ready
        under the mission's session, and a fresh stop that A reported after the release.
        On success the new return goal (<mission ID>/base/n) is claimed at once and its
        move returned, so nothing waits to start later. Return (reasons, command).
        """
        if not request_id or not operator:
            return ['operator_required'], None
        with self._transaction(now) as m:
            self._watch(m, now, inputs)
            if self._handled(request_id):
                return ['duplicate_request'], None
            if (not m or m.phase != 'operator_wait' or m.recovering
                    or m.point != 'base' or m.live):
                reasons = ['not_waiting']
            elif self._clock_fault:
                reasons = ['clock_reversed']
            else:
                reasons = dispatch.robot_unmet(inputs, m.session, now, self.freshness)
                if estop != 'released':
                    reasons.append('estop_active' if estop == 'active' else 'estop_unknown')
                if not self._stopped(m, now) or (
                        estop == 'released' and m.stop_ns <= estop_since_ns):
                    reasons.append('stop_evidence')
            data = {'operator': operator, 'estop': estop, 'estop_since_ns': estop_since_ns}
            if reasons:
                self._log('refused', now, {'reasons': reasons, **data}, request_id)
                return reasons, None
            data |= {'waited_for': m.reason, 'previous_goal': m.goal if m.claim_ns else ''}
            self._log('resume_return', now, data, request_id)
            m.next_goal()
            m.reason = ''   # why it waited is over; the log above keeps it
            m.return_seq += 1
            m.basis['return_resumed_by'] = operator
            m.phase = 'sent'
            m.claim_ns = m.since_ns = m.last_ns = now
            self._record('resume_return', m)
            return [], Command('move', m.goal, m.session, m.point, goal_seq=m.goal_seq)

    def open_idle_return(self, mid, inputs, *, now, lost, estop_ns=0):
        """
        Open a return to base while no mission is open (P0-6, opt-in by the bridge).

        It is an ordinary mission already on its way back (point base, unreceived, never
        issued a handover), so claim, stop evidence, e-stop, lock and restart rules apply
        unchanged and it ends as unreceived. Refused after a mission that ended as
        cancelled (the operator or an e-stop decided), unless C itself dropped it for the
        lost link, and after an emergency stop seen since the newest mission (estop_ns,
        ROS ns). The caller checks position and standstill. The target is a placeholder
        that no track matches. C provisional (C 임의, 다른 파트 미합의).
        Return refusal reasons, or [] when the base goal may be claimed.
        """
        with self._transaction(now) as m:
            self._watch(m, now, inputs)
            if m and m.phase not in CLOSED:
                reasons = ['active_mission']
            elif self._clock_fault:
                reasons = ['clock_reversed']
            else:
                reasons = dispatch.robot_unmet(inputs, inputs.robot_session, now,
                                               self.freshness)
                if m and m.phase == 'cancelled' and m.reason not in dispatch.ONBOARD_LOST:
                    reasons.append('operator_decides')
                if estop_ns and (not m or estop_ns >= m.last_ns):
                    reasons.append('estop_seen')
            if reasons:
                return reasons
            self._log('idle_return', now, {'mission': mid, 'reason': lost})
            self._record('idle_return', Mission(
                mid, ('onboard_idle', self.run_id, -1), inputs.robot_session,
                point='base', unreceived=True, last_ns=now, mode='operator',
                basis={'idle_return': lost}, reason=lost))
            return []

    def return_unreceived(self, request_id, operator, inputs, *, now):
        """Operator approval in operator_wait to go back without receipt.

        Return refusal reasons, or [] when the base goal may be claimed.
        """
        if not request_id or not operator:
            return ['operator_required']
        with self._transaction(now) as m:
            self._watch(m, now, inputs)
            if self._handled(request_id):
                return ['duplicate_request']
            if (not m or m.phase != 'operator_wait' or m.recovering
                    or m.point == 'base'):
                reasons = ['not_waiting']
            elif self._clock_fault:
                reasons = ['clock_reversed']
            else:
                reasons = dispatch.robot_unmet(inputs, m.session, now, self.freshness)
                if not self._stopped(m, now):
                    reasons.append('stop_evidence')
            if reasons:
                self._log('refused', now, {'reasons': reasons, 'operator': operator}, request_id)
                return reasons
            self._log('return_unreceived', now, {'operator': operator}, request_id)
            m.next_goal()
            m.point, m.unreceived, m.last_ns = 'base', True, now
            if self.return_timeout_ns:
                m.since_ns = now
            self._record('return_unreceived', m)
            return []

    def _load_overdue(self, m, now):
        return now - m.load_started_ns >= self.load_timeout_ns

    def confirm_load(self, request_id, operator, mission_id, inputs, *, now):
        """
        Operator confirmation at the locker that the helmet is on the robot.

        Return (True, '') and open the handover goal, which still goes through claim, or
        (False, reasons joined by commas). Required: this mission waits in loading, less
        than load_timeout_ns, with a fresh stop, A ready and B's input alive. The worker
        need not be in view. No sensor checks the load itself.
        """
        if not request_id or not operator:
            return False, 'operator_required'
        with self._transaction(now) as m:
            self._watch(m, now, inputs)
            if self._handled(request_id):
                return False, 'duplicate_request'
            if not m or m.phase in CLOSED:
                reasons = ['no_open_mission']
            elif mission_id != m.mid:
                reasons = ['other_mission']
            elif self._clock_fault:
                reasons = ['clock_reversed']
            elif m.phase != 'loading' or m.recovering:
                reasons = ['not_loading']
            elif self._load_overdue(m, now):
                reasons = ['load_timeout']  # The next watch sends the robot back.
            else:
                reasons = dispatch.robot_unmet(inputs, m.session, now, self.freshness)
                loss = self._loss(m, inputs, self._frames.get(m.target[0]), now)
                reasons += [loss] * bool(loss)
                if not self._stopped(m, now):
                    reasons.append('stop_evidence')
            data = {'operator': operator, 'mission': mission_id}
            if reasons:
                self._log('refused', now, {'reasons': reasons, **data}, request_id)
                return False, ','.join(reasons)
            self._log('confirm_load', now, data, request_id)
            m.basis['load'] = {
                'operator': operator, 'request_id': request_id, 'confirmed_ns': now,
                'waiting_since_ns': m.load_started_ns, 'stop_ns': m.stop_ns,
                'stop_goal': m.goal}
            m.next_goal()   # before the point changes: it keeps the finished goal's ID
            m.point, m.loaded, m.last_ns = 'handover', True, now
            self._record('confirm_load', m)
            return True, ''

    def reconfirm_target(self, request_id, operator, mission_id, track_id, frame, inputs,
                         *, now):
        """
        Operator statement at the handover point: the worker is now B's track track_id.

        The locker trip takes longer than B keeps a lost track, so the same worker comes
        back under a new ID. C never matches IDs itself. Return (True, '') and wait for the
        receipt of that track, or (False, reasons joined by commas). It moves nothing and
        records no receipt; receive needs a still newer observation of the new track.
        Required: arrived and standing, B alive with the mission's camera and session, and
        track_id is the only confirmed NOT_WORN person of an observation newer than the
        wait, with nobody else in view whose helmet is not confirmed as worn.
        C provisional (C 임의, 다른 파트 미합의).
        """
        if not request_id or not operator:
            return False, 'operator_required'
        if type(track_id) is not int:
            return False, 'track_id'
        with self._transaction(now) as m:
            self._watch(m, now, inputs, frame)
            if self._handled(request_id):
                return False, 'duplicate_request'
            ob = None
            if not m or m.phase in CLOSED:
                reasons = ['no_open_mission']
            elif mission_id != m.mid:
                reasons = ['other_mission']
            elif self._clock_fault:
                reasons = ['clock_reversed']
            elif not (m.locker and m.loaded and m.point == 'handover' and not m.recovering
                      and m.claim_ns and m.result == 'success'
                      and (m.phase == 'receipt' or (m.phase == 'operator_wait'
                                                    and m.reason in TARGET_MISSING))):
                reasons = ['not_at_handover']
            else:
                reasons = dispatch.robot_unmet(inputs, m.session, now, self.freshness)
                if not self._stopped(m, now):
                    reasons.append('stop_evidence')
                camera, limit = m.target[0], self.settings.frame_timeout_ns
                frame = self._accept(frame, now, camera)
                if (inputs.source_ok is not True or inputs.source != m.target[:2]
                        or (limit is not None and now - self._rx_ns[camera] >= limit)):
                    reasons.append('source')
                reasons += ['conflicting_frame'] * self._conflict(camera)
                ob, why = self._only_unworn(frame, m.target, track_id, now)
                if why:
                    reasons.append(why)
                elif time_to_ns(ob.last_seen) <= m.since_ns:
                    reasons.append('old_observation')
            data = {'operator': operator, 'mission': mission_id, 'track_id': track_id}
            if reasons:
                self._log('refused', now, {'reasons': reasons, **data}, request_id)
                return False, ','.join(reasons)
            target = (*m.target[:2], track_id)
            data |= {'previous': m.target, 'target': target,
                     'observation_id': ob.observation_id, 'waited_for': m.reason}
            self._log('reconfirm_target', now, data, request_id)
            m.basis['target_checks'] = m.basis.get('target_checks', []) + [
                {'request_id': request_id, 'confirmed_ns': now, **data}]
            m.target, m.phase, m.reason = target, 'receipt', ''
            m.since_ns = m.last_ns = now   # the receipt needs an observation after this
            self._record('reconfirm_target', m)
            return True, ''

    @staticmethod
    def _only_unworn(frame, target, track_id, now):
        """Return (observation of track_id, '') if nobody else is in question, or (None, why)."""
        if frame is None:
            return None, 'confirmed_state'
        unworn, unclear, previous = [], False, False
        for ob, code in zip(frame.observations, classify_frame(frame, now_ns=now)):
            if code == intake.EXPIRED:
                continue   # gone; one B lost only a moment ago still counts as unclear
            key = (*target[:2], getattr(ob, 'track_id', None))
            previous |= key == target and track_id != target[2]
            helmet = getattr(ob, 'helmet', None)
            if candidate(frame, key, now) is ob and dispatch.helmet_confirmed(ob):
                unworn.append(ob)
            elif not (code == VALID and getattr(helmet, 'state', None) == PPE_WORN
                      and getattr(helmet, 'confirmed_state', None) == PPE_WORN):
                unclear = True
        if unclear or len(unworn) > 1:
            return None, 'ambiguous_target'
        if not unworn:
            return None, 'confirmed_state'
        if unworn[0].track_id != track_id:
            return None, 'track_mismatch'
        return (None, 'previous_target_visible') if previous else (unworn[0], '')

    def close_on_site(self, request_id, operator, evidence, *, stop_confirmed, now,
                      inputs=None, robot_moving=None):
        """Close a locked mission whose result A can no longer report.

        operator and evidence describe the on-site check. It only closes the mission:
        no command is sent. Without a final result it also needs proof that A cannot report
        one: inputs showing A lost or restarted, or the response timeout after the latest
        cancel. robot_moving=True (C's own fresh evidence that the robot moves) refuses it
        whatever the operator confirms; None means C cannot tell.
        Return refusal reasons, or [] when closed.
        """
        if not all(isinstance(v, str) and v.strip() for v in (request_id, operator, evidence)):
            return ['evidence_required']
        with self._transaction(now) as m:
            self._watch(m, now)
            if self._handled(request_id):
                return ['duplicate_request']
            reasons, lost = [], ''
            if not m or m.phase in CLOSED or not locked(m):
                reasons.append('not_locked')
            elif m.live and not m.cancel_sent:
                reasons.append('cancel_required')
            elif m.live:
                limit = self.settings.response_timeout_ns
                if inputs is not None:
                    lost = dispatch.robot_fault(inputs, m.session, now, self.freshness)
                if not lost and limit is not None and (
                        now - (m.cancel_ns or m.since_ns) >= limit):
                    lost = 'response_timeout'
                if not lost:
                    reasons.append('response_timeout_unset' if limit is None
                                   else 'result_pending')
            if self._clock_fault:
                reasons.append('clock_reversed')
            if robot_moving is True:
                # User decision of 12-19 recorded by D (C-D1 #11); the name is a
                # [C proposal] taken from D's example, not agreed.
                reasons.append('robot_moving')
            if stop_confirmed is not True:
                reasons.append('stop_evidence')
            data = {'operator': operator, 'evidence': evidence,
                    'stop_confirmed': stop_confirmed is True, 'robot_moving': robot_moving}
            if reasons:
                self._log('refused', now, {'reasons': reasons, **data}, request_id)
                return reasons
            data |= {'result_known': not m.live, 'result_lost': lost}
            self._log('close_on_site', now, data, request_id)
            m.basis['closed_on_site'] = data
            m.phase, m.recovering, m.last_ns = 'cancelled', False, now
            self._record('close_on_site', m)
            return []

    def _trip_unmet(self, m, ob, frame, inputs, now, auto, delivery):
        """_unmet for the open mission m; a locker trip may have its target out of view."""
        reasons = self._unmet(ob, m.target, m.session, inputs, now, auto, delivery, m)
        if ob is None and self._out_of_view(
                m, follow.check_target(frame, m.target, now_ns=now)):
            reasons = [r for r in reasons if r != 'target']
        return reasons

    def _claim_unmet(self, m, frame, inputs, now):
        """Recheck a mission opened with inputs just before each move but the return."""
        ob = candidate(frame, m.target, now)
        # An operator resume replaces the auto approval of the mission, and so does the
        # confirmed load: an open mission goes on when auto mode goes off meanwhile.
        needs_auto = m.mode == 'auto' and 'resumed_by' not in m.basis and not m.loaded
        reasons = self._trip_unmet(m, ob, frame, inputs, now, needs_auto, m.delivery)
        reasons += ['conflicting_frame'] * self._conflict(m.target[0])
        if inputs is not None:
            fixed = ('handover_point',) if m.delivery == FIXED else ()
            reasons += [name + '_changed' for name in (*fixed, 'map_version')
                        if getattr(inputs, name) != m.basis['inputs'][name]]
            if m.issued:
                loss = self._loss(m, inputs, frame, now)
                if loss:
                    reasons.append(loss)
        auto = self.auto
        # Re-enabling does not revive a mission opened under an earlier switch-on.
        if needs_auto and not (auto['on'] and auto['seq'] == m.basis['auto_seq']):
            reasons.append('auto_off')
        return reasons

    def handle(self, event, goal, session, *, now, stamp=None, ready=False, frame=None,
               inputs=None):
        """Only return a command after committing its claim. Ignore stale goal IDs.

        A mission opened with inputs needs current inputs to claim any move.
        Any event may return a cancel when it reveals a clock reversal.
        """
        if event == 'cancel':
            return self.cancel(goal, now=now).command
        with self._transaction(now) as m:
            self._watch(m, now, inputs, frame if inputs is not None else None)
            if self._clock_fault and m and m.phase not in CLOSED:
                self._late(m, event, goal, session, now, stamp)
                command = self._reverse(m, now)
            else:
                command = self._event(m, event, goal, session, now, stamp, ready, frame, inputs)
        self._clock_fault = False
        return command

    def _event(self, m, event, goal, session, now, stamp, ready, frame, inputs):
        if (not m or m.phase in CLOSED or session != m.session or now < m.last_ns
                or goal not in (m.stop_goals() if event == 'stopped' else {m.goal})):
            self._late(m, event, goal, session, now, stamp)
            return
        # A late stop may arrive before the next supervision tick.
        if not m.recovering and self._pending_stop_expired(m, now):
            self._lock(m, now, 'stop_timeout')
            self._record('lock', m)
        if m.recovering and event not in RESULTS | {'rejected', 'stopped', 'recover'}:
            return
        if event == 'claim' and m.phase == 'pending':
            reasons, checked = [], 'inputs' in m.basis
            if checked and m.point != 'base':
                frame = self._accept(frame, now, m.target[0])
                reasons = self._claim_unmet(m, frame, inputs, now)
            elif m.point != 'base':
                self._accept(frame, now, m.target[0])
                reasons = ['conflicting_frame'] * self._conflict(m.target[0])
            elif m.point == 'base' and (checked or inputs is not None):
                reasons = ['inputs'] if inputs is None else dispatch.robot_unmet(
                    inputs, m.session, now, self.freshness)
            if m.issued and not self._stopped(m, now):
                reasons.append('stop_evidence')
            if reasons:
                self._hold(reasons, now, m.mid, m.target)
                # A first goal or a missing stop may be retried; the rest needs the operator.
                if (checked and m.point != 'base' and m.issued
                        and reasons != ['stop_evidence']):
                    m.wait_operator(now, reasons[0])
                    m.last_ns = now
                    self._record('claim_refused', m)
                return
            if checked and m.point != 'base':
                ready = True
                if m.delivery == FOLLOW:
                    pose, _ = dispatch.plan_follow(
                        candidate(frame, m.target, now), inputs, self.settings)
                    m.pose, m.reference = asdict(pose), inputs.robot_xy
        before = (m.phase, m.recovering)
        command = self._advance(m, event, now, stamp, ready, frame)
        if command is False:
            self._late(m, event, goal, session, now, stamp)
            return
        m.last_ns = now
        if event == 'stopped' and (m.phase, m.recovering) == before:
            self._refresh_stop(m)
        else:
            self._record(event, m)
        if locked(m):
            self._auto_off(['recovery_lock'], now)
        return command

    def _receipt_observation(self, m, frame, now, ready):
        """
        Return (observation, []) that supports a receipt now, or (None, reasons).

        The target must be seen again after the receipt wait began, that is after the
        stop was confirmed; same rule and name (old_observation) as resume. PPE is not
        checked: the worker may already wear the delivered helmet.
        Reason names are [C proposal], not agreed with D (C-D1 #15) or B (C-B1 #4):
        stop_evidence, robot_not_ready, old_observation, and those of follow.check_target
        (target_expired, position_invalid also for a wrong frame_id, target_changed,
        target_lost, input_lost, input_invalid).
        """
        reasons = []
        if not self._stopped(m, now):
            reasons.append('stop_evidence')
        if ready is not True:
            reasons.append('robot_not_ready')
        seen = follow.check_target(frame, m.target, now_ns=now)
        if seen.action is not None:
            return None, reasons + [seen.reason]
        if self._stale_wait and self._stale_wait[0] == (m.goal, m.since_ns):
            return None, reasons + [follow.INPUT_LOST]
        if self._overdue(m, now):
            # The target is back, but only after the grace of its loss ran out and before
            # any look could end the wait: the next watch asks the operator (_sit_out).
            return None, reasons + [follow.TARGET_LOST]
        ob = next(o for o in frame.observations if o.track_id == m.target[2])
        if time_to_ns(ob.last_seen) <= m.since_ns:
            reasons.append('old_observation')
        return (None, reasons) if reasons else (ob, [])

    def _late(self, m, event, goal, session, now, stamp):
        """Keep an ignored A response in the history without touching the mission."""
        if m and event in RESULTS | {'accepted', 'rejected'}:
            self._log('late_result', now, {'event': event, 'goal': goal, 'session': session,
                                           'stamp': stamp, 'current': m.goal})

    def _advance(self, m, event, now, stamp, ready, frame):
        # False means ignored, None means a recorded transition without a command.
        if event == 'recover' and m.recovering:
            # Explicit operator reconciliation. Never continue an interrupted trip.
            if ready is not True or (m.claim_ns and not m.result):
                return False
            if not self._stopped(m, now):
                return False
            m.phase = 'cancelled'
            m.recovering = False
        elif event == 'claim' and m.phase == 'pending':
            if ready is not True:
                return False
            if (m.point != 'base' and not candidate(frame, m.target, now)
                    and not self._out_of_view(
                        m, follow.check_target(frame, m.target, now_ns=now))):
                return False
            m.phase = 'sent'
            m.claim_ns = m.since_ns = now
            m.issued += m.point != 'base'
            return Command('move', m.goal, m.session, m.point,
                           follow.GoalPose(**m.pose) if m.pose else None, m.goal_seq)
        elif event == 'accepted' and m.phase == 'sent':
            m.phase = 'moving'
        elif (event == 'rejected' and not m.result
              and (m.phase in ('sent', 'cancelling', 'halting'))):
            if stamp is not None and not m.claim_ns <= stamp <= now:
                return False
            m.result, m.result_ns, m.since_ns = event, now, now
            if m.phase == 'sent' and not m.recovering:
                if m.point == 'base':
                    m.phase, m.recovering, m.reason = 'failed', True, 'return_failed'
                elif m.issued == 1:
                    m.phase = 'rejected'
                else:
                    m.phase, m.reason = 'halting', 'goal_rejected'
        elif event in RESULTS and m.claim_ns and not m.result:
            if stamp is None or not m.claim_ns <= stamp <= now:
                return False
            # A final result can arrive before the first watchdog tick at the deadline.
            # Record it and require reconciliation. No live action remains to cancel.
            if not m.recovering and self._return_expired(m, now):
                m.phase, m.recovering, m.reason = 'failed', True, 'return_timeout'
                m.stop_ns = 0
            m.result, m.result_ns, m.since_ns = event, stamp, now
            if m.phase not in ENDING and m.reason != 'return_timeout':
                m.phase = 'await_stop'
        elif event == 'stopped' and (m.result or m.phase == 'operator_wait'
                                     or (m.phase == 'pending' and m.issued)
                                     or (m.recovering and not m.claim_ns)):
            if (stamp is None or not max(m.result_ns, m.ended_ns, m.stop_ns) < stamp <= now
                    or now - stamp > self.freshness or stamp < m.last_ns):
                return False
            m.stop_ns = stamp
            if m.recovering or m.phase in ('operator_wait', 'pending', 'receipt',
                                           'loading'):
                return  # Only refreshes the evidence.
            if m.phase == 'cancelling':
                m.phase = 'cancelled'
            elif m.phase == 'replacing':
                m.next_goal()
                m.goal_seq += 1
            elif m.phase == 'halting':
                m.wait_operator(now)
            elif m.result != 'success':
                if m.point != 'base':
                    m.wait_operator(now, 'goal_' + m.result)
                elif self._estop_cancel(m):
                    m.wait_operator(now, 'estop_return')  # C-A9 #8: resume_return
                else:
                    m.phase, m.recovering, m.reason = 'failed', True, 'return_failed'
                    if m.result == 'canceled' and not m.cancel_sent:
                        self._estop_due = m.goal  # its report may be late: _late_estop
            elif m.point == 'handover':
                m.phase, m.since_ns = 'receipt', now
            elif m.point == 'locker':
                m.phase, m.since_ns, m.load_started_ns = 'loading', now, now
            else:
                m.phase = 'unreceived' if m.unreceived else 'completed'
        elif event == 'receive' and m.phase == 'receipt':
            frame = self._accept(frame, now, m.target[0])
            ob, self.receive_refusal = self._receipt_observation(m, frame, now, ready)
            if ob is None:
                return False
            # What the receipt rests on, stored with it in one transaction. The key and
            # its fields are [C proposal], not agreed with D. Times are ROS ns.
            m.basis['receipt'] = {
                'observation_id': ob.observation_id, 'captured_ns': time_to_ns(ob.last_seen),
                'position': [float(getattr(ob.position, a)) for a in ('x', 'y', 'z')],
                'frame_id': frame.header.frame_id, 'stop_ns': m.stop_ns, 'stop_goal': m.goal,
                'waiting_since_ns': m.since_ns, 'received_ns': now}
            m.received = True
            m.next_goal()
            m.point = 'base'
        else:
            return False
