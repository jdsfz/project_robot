"""
TCP link between the D operator console and the C mission node. No ROS imports.

C proposal, not agreed with D (C-D1.6). The user chose TCP for D <-> C (2026-12-18);
every name, field, code and value here is C's proposal from
docs/parts/C_임무_운영_통합/협업요청.md C-D1.6 and may change when D answers.

Wire format: one JSON object per line, UTF-8, ending with a newline, at most
MAX_LINE bytes. Every message carries v (PROTOCOL_VERSION), type and sent_ms (wall
clock, UTC milliseconds). Unknown fields are ignored.

  C -> D  hello, c_reply, a_result, state, holds, error
  D -> C  request, ping

Three parts, so that the protocol can be tested without sockets:

- Protocol: parsing, validation, the request_id table (a resent request gets its
  first answers again, never a second execution) and message building. Pure. Console
  also keeps the answers in the mission DB, so this holds across a restart of C.
- d_state(): C's mission_state dict to the D snapshot field names (C-D1.6 5-6).
- Server: the listening socket and one request connection, in its own thread. It
  only moves lines: complete lines and connection events go to inbox, messages to
  send come from outbox. Mission decisions never run on this thread.

No authentication or encryption: listen on 127.0.0.1 unless the test network needs
otherwise (C-D1.6 11).
"""

from collections import deque
import json
import queue
import select
import socket
import sqlite3
import threading
import time

from .dock_evidence import NO_EVIDENCE, NOT_PROVIDED

# Everything below is C provisional, not agreed with D (C-D1.6).
PROTOCOL_VERSION = 1
MAX_LINE = 64 * 1024            # bytes per line, newline excluded
STATE_PERIOD_SEC = 1.0          # state is also C's heartbeat to D
IDLE_TIMEOUT_SEC = 5.0          # no line from D for this long closes the connection
KEEP_REQUESTS = 256             # request_id answers kept in memory; the DB keeps all
SERVER_NAME = 'robot_mission'
MAX_PENDING_LINES = 100         # lines waiting for the executor; more closes the connection
REQUESTS_PER_TICK = 5           # lines handled per 0.1 s timer tick, so A supervision keeps
#                                 its pace whatever D sends
# request_id, mission_id, hold_id, operator, robot_id from D. The bridge allows A's IDs
# 256 characters (mission_bridge.MAX_ID_CHARS); C's own mission and hold IDs are shorter.
MAX_ID_CHARS = 128
MAX_REASON_CHARS = 512          # args.reason (free text)
RESTART_PAUSE_SEC = 0.2         # pause after an error in the server loop

# error codes
BAD_FRAME = 'bad_frame'
VERSION = 'version'
UNKNOWN_TYPE = 'unknown_type'
UNKNOWN_KIND = 'unknown_kind'
MISSING_FIELD = 'missing_field'
BUSY = 'busy'
REQUEST_ID_REUSED = 'request_id_reused'
OVERLOAD = 'overload'           # more pending lines than MAX_PENDING_LINES: disconnected

# c_reply reasons added by the link itself (besides the bridge's reason codes)
NOT_IMPLEMENTED_REASON = 'not_implemented'
MISSION_MISMATCH = 'mission_mismatch'
SHUTTING_DOWN = 'shutting_down'
HOLD_MISMATCH = 'hold_mismatch'     # approve named a hold that is not open any more
# C stopped while this request was running: it may or may not have taken effect
OUTCOME_UNKNOWN = 'outcome_unknown'
STORAGE_FAILURE = 'storage_failure'     # same code as the bridge's
# a_result detail when A's answer never came
NO_A_RESULT = 'no_a_result'

# Request kinds. C runs the first group with the same MissionBridge calls as the
# /mission_demo services; the second group has no C path yet.
KINDS = ('approve', 'cancel', 'pickup', 'return_unreceived', 'resume', 'recover',
         'close_on_site', 'auto_on', 'auto_off')
NOT_IMPLEMENTED = ('manual_handover', 'dock_retry')
# Locker stop (mock and Gazebo option sim_locker_enabled): the operator loaded the helmet.
# Pilot of C's proposal in 협업요청 "confirm_load", C 임의, D 미합의. While the option is
# off this kind is unknown and every message is as before.
CONFIRM_LOAD = 'confirm_load'
# Same option: the operator names the new track ID of the worker at the handover point after
# B gave them another one. Only over C's test topic (Console.on_local), unknown over TCP,
# so D's messages do not change. C 임의, 다른 파트 미합의.
RECONFIRM_TARGET = 'reconfirm_target'
LOCAL_KINDS = (CONFIRM_LOAD, RECONFIRM_TARGET)
# d_requests note: which way a request came in.
TCP_NOTE = 'D TCP request, C-D1.6 C proposal'
LOCAL_NOTE = 'C operator tool over the test topic, not from D'
# Kinds that are not about the open mission: mission_id is not compared (C-D1.2).
GLOBAL_KINDS = ('approve', 'auto_on', 'auto_off')
# Kinds whose result A confirms (a_result); the others end with c_reply (C-D1.6 4).
A_GOAL_KINDS = ('approve', 'resume', 'return_unreceived')   # A accepts the new goal
A_CANCEL_KINDS = ('cancel',)                                # A ends the canceled goal
# Kinds that only take motion away. Trouble with the stored answers never blocks them;
# every other kind is refused then, so it cannot run twice.
SAFE_KINDS = ('cancel', 'auto_off')

# Accepted args per kind; reason is free text for every kind (C-D1.6 3).
ARGS = {'close_on_site': ('on_site_confirmed', 'reason'),
        RECONFIRM_TARGET: ('track_id', 'reason')}

# C phase (and point) -> D state name (C-D1.6 6).
_HANDOVER_STATES = {
    'pending': 'PREPARING', 'sent': 'NAVIGATING', 'moving': 'NAVIGATING',
    'replacing': 'NAVIGATING', 'await_stop': 'CONFIRMING_STOP',
}
_STATES = {
    'idle': 'IDLE', 'receipt': 'WAITING_FOR_PICKUP', 'operator_wait': 'OPERATOR_WAIT',
    'loading': 'WAITING_FOR_LOAD',      # locker option only, C 임의, D 미합의
    'halting': 'CANCELING', 'cancelling': 'CANCELING', 'cancelled': 'CANCELED',
    'completed': 'SUCCEEDED', 'unreceived': 'UNRECEIVED', 'rejected': 'FAILED',
    'failed': 'FAILED',
}
_DELIVERY = {'fixed_handoff': 'fixed', 'follow_target': 'follow'}


def wall_ms():
    """Return the wall clock in UTC milliseconds."""
    return int(time.time() * 1000)


def public_state(phase, point='handover'):
    """Return the D state name of a C phase; 'UNKNOWN' for a phase C-D1.6 lacks."""
    if point == 'base' and phase in ('pending', 'sent', 'moving', 'await_stop'):
        return 'RETURNING'
    if phase in _HANDOVER_STATES:
        return _HANDOVER_STATES[phase]
    return _STATES.get(phase, 'UNKNOWN')


def reasons_of(message):
    """
    Reason codes from a MissionBridge answer text.

    'refused: a,b phase=x' -> ['a', 'b']; 'active_mission' -> ['active_mission'];
    'storage_failure: ...' -> ['storage_failure'].
    """
    text = message[len('refused:'):] if message.startswith('refused:') else message
    out = []
    for part in text.split(','):
        code = part.strip().split(' ')[0].split(':')[0] if part.strip() else ''
        if code:
            out.append(code)
    return out or ['refused']


def change_key(c):
    """
    Return what counts as a change of the mission state, as text.

    Time fields (every key ending in _ns) count only as present or not: a stop
    evidence refreshed every 0.1 s or a moving clock is not a change, so the state
    goes out on a real change and otherwise once per period.
    """
    return json.dumps({k: (bool(v) if k.endswith('_ns') else v) for k, v in c.items()},
                      sort_keys=True)


class WallClock:
    """
    ROS time to wall-clock ms through one fixed offset, so one ROS time is one ms.

    The offset is re-anchored only when it drifts more than REANCHOR_MS (a clock jump,
    or sim time running at another speed). C provisional, not agreed with D (C-D1.6 7).
    """

    REANCHOR_MS = 1000

    def __init__(self):
        self.offset_ms = None

    def anchor(self, ros_now_ns, now_ms):
        offset = now_ms - ros_now_ns // 1_000_000
        if self.offset_ms is None or abs(offset - self.offset_ms) > self.REANCHOR_MS:
            self.offset_ms = offset
        return self.offset_ms


def _ms(event_ns, offset_ms):
    """Wall-clock ms of a ROS-clock event; 0 stays 0 (no event). Approximate in sim."""
    if not event_ns:
        return 0
    return event_ns // 1_000_000 + offset_ms


ESTOP_VALUES = ('active', 'released', 'unknown')   # MissionBridge.estop_state


def d_state(c, *, goal_pose=None, sent_ms=None, offset_ms=None, ms_of=None):
    """
    Map C's mission state to the D snapshot fields (C-D1.6 5).

    c is MissionBridge.mission_state() plus env and stop_source. goal_pose(point)
    returns (x, y, yaw, frame) or None.
    """
    sent_ms = wall_ms() if sent_ms is None else sent_ms
    now = c.get('stamp_ns', 0)
    if offset_ms is None:
        offset_ms = sent_ms - now // 1_000_000
    if ms_of is None:
        def ms_of(name, event_ns):
            return _ms(event_ns, offset_ms)
    has = bool(c.get('mission_id'))
    phase = c.get('phase', 'idle')
    point = c.get('point', 'handover')
    goal = None
    if has and c.get('goal'):
        pose = goal_pose(point) if goal_pose else None
        x, y, yaw, frame = pose if pose else (None, None, None, 'map')
        goal = {'goal_id': c['goal'], 'x': x, 'y': y, 'yaw': yaw, 'frame': frame}
    reason = c.get('reason', '')
    target = c.get('target')
    vetoes = list(dict.fromkeys(code for code in (
        c.get('onboard_return'), c.get('onboard_block')) if code))
    out = {
        'ros_now_ns': now,
        # D snapshot names (mission_link.py snapshot)
        'mission_id': c.get('mission_id', ''),
        'state': public_state(phase, point),
        'auto_mode': bool(c.get('auto_on', False)),
        'target_key': '/'.join(str(v) for v in target) if target else '',
        'ppe': 'helmet' if has else None,   # C dispatches for a missing helmet only
        'delivery_mode': _DELIVERY.get(c.get('delivery'), c.get('delivery')) if has else None,
        # Existing D clients show this field even before an operator tries approval.
        # Keep 'reason' for the mission and 'auto_hold_reasons' for automatic dispatch.
        'hold_reason': vetoes[0] if vetoes else '',
        'hold_reasons': vetoes,
        'assigned_robot': None,     # C has no robot IDs (C-D1.2 #16)
        'candidates': None,
        'goal': goal,
        # C additions
        'phase': phase, 'point': point if has else '',
        'recovering': bool(c.get('recovering', False)), 'reason': reason,
        'goal_seq': c.get('goal_seq', 0), 'dispatch_mode': c.get('mode', ''),
        'observation_id': c.get('observation_id', ''),
        'a_result': c.get('a_result', ''),
        # Wall-clock ms of A's last goal result (0: none yet).
        'a_result_ms': ms_of('a_result', c.get('a_result_ns', 0)),
        # Wall-clock ms of the LATEST refresh of the stop evidence (C's stop_ns), not
        # the first moment the robot stopped: it grows while the evidence is renewed
        # (mock A about every 0.1 s, C's /odom judgement outside mock). 0: no evidence.
        'stop_ms': ms_of('stop', c.get('stop_ns', 0)),
        'stop_source': c.get('stop_source', ''),
        'cancel_sent': bool(c.get('cancel_sent', False)),
        'received': bool(c.get('received', False)),
        'unreceived': bool(c.get('unreceived', False)),
        # [C proposal], not agreed with D: helmet seen after the receipt ('', 'unknown',
        # 'worn', 'not_worn'); 'ppe' above keeps D's meaning. a_session_changed: A
        # restarted during this mission.
        'ppe_recheck': c.get('ppe_recheck', ''),
        'ppe_recheck_ms': ms_of('ppe_recheck', c.get('ppe_recheck_ns', 0)),
        'a_session_changed': bool(c.get('a_session_changed', False)),
        # [C proposal], not agreed with A or D: three separate dock judgements, see
        # dock_evidence. Simulated charging only; contact is not provided by A.
        'dock_arrival': c.get('dock_arrival', NO_EVIDENCE),
        'dock_contact': c.get('dock_contact', NOT_PROVIDED),
        'dock_charging': c.get('dock_charging', NO_EVIDENCE),
        'closed_on_site': bool(c.get('closed_on_site', False)),
        # [C proposal], asked for by D on 12-20: true if C itself saw the robot still at the
        # on-site close, false if only the operator confirmed it, null if not closed so.
        'close_stop_checked': c.get('close_stop_checked'),
        'a_ready': bool(c.get('a_ready', False)), 'a_session': c.get('a_session', ''),
        'storage_alarm': c.get('storage_alarm', ''),
        # Why auto mode is off ('default_off', 'operator_off', 'restart', 'source_lost'...),
        # and why it waits while on ([C proposal], not agreed with D).
        'auto_off_reasons': c.get('auto_off_reasons', []),
        'auto_hold_reasons': c.get('auto_hold_reasons', []),
        'env': c.get('env', ''),
    }
    # Optional diagnostics on the existing v1 state. None means no fresh decision.
    for key in ('onboard_return', 'onboard_block', 'onboard_hold', 'onboard_reasons',
                'onboard_decision', 'battery_mode'):
        if key in c:
            out[key] = c[key]
    # Locker option, C 임의, D 미합의: absent while it is off. The deadline is load_started_ms
    # plus load_timeout_ms on C's ROS clock, so in a slow simulation it comes later than the
    # wall clock says.
    if c.get('locker_enabled'):
        out |= {'locker_enabled': True, 'loaded': bool(c.get('loaded', False)),
                'load_started_ms': ms_of('load_started', c.get('load_started_ns', 0)),
                'load_timeout_ms': c.get('load_timeout_ns', 0) // 1_000_000}
    # C's emergency stop judgement (D asked 12-21, read by D since 5601a73 #75 as state.estop):
    # [C proposal], not agreed with A. Absent from c (e.g. storage failure): left out, so D
    # shows 'not provided'. Any value other than the three is sent as 'unknown', never as
    # 'released'.
    if 'estop' in c:
        value = c['estop']
        out['estop'] = value if isinstance(value, str) and value in ESTOP_VALUES else 'unknown'
    return out


def hold_item(hold, since_ms):
    """
    Map a MissionBridge hold to the item fields of D's mock (mission_link.py holds).

    [C proposal], not agreed with D. mission_id is empty: C gives an ID only when the
    approval opens the mission. since is wall-clock seconds, as in D's mock.
    """
    return {'hold_id': hold['hold_id'], 'mission_id': '',
            'target_key': '/'.join(str(v) for v in hold['target']), 'ppe': 'helmet',
            'reason': hold['reason'], 'reason_text': '자동 출동 꺼짐, 운영자 승인 대기',
            'candidates': None, 'robot_id': None, 'since': since_ms / 1000,
            'source': SERVER_NAME}


class Protocol:
    """Line parsing, validation, the request_id table and message building. Pure."""

    def __init__(self, *, env, run_id, clock_ms=wall_ms, keep=KEEP_REQUESTS, locker=False):
        self.env, self.run_id, self.clock_ms, self.keep = env, run_id, clock_ms, keep
        self.kinds = KINDS + NOT_IMPLEMENTED + ((CONFIRM_LOAD,) if locker else ())
        self.local_kinds = LOCAL_KINDS if locker else ()
        # request_id -> {'key', 'c_reply', 'a_result'}; insertion order = age
        self.requests = {}

    # ---------------------------------------------------------- building
    def message(self, type_, **fields):
        return {'v': PROTOCOL_VERSION, 'type': type_, 'sent_ms': self.clock_ms(), **fields}

    def hello(self):
        return self.message('hello', server=SERVER_NAME, env=self.env, run_id=self.run_id,
                            note='C proposal, not agreed with D (C-D1.6)')

    def error(self, code, detail, request_id=None):
        fields = {'code': code, 'detail': detail}
        if request_id is not None:
            fields['request_id'] = request_id
        return self.message('error', **fields)

    def holds(self, items=()):
        return self.message('holds', items=list(items), implemented=True)

    def state(self, snapshot):
        return self.message('state', **snapshot)

    @staticmethod
    def encode(msg):
        # A lone surrogate has no UTF-8 form; backslashreplace turns it into its valid
        # JSON escape, so nothing D or B sent can stop a message to D.
        return (json.dumps(msg, separators=(',', ':'), ensure_ascii=False)
                + '\n').encode('utf-8', 'backslashreplace')

    # ----------------------------------------------------------- parsing
    def parse(self, line, local=False):
        """
        Check one received line (bytes, newline stripped); local: from C's test topic.

        Return (message, None) for a valid request or ping, else (None, error message).
        """
        if len(line) > MAX_LINE:
            return None, self.error(BAD_FRAME, f'line longer than {MAX_LINE} bytes')
        try:
            msg = json.loads(line.decode('utf-8'))
        except (UnicodeDecodeError, ValueError, RecursionError):
            return None, self.error(BAD_FRAME, 'not a UTF-8 JSON line')
        if not isinstance(msg, dict):
            return None, self.error(BAD_FRAME, 'not a JSON object')
        rid = msg.get('request_id')
        # Echoed in errors only if usable.
        rid = rid if (isinstance(rid, str) and len(rid) <= MAX_ID_CHARS
                      and rid.isprintable()) else None
        for name in ('v', 'type'):
            if name not in msg:
                return None, self.error(MISSING_FIELD, f'{name} missing', rid)
        if msg['v'] != PROTOCOL_VERSION or type(msg['v']) is not int:
            return None, self.error(VERSION, f'v {msg["v"]!r} is not {PROTOCOL_VERSION}', rid)
        if msg['type'] == 'ping':
            return msg, None
        if msg['type'] != 'request':
            return None, self.error(UNKNOWN_TYPE, f'type {msg["type"]!r} is not accepted '
                                                  'from D (request, ping)', rid)
        for name in ('request_id', 'kind'):
            if not isinstance(msg.get(name), str) or not msg[name]:
                return None, self.error(MISSING_FIELD, f'{name} must be a non-empty string',
                                        rid)
        if msg['kind'] not in (self.local_kinds if local else self.kinds):
            return None, self.error(UNKNOWN_KIND, f'kind {msg["kind"]!r}', rid)
        if len(msg['request_id']) > MAX_ID_CHARS:
            return None, self.error(MISSING_FIELD, f'request_id longer than {MAX_ID_CHARS} '
                                                   'characters')
        # These go to the log and the DB: same rule as for A's IDs (parse_status). The
        # answer keeps the code missing_field, like every other unusable field.
        if not msg['request_id'].isprintable():
            return None, self.error(MISSING_FIELD, 'request_id has control or other '
                                                   'non-printable characters')
        for name in ('mission_id', 'hold_id', 'operator', 'robot_id'):
            if msg.get(name) is not None and not isinstance(msg[name], str):
                return None, self.error(MISSING_FIELD, f'{name} must be a string or null',
                                        rid)
            if len(msg.get(name) or '') > MAX_ID_CHARS:
                return None, self.error(MISSING_FIELD, f'{name} longer than {MAX_ID_CHARS} '
                                                       'characters', rid)
            # operator is a name a person typed (tabs, wide or zero-width spaces): it must
            # never stop a cancel, so it is taken as it is and only escaped in the log.
            if name != 'operator' and not (msg.get(name) or '').isprintable():
                return None, self.error(MISSING_FIELD, f'{name} has control or other '
                                                       'non-printable characters', rid)
        if msg['kind'] in LOCAL_KINDS and not msg.get('mission_id'):
            return None, self.error(MISSING_FIELD, f'{msg["kind"]} needs mission_id', rid)
        args = msg.get('args')
        if args is not None and not isinstance(args, dict):
            return None, self.error(MISSING_FIELD, 'args must be an object', rid)
        allowed = ARGS.get(msg['kind'], ('reason',))
        unknown = sorted(set(args or {}) - set(allowed))
        if unknown:
            # Refused, not ignored: a misspelt confirmation must never pass.
            return None, self.error(MISSING_FIELD, f'args {unknown} not accepted for '
                                                   f'{msg["kind"]} (accepted: {list(allowed)})',
                                    rid)
        # Free text an operator may type over several lines, so its characters are not
        # checked. It is neither logged nor stored; a log line would escape it (one_line).
        reason = (args or {}).get('reason')
        if reason is not None and (not isinstance(reason, str)
                                   or len(reason) > MAX_REASON_CHARS):
            return None, self.error(MISSING_FIELD, 'args.reason must be text of at most '
                                                   f'{MAX_REASON_CHARS} characters', rid)
        if msg['kind'] == 'close_on_site' and not isinstance(
                (args or {}).get('on_site_confirmed'), bool):
            return None, self.error(MISSING_FIELD, 'close_on_site needs args.'
                                                   'on_site_confirmed true or false', rid)
        if msg['kind'] == RECONFIRM_TARGET:
            track = (args or {}).get('track_id')
            if type(track) is not int or track < 0:
                return None, self.error(MISSING_FIELD, 'reconfirm_target needs args.track_id, '
                                                       'an integer >= 0', rid)
        return msg, None

    # ------------------------------------------------------ request table
    @staticmethod
    def key(msg):
        """Return what makes two requests with one request_id the same request."""
        return json.dumps([msg['kind'], msg.get('mission_id') or '', msg.get('hold_id') or '',
                           msg.get('robot_id') or '', msg.get('args') or {}],
                          sort_keys=True)

    def seen(self, msg):
        """
        Return None for a new request_id, else the messages to send for a resend.

        A resend gets the first c_reply (and a_result, if any) again. Another request
        under a used request_id gets error request_id_reused.
        """
        entry = self.requests.get(msg['request_id'])
        if entry is None:
            return None
        if entry['key'] != self.key(msg):
            return [self.reused(msg)]
        return [m for m in (entry['c_reply'], entry['a_result']) if m is not None]

    def reused(self, msg):
        return self.error(REQUEST_ID_REUSED, 'request_id already used for another request',
                          msg['request_id'])

    def restore(self, msg, stored):
        """
        Take a stored request back into the table; seen() then answers the resend.

        msg must be that same request (equal key), not another one under its ID.
        """
        if stored['c_reply'] is None:
            self.reply(msg, False, [OUTCOME_UNKNOWN], '',
                       'C stopped while this request was running; check the mission state '
                       'and send a new request if needed')
            return
        self._keep(msg['request_id'], {k: stored[k] for k in ('key', 'c_reply', 'a_result')})

    def _keep(self, request_id, entry):
        self.requests[request_id] = entry
        while len(self.requests) > self.keep:
            self.requests.pop(next(iter(self.requests)))

    def reply(self, msg, accepted, reasons, mission_id, detail='', a_expected=False):
        """
        Record and return the c_reply of a new request.

        a_expected ([C proposal], asked for by D on 12-20) tells whether an a_result
        follows; never after a refusal.
        """
        reasons = [] if accepted else list(reasons)
        out = self.message('c_reply', request_id=msg['request_id'], kind=msg['kind'],
                           accepted=bool(accepted), reasons=reasons,
                           reason=','.join(reasons), mission_id=mission_id or '',
                           detail=detail, a_expected=bool(accepted and a_expected))
        self._keep(msg['request_id'], {'key': self.key(msg), 'c_reply': out,
                                       'a_result': None})
        return out

    def a_result(self, request_id, ok, detail, goal_id='', **extra):
        """Record and return the a_result of an accepted request (once)."""
        entry = self.requests.get(request_id)
        out = self.message('a_result', request_id=request_id, ok=bool(ok), detail=detail,
                           goal_id=goal_id, **extra)
        if entry is not None:
            if entry['a_result'] is not None:
                return None
            entry['a_result'] = out
        return out


class Server:
    """
    Listening socket and the single request connection, served by one thread.

    The thread only frames lines and calls nothing of the owner but wake. Events for the owner (the
    ROS executor thread) go to the deque inbox, oldest first:
    ('connected', cid), ('line', cid, bytes, received monotonic ns), ('oversize', cid),
    ('closed', cid, why), ('log', None, level, text). wake, if the owner sets it, is
    called from this thread when events arrive: once until the owner calls woken(), so
    a burst is one wake-up (the node triggers a ROS guard condition with it). Lines
    waiting there are capped at MAX_PENDING_LINES: beyond that the connection gets
    error overload and is closed, so a flooding console costs neither memory nor
    executor time. send(cid, message) queues a
    message for that connection; a message for a closed connection is dropped.
    error(code, detail) builds an error message when it is sent, so its sent_ms is
    the sending time. on_up() and on_down(), if given, are called from this thread the
    moment the request connection is accepted or lost (not for one refused as busy, nor
    for close()); they must be quick and thread safe. The disconnect policy (d_outage)
    uses them instead of the queued events, which wait for the executor.
    """

    POLL_SEC = 0.05

    def __init__(self, host, port, *, encode, error, idle_timeout=IDLE_TIMEOUT_SEC,
                 max_pending=MAX_PENDING_LINES, on_up=None, on_down=None):
        """Bind and listen now; raise OSError if the address cannot be used."""
        self.encode, self.error = encode, error
        # Set before the thread starts, so that no first connection is missed.
        self.on_up, self.on_down = on_up or (lambda: None), on_down or (lambda: None)
        self.idle_timeout, self.max_pending = idle_timeout, max_pending
        self.listener = socket.create_server((host, port))
        self.listener.setblocking(False)
        self.address = self.listener.getsockname()[:2]
        # deque: append and popleft are atomic, and the owner may peek at inbox[0].
        self.inbox, self.outbox = deque(), queue.Queue()
        self.client, self.cid, self._next = None, 0, 0
        self._buffer, self._dropping, self._last_rx = b'', False, 0.0
        self._out = b''      # bytes queued for the client, sent without blocking
        self.max_out = 4 * 1024 * 1024
        self.errors = 0      # errors caught in the server loop since start
        self.wake = None     # owner's callable, see the class docstring
        self._woke = False   # wake called and not yet acknowledged by woken()
        # Wakes this thread's select when the owner queues a message, so a reply goes
        # out at once instead of after the POLL_SEC wait. One byte per burst.
        self._wake_r, self._wake_w = socket.socketpair()
        self._wake_r.setblocking(False)
        self._wake_w.setblocking(False)
        self._kicked = False
        self._stop = threading.Event()
        self.thread = None
        self.start()

    @property
    def alive(self):
        return self.thread is not None and self.thread.is_alive()

    @property
    def connected(self):
        return self.client is not None

    def _waiting(self, cid):
        """Lines of connection cid not yet taken by the owner."""
        # list(deque) runs in C without releasing the GIL, so the owner's popleft
        # cannot interleave with this copy.
        return sum(1 for event in list(self.inbox) if event[0] == 'line' and event[1] == cid)

    def live(self, cid):
        """Whether connection cid is the open one."""
        return self.client is not None and self.cid == cid

    def start(self):
        """Start (or restart) the server thread on the same listening socket."""
        if self.alive or self._stop.is_set():
            return False
        self.thread = threading.Thread(target=self._run, name='d_link', daemon=True)
        self.thread.start()
        return True

    def log(self, level, text):
        """Hand a log line to the owner; this thread never calls a logger."""
        self._put(('log', None, level, text))

    def _put(self, event):
        """Queue an event for the owner and wake it, once per burst."""
        self.inbox.append(event)
        wake = self.wake
        if wake is not None and not self._woke:
            self._woke = True
            try:
                wake()
            except Exception:  # noqa: B902 - a dead executor must not stop serving
                self.errors += 1   # the owner's timer still drains the inbox

    def woken(self):
        """Owner: acknowledge the wake-up before draining, so a later event wakes again."""
        self._woke = False

    def send(self, cid, msg):
        """Queue a message for connection cid; dropped if that connection is gone."""
        self.outbox.put((cid, msg))
        if not self._kicked:
            self._kicked = True
            try:
                self._wake_w.send(b'\0')
            except OSError:      # full (a wake-up is pending anyway) or closed
                pass

    def close(self, timeout=0.3, flush_sec=0.0):
        """
        Stop the thread and close every socket within about timeout + flush_sec.

        With flush_sec, messages already queued (shutting_down answers) are sent first
        for at most that long, without blocking.
        """
        self._stop.set()
        if self.thread is not None:
            self.thread.join(timeout)
        if flush_sec > 0 and self.client is not None and not self.alive:
            self._flush()
            end = time.monotonic() + flush_sec
            while self.client is not None and self._out and time.monotonic() < end:
                try:
                    select.select([], [self.client], [], max(0.0, end - time.monotonic()))
                except (OSError, ValueError):
                    break
                self._write()
        self._close_client('server closing', report=False)
        for sock in (self.listener, self._wake_r, self._wake_w):
            try:
                sock.close()
            except OSError:
                pass

    # ------------------------------------------------------------ thread
    def _run(self):
        while not self._stop.is_set():
            try:
                self._once()
            except Exception as error:  # noqa: B902 - keep serving, report, slow down
                self.errors += 1
                self.log('error', f'D link: server loop error #{self.errors}: {error!r}')
                self._stop.wait(RESTART_PAUSE_SEC)

    def _once(self):
        self._flush()
        watch = [self.listener, self._wake_r] + ([self.client] if self.client else [])
        writing = [self.client] if self.client is not None and self._out else []
        try:
            readable, writable, _ = select.select(watch, writing, [], self.POLL_SEC)
        except (OSError, ValueError) as error:
            self.errors += 1
            self.log('error', f'D link: select failed: {error!r}')
            self._stop.wait(RESTART_PAUSE_SEC)   # a repeating error must not spin
            return
        if self._wake_r in readable:
            try:
                while self._wake_r.recv(4096):
                    pass
            except (BlockingIOError, OSError):
                pass
            self._kicked = False     # before the flush: a later send kicks again
            self._flush()
            if self.client is not None and self._out:
                self._write()        # non-blocking; the rest waits for writable
        if self.listener in readable:
            self._accept()
        if self.client is not None and self.client in readable:
            self._receive()
        if self.client is not None and self.client in writable:
            self._write()
        if (self.client is not None
                and time.monotonic() - self._last_rx > self.idle_timeout):
            self._close_client(f'nothing received for {self.idle_timeout} s')

    def _say(self, conn, code, detail):
        """Send one error line without blocking (best effort)."""
        try:
            conn.send(self.encode(self.error(code, detail)))
        except OSError:
            pass

    def _accept(self):
        try:
            conn, peer = self.listener.accept()
        except OSError:
            return
        if self.client is not None:
            conn.setblocking(False)
            self._say(conn, BUSY, 'another console holds the request connection')
            conn.close()
            self.log('warn', f'D link: second connection from {peer} refused (busy)')
            return
        conn.setblocking(False)
        self.on_up()     # before any event of this connection reaches the owner
        self._next += 1
        self.client, self.cid = conn, self._next
        self._buffer, self._dropping, self._last_rx = b'', False, time.monotonic()
        self._out = b''
        self.log('info', f'D link: console connected from {peer[0]}:{peer[1]} '
                         f'connection={self.cid}')
        self._put(('connected', self.cid))

    def _receive(self):
        try:
            data = self.client.recv(65536)
        except BlockingIOError:
            return
        except OSError as error:
            self._close_client(f'receive failed: {error}')
            return
        if not data:
            self._close_client('closed by the console')
            return
        self._last_rx = time.monotonic()
        self._buffer += data
        while self.client is not None:
            end = self._buffer.find(b'\n')
            if end < 0:
                if len(self._buffer) > MAX_LINE:
                    if not self._dropping:
                        self._put(('oversize', self.cid))
                    self._dropping, self._buffer = True, b''
                return
            line, self._buffer = self._buffer[:end], self._buffer[end + 1:]
            if self._dropping:       # the tail of an oversize line
                self._dropping = False
                continue
            line = line.rstrip(b'\r')
            if len(line) > MAX_LINE:
                self._put(('oversize', self.cid))
            elif line.strip():
                if self._waiting(self.cid) >= self.max_pending:
                    self._say(self.client, OVERLOAD, f'more than {self.max_pending} lines '
                                                     'waiting; connection closed')
                    self._close_client(f'overload: more than {self.max_pending} lines '
                                       'waiting')
                    return
                self._put(('line', self.cid, line, time.monotonic_ns()))

    def _flush(self):
        while True:
            try:
                cid, msg = self.outbox.get_nowait()
            except queue.Empty:
                return
            if self.client is None or cid != self.cid:
                continue
            self._out += self.encode(msg)
            if len(self._out) > self.max_out:
                # A console that stops reading must not grow memory without bound.
                self._close_client(f'console not reading ({len(self._out)} bytes queued)')
                return

    def _write(self):
        try:
            sent = self.client.send(self._out)
        except BlockingIOError:
            return
        except OSError as error:
            self._close_client(f'send failed: {error}')
            return
        self._out = self._out[sent:]

    def _close_client(self, why, report=True):
        if self.client is None:
            return
        try:
            self.client.close()
        except OSError:
            pass
        cid, self.client, self._out = self.cid, None, b''
        self._buffer, self._dropping = b'', False
        if report:
            self.on_down()
            self.log('info', f'D link: connection={cid} closed ({why})')
            self._put(('closed', cid, why))


class Perf:
    """
    Interval maxima in ms for the node's performance topic; None when nothing was seen.

    tick_ms: one 0.1 s timer callback; tick_gap_ms: between two of its starts;
    tcp_queue_ms: from the server thread receiving a request line to the executor
    starting it; tcp_process_ms: running it until its answer is queued for sending
    (not the network round trip). Names and meaning: C provisional, internal.
    """

    NAMES = ('tick_ms', 'tick_gap_ms', 'tcp_queue_ms', 'tcp_process_ms')

    def __init__(self):
        """Start with no samples."""
        self._max = dict.fromkeys(self.NAMES)

    def sample(self, name, ns):
        """Keep ns (as ms) if it is the largest of name in this period."""
        ms = ns / 1e6
        if self._max[name] is None or ms > self._max[name]:
            self._max[name] = ms

    def take(self):
        """Return the maxima since the last take, rounded to 0.001 ms, and start anew."""
        out = {k: None if v is None else round(v, 3) for k, v in self._max.items()}
        self._max = dict.fromkeys(self.NAMES)
        return out


class Console:
    """
    The D link's work on the ROS executor thread: requests, a_result and state.

    bridge is the MissionBridge. Requests run through its operator calls, the same
    ones the /mission_demo services use, so both paths share one decision. snapshot()
    returns the mission_state dict (with env and stop_source); goal_pose(point)
    returns (x, y, yaw, frame) or None. send(cid, message) hands a message to the
    server.
    """

    WATCH_SEC = 60.0     # an a_result not seen by then is no longer awaited
    A_EVENTS = ('accepted', 'rejected', 'success', 'aborted', 'canceled')

    def __init__(self, bridge, protocol, send, *, snapshot, goal_pose=None, log=None,
                 clock=time.monotonic, perf=None):
        self.bridge, self.protocol, self.send = bridge, protocol, send
        self.perf = perf     # a Perf, or None
        self.snapshot, self.goal_pose = snapshot, goal_pose
        self.log = log or (lambda level, text: None)
        self.clock = clock
        self.cid = None
        self.shutting_down = False   # set by the owner before its shutdown cleanup
        self.watches = {}    # request_id -> (what, goal_id, mission_id, seq, since)
        self._sent_state, self._state_at = None, None
        self._sent_holds, self._holds_at = None, None
        self.wall = WallClock()
        self._fixed = {}     # field -> (event ns, ms): one event keeps its first ms

    def _event_ms(self, name, event_ns, offset_ms):
        """Wall ms of a past event, converted once: a later re-anchor does not move it."""
        if not event_ns:
            return 0
        known = self._fixed.get(name)
        if known is None or known[0] != event_ns:
            known = self._fixed[name] = (event_ns, _ms(event_ns, offset_ms))
        return known[1]

    def drain(self, inbox, now, mono, after_line=None, max_lines=REQUESTS_PER_TICK,
              live=None, before=None):
        """
        Handle what the server queued, oldest first, at most max_lines lines per call.

        Other events (connect, close, log) are cheap and handled as they come; a line
        beyond the limit waits for the next call. after_line() runs after each line
        (the node sends the moves the request produced). live(cid) tells whether a
        connection is still open: a line of a closed one (cut off for overload, or
        gone) is dropped unrun and does not count. before() runs before each connect and
        each line that is handled: the node saves an owed auto-off there, so an auto_on
        sent after a late reconnect is judged after it, never undone by it.
        """
        lines = 0
        while inbox:
            event = inbox[0]
            if event[0] == 'line':
                if live is not None and not live(event[1]):
                    inbox.popleft()
                    continue
                if lines >= max_lines:
                    break
                lines += 1
            inbox.popleft()
            if before is not None and event[0] in ('connected', 'line'):
                before()
            start = time.monotonic_ns()
            if self.perf is not None and event[0] == 'line' and len(event) > 3:
                self.perf.sample('tcp_queue_ms', start - event[3])
            self.on_event(event, now, mono)
            if event[0] == 'line':
                if after_line is not None:
                    after_line()
                if self.perf is not None:
                    self.perf.sample('tcp_process_ms', time.monotonic_ns() - start)
        return lines

    # --------------------------------------------------------- server events
    def on_event(self, event, now, mono):
        kind, cid = event[0], event[1]
        if kind == 'log':
            self.log(event[2], event[3])
        elif kind == 'connected':
            self.cid = cid
            self._send(self.protocol.hello())
            self.publish_state(now, mono, force=True)
        elif kind == 'closed':
            if cid == self.cid:
                self.cid = None
        elif cid != self.cid:
            return
        elif kind == 'oversize':
            self._send(self.protocol.error(BAD_FRAME, f'line longer than {MAX_LINE} bytes'))
        elif kind == 'line':
            for msg in self.on_line(event[2], now, mono):
                self._send(msg)

    def _send(self, msg):
        if self.cid is not None and msg is not None:
            self.send(self.cid, msg)

    # --------------------------------------------------------------- requests
    def on_line(self, line, now, mono):
        """Return the messages that answer one received line."""
        msg, error = self.protocol.parse(line)
        if error is not None:
            return [error]
        if msg['type'] == 'ping':
            return []
        again = self.protocol.seen(msg)
        if again is not None:
            return again
        return self._stored(msg, now, mono) or [self._run(msg, now, mono)]

    def on_local(self, line, now, mono):
        """
        Answer one LOCAL_KINDS line that did not come over TCP (C's test topic).

        D holds the only request connection, so C's operator tool needs another way in.
        Same checks, request_id table and DB record as over TCP. No a_result: it would go
        to D, which never sent the request. C 임의, 다른 파트 미합의.
        """
        msg, error = self.protocol.parse(line, local=True)
        if error is not None:
            return [error]
        if msg['type'] == 'ping':
            return []
        return (self.protocol.seen(msg) or self._stored(msg, now, mono, local=True)
                or [self._run(msg, now, mono, local=True)])

    def _stored(self, msg, now, mono, local=False):
        """
        Answer a request_id this run does not remember from the mission DB, else None.

        Nothing runs again, with one exception on the safe side: an accepted cancel of
        the open mission is handed to the bridge once more, which repeats the stop request
        only while that goal is still live (a cancel may be lost in a restart of C).
        """
        rid, kind = msg['request_id'], msg['kind']
        try:
            stored = self.bridge.stored_request(rid)
        except (sqlite3.Error, ValueError) as error:
            self.log('error', f'D link: stored answer of {rid} unreadable: {error}')
            if kind in SAFE_KINDS:
                return None
            reply = self.protocol.reply(msg, False, [STORAGE_FAILURE], '',
                                        'not run: cannot tell whether it ran before')
            self.protocol.requests.pop(rid)     # a resend reads the DB again
            self._audit(msg, reply, now, store=False, local=local)
            return [reply]
        if stored is None:
            return None
        if stored['key'] != self.protocol.key(msg):
            # Not remembered: the resend of the original must still come through here, for
            # its outcome_unknown, its a_result watch or its repeated cancel.
            return [self.protocol.reused(msg)]
        self.protocol.restore(msg, stored)
        out = self.protocol.seen(msg)
        if out[0]['type'] != 'c_reply' or not out[0]['accepted']:
            return out
        self.log('info', f'D link: request {rid} kind={kind} answered from the DB, not run')
        if stored['watch'] and stored['a_result'] is None:
            self.watches.setdefault(rid, (*stored['watch'], self.clock()))
        if kind == 'cancel':
            current = self.snapshot(now, mono)
            if current.get('open') and current.get('mission_id') == msg.get('mission_id'):
                self._call(kind, msg, now, mono, rid, self._operator(msg))
        return out

    @staticmethod
    def _operator(msg):
        """Operator name, or None if blank (e.g. one full-width space) or not given."""
        operator = msg.get('operator') or ''
        return operator if operator.strip() else None

    def _run(self, msg, now, mono, local=False):
        kind, rid = msg['kind'], msg['request_id']
        operator = self._operator(msg)
        if self.shutting_down:
            # Never a false accept: nothing runs once the node is shutting down.
            reply = self.protocol.reply(msg, False, [SHUTTING_DOWN], '',
                                        'C mission node is shutting down')
            self._audit(msg, reply, now, local=local)
            return reply
        if kind in NOT_IMPLEMENTED:
            reply = self.protocol.reply(msg, False, [NOT_IMPLEMENTED_REASON], '',
                                        f'{kind} has no C path yet')
            self._audit(msg, reply, now, local=local)
            return reply
        current = self.snapshot(now, mono)
        mid = current.get('mission_id', '') if current.get('open') else ''
        if kind not in GLOBAL_KINDS and (msg.get('mission_id') or '') != mid:
            reply = self.protocol.reply(
                msg, False, [MISSION_MISMATCH], mid,
                f'request for mission {msg.get("mission_id") or "(none)"!r}, open mission '
                f'{mid or "(none)"!r}')
            self._audit(msg, reply, now, local=local)
            return reply
        if kind == 'approve' and msg.get('hold_id') and not self.bridge.hold_known(
                msg['hold_id'], now, mono):
            # The operator approved a target that is not the waiting one any more.
            reply = self.protocol.reply(msg, False, [HOLD_MISMATCH], mid,
                                        f'hold {msg["hold_id"]!r} is not open')
            self._audit(msg, reply, now, local=local)
            return reply
        if kind not in SAFE_KINDS:
            # Committed before it runs: if C dies half way, a resend is not run again.
            try:
                self.bridge.begin_request(now, rid, self.protocol.key(msg))
            except sqlite3.Error as error:
                self.log('error', f'D link: request {rid} not recorded, not run: {error}')
                reply = self.protocol.reply(msg, False, [STORAGE_FAILURE], mid,
                                            'not run: the request cannot be recorded')
                self._audit(msg, reply, now, store=False, local=local)
                return reply
        seq = self.bridge.last_event_seq()
        ok, detail = self._call(kind, msg, now, mono, rid, operator)
        after = self.snapshot(now, mono)
        mission = after.get('mission_id', '')
        # Watch the exact goal, so a late result of an earlier goal is not credited.
        watch = None
        if ok and kind in A_GOAL_KINDS and after.get('goal'):
            watch = ('goal', after['goal'], mission, seq)
        elif (ok and kind == CONFIRM_LOAD and not local and after.get('phase') == 'sent'
              and after.get('goal') != current.get('goal')):
            # Still 'pending' (a condition is missing): no goal to watch yet.
            watch = ('goal', after['goal'], mission, seq)
        elif (ok and kind in A_CANCEL_KINDS and detail in ('requested', 'repeated')
              and current.get('goal') and not current.get('a_result')):
            # With a_result set A has ended the goal already: no further answer comes.
            watch = ('cancel', current['goal'], mid, seq)
        reply = self.protocol.reply(msg, ok, reasons_of(detail), mission, detail,
                                    a_expected=watch is not None)
        self._audit(msg, reply, now, watch, local=local)
        if watch:
            self.watches[rid] = (*watch, self.clock())
        return reply

    def _call(self, kind, msg, now, mono, rid, operator):
        who = {'request_id': rid, 'operator': operator}
        b = self.bridge
        if kind == CONFIRM_LOAD:
            return b.confirm_load(rid, operator or '', msg['mission_id'], now, mono)
        if kind == RECONFIRM_TARGET:
            return b.reconfirm_target(rid, operator or '', msg['mission_id'],
                                      msg['args']['track_id'], now, mono)
        if kind == 'approve':
            return b.approve(now, mono, **who)
        if kind == 'cancel':
            return b.cancel(now, mono, **who)
        if kind == 'pickup':
            return b.receive(now, mono, **who)
        if kind == 'return_unreceived':
            return b.return_unreceived(now, mono, **who)
        if kind == 'resume':
            return b.resume(now, mono, **who)
        if kind == 'recover':
            return b.recover(now, mono, **who)
        if kind == 'auto_on':
            return b.auto_on(now, mono, **who)
        if kind == 'auto_off':
            return b.auto_off(now, mono, **who)
        args = msg.get('args') or {}
        # args.on_site_confirmed (C-D1.6 4); parse already required a bool.
        confirmed = args.get('on_site_confirmed') is True
        return b.close_on_site(confirmed, now, mono, **who)

    def _audit(self, msg, reply, now, watch=None, store=True, local=False):
        """
        Record the request for the audit trail and, with store, its answer for resends.

        A refused cancel is not stored: after a restart it is judged again, so a cancel
        refused as shutting_down is never lost.
        """
        if store and (reply['accepted'] or msg['kind'] != 'cancel'):
            try:
                self.bridge.store_reply(now, msg['request_id'], self.protocol.key(msg),
                                        reply, watch)
            except sqlite3.Error as error:
                self.log('error', f'D link: answer of {msg["request_id"]} not stored: {error}')
        self.bridge.audit(now, msg['request_id'], {
            'kind': msg['kind'], 'operator': msg.get('operator') or '',
            'mission_id': msg.get('mission_id') or '', 'hold_id': msg.get('hold_id') or '',
            'robot_id': msg.get('robot_id'), 'accepted': reply['accepted'],
            'reasons': reply['reasons'], 'note': LOCAL_NOTE if local else TCP_NOTE})

    # ---------------------------------------------------------- a_result, state
    def step(self, now, mono, state=None):
        """
        Send due a_result messages and the periodic or changed state.

        state, if given, is (snapshot(now, mono), change_key of it) already taken by the
        owner in this tick, so the mission state is read once for ROS and D.
        """
        self._check_watches(now, mono, state)
        self.publish_state(now, mono, state=state)

    def _check_watches(self, now, mono, state=None):
        if not self.watches:
            return
        start = min(w[3] for w in self.watches.values())
        events = [e for e in self.bridge.events_since(start) if e[1] in self.A_EVENTS]
        current = None
        for rid, (what, goal, mid, seq, since) in list(self.watches.items()):
            found = next((e for e in events if e[0] > seq and e[3] == goal
                          and (e[1] in ('accepted', 'rejected') if what == 'goal'
                               else e[1] != 'accepted')), None)
            if found is None:
                # D must not wait forever: say so when the mission closed without A's
                # answer (close_on_site, recover...) or after WATCH_SEC.
                if current is None:
                    current = state[0] if state else self.snapshot(now, mono)
                closed = not current.get('open') or current.get('mission_id') != mid
                late = self.clock() - since > self.WATCH_SEC
                if closed or late:
                    del self.watches[rid]
                    cause = 'mission_closed' if closed else 'timeout'
                    self._send_a_result(rid, False, NO_A_RESULT, goal, cause=cause)
                continue
            del self.watches[rid]
            event = found[1]
            if what == 'goal':
                ok, detail = event == 'accepted', f'goal_{event}'
            else:
                ok = event == 'canceled'
                detail = 'cancel_accepted' if ok else f'goal_ended_{event}'
            self._send_a_result(rid, ok, detail, goal)

    def _send_a_result(self, rid, ok, detail, goal, **extra):
        """Record an a_result in memory and in the DB, then send it."""
        out = self.protocol.a_result(rid, ok, detail, goal, **extra)
        if out is None:
            return
        try:
            self.bridge.store_a_result(rid, out)
        except sqlite3.Error as error:
            self.log('error', f'D link: a_result of {rid} not stored: {error}')
        self._send(out)

    def publish_state(self, now, mono, force=False, state=None):
        """Send state and holds, each on a real change and otherwise once per period."""
        t = self.clock()
        c, key = state if state else (None, None)
        if c is None:
            c = self.snapshot(now, mono)
            key = change_key(c)
        if (force or key != self._sent_state or self._state_at is None
                or t - self._state_at >= STATE_PERIOD_SEC):
            self._sent_state, self._state_at = key, t
            sent = wall_ms()
            offset = self.wall.anchor(c.get('stamp_ns', 0), sent)
            self._send(self.protocol.state(d_state(
                c, goal_pose=self.goal_pose, sent_ms=sent, offset_ms=offset,
                ms_of=lambda name, ns: self._event_ms(name, ns, offset))))
        items = self.bridge.holds(now, mono)
        offset = self.wall.anchor(c.get('stamp_ns', 0), wall_ms()) if items else 0
        holds = self.protocol.holds(
            hold_item(h, self._event_ms('hold', h['since_ns'], offset)) for h in items)
        key = json.dumps(holds['items'], sort_keys=True)
        if (force or key != self._sent_holds or self._holds_at is None
                or t - self._holds_at >= STATE_PERIOD_SEC):
            self._sent_holds, self._holds_at = key, t
            self._send(holds)
