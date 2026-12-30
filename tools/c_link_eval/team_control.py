"""C-side handover policy for a trusted connection manager, without a network API.

The adapter authenticates a team member and binds each connection to the returned
opaque session object. Never accept member identity or session objects from JSON.
Run all transitions on the same event loop. An epoch identifies one command owner.
"""
from dataclasses import dataclass


@dataclass(frozen=True, eq=False)
class Session:
    member: str
    device: str


class TeamControl:
    def __init__(self):
        self._connected = set()
        self._requests = set()
        self._owner = None
        self._epoch = 0

    @property
    def owner(self):
        return self._owner

    @property
    def epoch(self):
        return self._epoch

    def connected(self, *, member, device, verified):
        if verified is not True or not member or not device:
            raise PermissionError('Authenticated team connection required')
        session = Session(member, device)
        self._connected.add(session)
        return session

    def _assign(self, session):
        self._epoch += 1
        self._requests.clear()
        self._owner = session

    def request(self, session, epoch):
        """Explicit operator action only. Pending requests do not survive a role change."""
        if session not in self._connected or epoch != self._epoch:
            return False
        if self._owner is None:
            self._assign(session)
        elif session is not self._owner:
            self._requests.add(session)
        return True

    def requested(self, session):
        return session in self._requests

    def may_command(self, session, epoch):
        return session is not None and session is self._owner and epoch == self._epoch

    def handover(self, actor, target, epoch):
        if not self.may_command(actor, epoch) or target not in self._requests:
            return False
        self._assign(target)
        return True

    def release(self, actor, epoch):
        if not self.may_command(actor, epoch):
            return False
        self._assign(None)
        return True

    def disconnected(self, session):
        self._connected.discard(session)
        self._requests.discard(session)
        if session is not None and session is self._owner:
            self._assign(None)


class ControlChannel:
    """C-D5 candidate. Only a trusted adapter can supply the connection identity.

    Call handle on the event loop that writes to the existing guarded mission
    channel. Do not queue commands across changes of ownership or reconnects.
    This module opens no listeners and cannot grant remote mission approval.
    """
    def __init__(self, send_to_mission):
        self.control = TeamControl()
        self.send_to_mission = send_to_mission
        self.sessions = {}
        self.pending = {}

    def attach(self, *, member, device, verified):
        from uuid import uuid4
        session = self.control.connected(member=member, device=device, verified=verified)
        sid = uuid4().hex
        self.sessions[sid] = session
        return sid

    def detach(self, sid):
        session = self.sessions.pop(sid, None)
        if session is not None:
            self.control.disconnected(session)

    def state(self, sid):
        if sid not in self.sessions:
            raise PermissionError('Disconnected session')
        owner = self.control.owner
        return dict(type='team_state', session=sid, epoch=self.control.epoch,
                    owner=next((k for k, v in self.sessions.items() if v is owner), None),
                    requests=[dict(session=k, member=v.member, device=v.device)
                              for k, v in self.sessions.items() if self.control.requested(v)])

    def handle(self, sid, message):
        session = self.sessions.get(sid)
        if not session or not isinstance(message, dict):
            return 'invalid_session'
        epoch = message.get('epoch')
        if type(epoch) is not int or epoch != self.control.epoch or message.get('session') != sid:
            return 'stale_control'
        if message.get('type') == 'team_control':
            operation = message.get('op')
            if operation == 'request':
                ok = self.control.request(session, epoch)
            elif operation == 'release':
                ok = self.control.release(session, epoch)
            elif operation == 'handover' and isinstance(message.get('target'), str):
                target = self.sessions.get(message['target'])
                ok = self.control.handover(session, target, epoch)
            else:
                return 'invalid_operation'
            return 'updated' if ok else 'refused'
        if not self.control.may_command(session, epoch):
            return 'read_only'
        # Keep the original D request intact. The mission protocol validates it
        # and still applies its own remote restrictions and safety checks.
        request = message.get('request')
        if (message.get('type') != 'team_command' or not isinstance(request, dict)
                or request.get('type') != 'request'):
            return 'invalid_request'
        rid = request.get('request_id')
        if not isinstance(rid, str) or not rid:
            return 'invalid_request'
        if rid in self.pending:
            return 'already_pending'
        self.pending[rid] = sid
        try:
            self.send_to_mission(dict(request))
        except Exception:
            # Delivery may have happened. Never replay or reassign this reply.
            return 'delivery_unknown'
        return 'submitted'

    def recipient(self, reply):
        """Only the originating connected session receives command results."""
        kind = reply.get('type')
        rid = reply.get('request_id')
        if kind not in ('error', 'c_reply', 'a_result') or not isinstance(rid, str):
            return None
        sid = self.pending.get(rid)
        if kind != 'c_reply' or reply.get('a_expected') is not True:
            self.pending.pop(rid, None)
        return sid if sid in self.sessions else None
