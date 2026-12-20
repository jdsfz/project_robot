"""
What a refused or waiting dispatch rested on. Pure, no ROS imports, decides nothing.

The operator answer keeps its general code (no_valid_candidate, confirmed_state,
ambiguous_target); causes() names why, from the same observation_intake decisions the
selection uses. The cause names are C provisional, not agreed with B or D.
"""

from . import observation_intake as oi
from .dispatch import helmet_confirmed

SOURCE_SILENT = oi.SilenceMonitor.SILENT    # B stopped publishing
NO_FRAME = 'no_frame'                       # B never published in this run
TRACK_EXPIRED = 'track_expired'             # B's own track state; 'expired' is valid_until
DUPLICATE_TRACK = 'duplicate_track'
NOT_IN_SCOPE = 'helmet_not_in_scope'
UNCONFIRMED = 'helmet_unconfirmed'
HELMET = {oi.PPE_WORN: 'helmet_worn', oi.PPE_UNKNOWN: 'helmet_unknown'}
USABLE = 'usable'
# One decision for the whole frame; every other decision is per observation.
FRAME_DECISIONS = {
    oi.NO_TARGET, oi.STALE, oi.DISCONNECTED, oi.SOURCE_INVALID_STATUS,
    oi.SOURCE_UNKNOWN_STATUS, oi.INVALID_SOURCE_ID, oi.INVALID_STAMP, oi.FUTURE_STAMP,
    oi.WRONG_FRAME, oi.UNEXPECTED_OBSERVATIONS, oi.MALFORMED_FRAME}
MAX_OBSERVATIONS = 16   # observations kept per record, C internal
MAX_TEXT = 256


def _plain(value):
    """Return value if it is a short JSON scalar, else a bounded text of it."""
    if value is None or isinstance(value, (bool, int)):
        return value
    return str(value)[:MAX_TEXT]


def _cause(ob, code, tracks):
    if code == oi.EXPIRED and getattr(ob, 'track_state', None) == oi.TRACK_EXPIRED:
        return TRACK_EXPIRED
    if code != oi.VALID:
        return code
    if tracks.count(ob.track_id) > 1:
        return DUPLICATE_TRACK
    if ob.helmet.state in HELMET:
        return HELMET[ob.helmet.state]
    if ob.helmet.reason == 'not_in_scope':
        return NOT_IN_SCOPE
    return USABLE if helmet_confirmed(ob) else UNCONFIRMED


def describe(frame, received_ns, now, timeout_ns):
    """
    Return (causes, data): sorted cause names, and the input with its times.

    received_ns is C's ROS time at the arrival of the frame. All times are ns on the ROS
    clock; None where B gave none.
    """
    if frame is None:
        return [NO_FRAME], None
    decisions = oi.classify_frame(frame, now_ns=now)
    silent = now - received_ns >= timeout_ns
    data = {'camera_id': _plain(getattr(frame, 'camera_id', None)),
            'session_id': _plain(getattr(frame, 'session_id', None)),
            'source_status': _plain(getattr(frame, 'source_status', None)),
            'frame_id': _plain(getattr(getattr(frame, 'header', None), 'frame_id', None)),
            'captured_ns': oi.time_to_ns(getattr(getattr(frame, 'header', None), 'stamp',
                                                 None)),
            'received_ns': received_ns}
    if decisions[0] in FRAME_DECISIONS:
        causes = [decisions[0]]
    else:
        observations = list(frame.observations)
        tracks = [getattr(ob, 'track_id', None) for ob in observations]
        causes = [_cause(ob, code, tracks) for ob, code in zip(observations, decisions)]
        data['count'] = len(observations)
        data['observations'] = [{
            'track_id': _plain(getattr(ob, 'track_id', None)),
            'observation_id': _plain(getattr(ob, 'observation_id', None)),
            'cause': cause,
            'last_seen_ns': oi.time_to_ns(getattr(ob, 'last_seen', None)),
            'valid_until_ns': oi.time_to_ns(getattr(ob, 'valid_until', None))}
            for ob, cause in list(zip(observations, causes))[:MAX_OBSERVATIONS]]
    causes += [SOURCE_SILENT] * silent
    return sorted(set(causes) - {USABLE}), data
