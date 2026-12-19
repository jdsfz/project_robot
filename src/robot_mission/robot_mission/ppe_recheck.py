"""
Helmet recheck after the receipt: pure judgement, no ROS, no database.

It is separate from the observation the receipt itself was based on and never changes
the mission or the receipt. The result names, the table ppe_rechecks and the rules here
are [C proposal], not agreed with B or D.
"""

from . import follow
from .observation_intake import (
    EXPIRED, INVALID_POSITION, PPE_NOT_WORN, PPE_WORN, TEMPORARILY_LOST, time_to_ns)

# [C proposal], not agreed with D.
WORN = 'worn'            # helmet confirmed
NOT_WORN = 'not_worn'    # no helmet confirmed
UNKNOWN = 'unknown'      # not confirmed either way


def judge(frame, target, *, now_ns, after_ns):
    """
    Return (result, observation), or None when the frame says nothing about target.

    Only an observation of the same camera, session and track captured after after_ns
    (the receipt) counts. WORN and NOT_WORN need B's state and confirmed_state to agree;
    anything else, a lost or an expired track included, is UNKNOWN. An invalid position
    does not matter: the helmet is judged, not the place.
    """
    seen = follow.check_target(frame, target, now_ns=now_ns)
    if seen.action == follow.KEEP or (seen.action is not None and seen.detail not in (
            INVALID_POSITION, TEMPORARILY_LOST, EXPIRED)):
        return None
    ob = next(o for o in frame.observations if o.track_id == target[2])
    if time_to_ns(ob.last_seen) <= after_ns:
        return None
    if seen.detail not in (TEMPORARILY_LOST, EXPIRED):
        states = (ob.helmet.state, getattr(ob.helmet, 'confirmed_state', None))
        if states == (PPE_WORN, PPE_WORN):
            return WORN, ob
        if states == (PPE_NOT_WORN, PPE_NOT_WORN):
            return NOT_WORN, ob
    return UNKNOWN, ob
