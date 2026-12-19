"""
What C can say about docking, as three separate judgements. Pure: no ROS, no database.

Display and record only (part of T-C-20): nothing here requests, drives or locks a dock
trip; that waits for A's decision (C-A6). Every name, value and rule is a [C proposal],
not agreed with A or D. One judgement never stands in for another: a full battery is no
arrival, and an arrival is no charging.
"""

import math

# arrival
ARRIVED = 'arrived'              # inside A's charging radius and standing still
NOT_ARRIVED = 'not_arrived'
UNSET = 'unset'                  # the charging position or radius is not configured
# contact: RobotStatus has no contact signal, so there is only one answer.
NOT_PROVIDED = 'not_provided_by_a'
# charging
SIM_CHARGING = 'sim_charging'    # A's simulated battery says so right now
UNCONFIRMED = 'unconfirmed'      # no such report: not the same as "not charging"
# arrival and charging: no fresh A status, or no usable position or motion
NO_EVIDENCE = 'no_evidence'

NOTHING = {'arrival': NO_EVIDENCE, 'contact': NOT_PROVIDED, 'charging': NO_EVIDENCE}


def _number(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(value))


def dock_of(point, radius):
    """Return ((x, y, radius) or None when not configured, problem text or '')."""
    missing = [value is None or value == '' or value == [] for value in (point, radius)]
    if not missing[0] and not (isinstance(point, (list, tuple)) and len(point) == 2
                               and all(_number(v) for v in point)):
        return None, f'dock_point must be [x, y] in the map frame, got {point!r}'
    if not missing[1] and not (_number(radius) and radius > 0):
        return None, f'dock_radius_m must be a positive number, got {radius!r}'
    return (None if any(missing) else (*point, radius)), ''


def judge(*, fresh, charging, robot_xy, moving, dock, simulated):
    """
    Return {'arrival', 'contact', 'charging'}.

    fresh: A's status is recent. charging, robot_xy: its values (None: unknown). moving:
    C's own motion judgement (None: cannot tell). dock: (x, y, radius) or None.
    simulated: A's battery is the simulated one; a charging report of a real robot has
    no agreed meaning yet and stays unconfirmed.
    """
    if fresh is not True:
        return dict(NOTHING)
    arrival = UNSET
    if dock is not None:
        arrival = NO_EVIDENCE
        if robot_xy is not None:
            inside = math.dist(robot_xy, dock[:2]) <= dock[2]
            if not inside or moving is True:
                arrival = NOT_ARRIVED
            elif moving is False:
                arrival = ARRIVED
    return {'arrival': arrival, 'contact': NOT_PROVIDED,
            'charging': SIM_CHARGING if charging is True and simulated is True
            else UNCONFIRMED}
