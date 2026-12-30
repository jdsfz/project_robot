"""Wall-clock supervision of Gazebo telemetry, independent of ROS timers."""
import math

from hil_receiver import LIMIT, ZERO


class Gate:
    def __init__(self):
        self.seen = {}
        self.stamps = {}
        self.reason = 0
        self.safe = self.odom = ZERO
        self.fault = ''
        self.rate = 0.
        self.anchor = None

    def update(self, name, now, stamp=None):
        if stamp is not None:
            old = self.stamps.get(name, -1)
            if stamp < old or not math.isfinite(stamp):
                self.fault = 'rewind_' + name
                return
            if old == stamp:
                return
            self.stamps[name] = stamp
            if name == 'clock':
                if self.anchor is None:
                    self.anchor = now, stamp
                dt = now - self.anchor[0]
                if dt >= .2:
                    self.rate = min(1., (stamp - self.anchor[1]) / dt)
                    self.anchor = now, stamp
        self.seen[name] = now

    def stale(self, now):
        for key, ttl in [('clock', .25), ('odom', .25), ('safe', .25), ('reason', .25),
                         ('image', .8), ('info', .8), ('scan', .8), ('map', 8.)]:
            if now - self.seen.get(key, -math.inf) > ttl:
                return 'stale_' + key
        return ''

    def target(self, now, active):
        if self.fault:
            return ZERO
        missing = self.stale(now)
        if missing:
            if active:
                self.fault = missing
            return ZERO
        if self.reason:
            if active or self.reason == 2:
                self.fault = 'safety_' + str(self.reason)
            return ZERO
        if not active:
            return ZERO
        for values in (self.safe, self.odom):
            if any(not math.isfinite(v) or abs(v) > b for v, b in zip(values, LIMIT)):
                self.fault = 'invalid_velocity'
                return ZERO
        # No catch-up after stopping. Suppress lateral drift and opposite motion.
        return tuple(math.copysign(min(abs(v), abs(s))*self.rate, s)
                     if v*s > 0 and abs(v) > .001 else 0.
                     for v, s in zip(self.odom, self.safe))
