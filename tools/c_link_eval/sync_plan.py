"""Motorless synchronisation rehearsal. All outputs are simulation requests.

The caller supplies fresh observations from one isolated simulation and applies
A's independent safety filter. No autonomous dispatch or hardware interface.
"""
# CCTV·출동 판단을 빼고 PC Gazebo와 Pi 계산이 기한 안에 맞물리는지만 보려고 동작 순서를 고정했다.
# 순서: 정지 확인, 0.06 m/s 직진 0.24 m, 정지, 좌회전·정지·우회전(0.2 rad/s, 1.6초), 가상 비상정지 유지.
# 여기서 나가는 것은 속도 요청뿐이고 허용 여부는 A 안전 판단이 정한다. 기한 초과(기본 250 ms, mock·lifted 350 ms), 미정지, 거리 오차는 fault로 끝나며 다시 시작하지 않는다.
import math

from hil_receiver import LEASE, LIMIT, ZERO

TRIAL_LEASE = .350  # Sync 01 only. Independent A freshness checks remain in force.

# Same profile as hil_gazebo with both directions and an intervening stop.
MOTION = {'forward': (.06, 0., 0.), 'left': (0., 0., .2), 'right': (0., 0., -.2)}


def _number(value):
    return type(value) in (float, int) and math.isfinite(value)


def _velocity(values):
    return (isinstance(values, (tuple, list)) and len(values) == 3
            and all(_number(v) and abs(v) <= bound for v, bound in zip(values, LIMIT)))


class Plan:
    """One run. A fault or a completed stop cannot restart the rehearsal."""

    def __init__(self, *, driver=None):
        if driver not in (None, 'mock', 'lifted'):
            raise ValueError('unknown HIL driver')
        self.lease = TRIAL_LEASE if driver else LEASE
        self.phase = 'ready'
        self.fault = ''
        self.done = False
        self.estop = False
        self.last = None
        self.moved = False
        self.held = 0

    def _result(self):
        return dict(phase=self.phase, cmd=MOTION.get(self.phase, ZERO),
                    estop=self.estop, done=self.done)

    def _abort(self, why):
        self.phase, self.fault, self.done = 'fault', why, True
        return self._result()

    def _enter(self, phase, now):
        self.phase, self.since = phase, now
        self.held, self.moved = 0, False
        self.estop = phase == 'estop'

    def step(self, now, odom_x, odom_velocity_tuple, safe_tuple, reason_int, battery_fraction):
        if self.done:
            return self._result()
        odom, safe, reason = odom_velocity_tuple, safe_tuple, reason_int
        if not _number(now) or (self.last is not None and not 0 < now-self.last < self.lease):
            return self._abort('clock_or_lease')
        if not _number(odom_x) or not _velocity(odom) or not _velocity(safe):
            return self._abort('invalid_motion')
        if not _number(battery_fraction) or not 0.2 <= battery_fraction <= 1.:
            return self._abort('battery')
        if type(reason) is not int or (reason != 0 and not (self.estop and reason == 2)):
            return self._abort('safety_' + str(reason))
        if self.last is None:
            self.started = self.since = now
            self.origin = odom_x
        self.last = now
        if now-self.started > 35.:
            return self._abort('timeout')

        age = now - self.since
        still = not any(safe) and max(map(abs, odom)) < .002
        if self.phase == 'ready':
            if not still:
                return self._abort('not_stationary')
            if age >= .6:
                self.origin = odom_x
                self._enter('forward', now)
        elif self.phase == 'forward':
            self.moved |= safe[0] > 0 and odom[0] > .002
            if odom_x - self.origin >= .24:
                if not self.moved or odom_x - self.origin > .27:
                    return self._abort('forward_distance')
                self._enter('stop', now)
        elif self.phase in ('left', 'right'):
            sign = 1 if self.phase == 'left' else -1
            self.moved |= sign*safe[2] > 0 and sign*odom[2] > .002
            if age >= 1.6:
                if not self.moved:
                    return self._abort('turn_not_observed')
                self._enter('stop_left' if self.phase == 'left' else 'estop', now)
        else:
            # HIL requires four stationary observations after the settling interval.
            if age > .5:
                if not still or reason != (2 if self.estop else 0):
                    return self._abort('stop_not_held')
                self.held += 1
            if self.estop:
                self.done = age >= 2.5 and self.held >= 4
            elif age >= 1.2 and self.held >= 4:
                if self.phase == 'stop' and not .24 <= odom_x-self.origin <= .27:
                    return self._abort('forward_distance')
                self._enter('left' if self.phase == 'stop' else 'right', now)
        return self._result()
