"""One classroom rack bypass. Gazebo only, no A driver or mission endpoint."""
# 선반 우회는 출동 임무가 아니라 Sync 01의 Gazebo 전용 갈래다. Pi 도메인 154에서 A 출력 없이만 돌고 --a-input과 함께 쓸 수 없다.
# 라이다로 지나갈 수 있는 좌·우 후보를 먼저 거르고, 로컬 LLM은 그 후보 안에서 방향만 고른다. hold, 후보 밖 선택, 15초 초과는 중단이다.
# 전방 초음파와 A 안전 판단은 sync_trial이 주기마다 따로 적용하며, LLM 답으로 그 판단을 바꿀 수 없다.
import json
import math
import threading
import time

from hil_receiver import ZERO
from sync_plan import Plan, TRIAL_LEASE, _velocity

# Gazebo base frame, metres. Half footprint (.105, .083) plus clearance.
PAD = .20
SIDE = 1.05  # 1.60 m rack, 0.85 m aisles
SIGNS = {'left': 1, 'right': -1}


def points(scan):
    n = len(scan.ranges)
    if (n < 360 or not math.isfinite(scan.angle_min)
            or not 6.26 <= (n-1)*scan.angle_increment <= 6.30
            or not 0 < scan.range_min < PAD or not 2 <= scan.range_max < math.inf):
        raise ValueError('scan_geometry')
    result = []
    for i, r in enumerate(scan.ranges):
        if r == math.inf:  # Gazebo no return within maximum range
            continue
        if not scan.range_min <= r <= scan.range_max:
            raise ValueError('scan_invalid')
        a = scan.angle_min + i*scan.angle_increment
        result.append((r*math.cos(a)-.012, r*math.sin(a)))
    if not result:
        raise ValueError('scan_empty')
    return result


def clear(cloud, dx, dy):
    return not any(min(0, dx)-PAD <= x <= max(0, dx)+PAD and
                   min(0, dy)-PAD <= y <= max(0, dy)+PAD for x, y in cloud)


def candidates(cloud):
    return {name: SIDE for name, sign in SIGNS.items()
            if clear(cloud, 0, sign*SIDE) and
            clear([(x, y-sign*SIDE) for x, y in cloud], 1.05, 0)}


def choose(options):
    from robot_mission import onboard_inference as ai
    allowed = [*options, 'hold']
    schema = dict(ai.SCHEMA, properties={'choice': {'type': 'string', 'enum': allowed}})
    prompt = ('Gazebo robot stopped at a rack. Choose left or right to turn 90 degrees, drive forward, then turn back '
              'using these lidar-approved routes in metres. Either side is valid '
              'in a tie. Use hold if unsafe. Return JSON with only choice. Paths: '
              + json.dumps(options))
    call = ai._Call(15.)
    try:
        raw = ai.local_completion({}, call, 18289, advisory=(prompt, schema))
        return ai.parse_choice(raw, allowed)
    finally:
        call.finish()


class Detour(Plan):
    def __init__(self, ask=choose, *, speed=.06):
        if speed not in (.04, .06):
            raise ValueError('unsupported detour speed')
        self.speed = speed
        super().__init__()
        self.ask = ask
        self.answer = None
        self.info = dict(speed_mps=speed, choice='', options={}, latency_s=None, front_m=None)

    def _query(self, options):
        start = time.monotonic()
        try:
            choice = self.ask(options)
        except Exception:
            choice = 'error'
        self.answer = choice, round(time.monotonic()-start, 3)

    def step_scene(self, now, x, y, yaw, odom, safe, reason, battery, scan, front):
        if self.done:
            return self._result()
        if self.last is None:
            self.started = self.since = now
            self.x0, self.y0 = x, y
        elif not 0 < now-self.last < TRIAL_LEASE:
            return self._abort('clock_or_lease')
        self.last = now
        if not .2 <= battery <= 1 or not _velocity(odom) or not _velocity(safe):
            return self._abort('battery_or_motion')
        if not all(math.isfinite(v) for v in (x, y, yaw, now)):
            return self._abort('invalid_pose')
        if reason or abs(yaw) > math.pi/2+.04 or now-self.started > 104:
            return self._abort('safety_'+str(reason) if reason else 'pose_or_timeout')
        try:
            cloud = points(scan)
        except ValueError as exc:
            return self._abort(str(exc))
        self.info['front_m'] = front if math.isfinite(front) else None
        if not clear(cloud, 0, 0) or not front >= .15:
            return self._abort('clearance')
        still = not any(safe) and max(map(abs, odom)) < .002
        age = now-self.since
        cmd = ZERO
        if self.phase in ('ready', 'approach', 'thinking', 'bypass', 'finish') and abs(yaw) > .04:
            return self._abort('heading_drift')
        if self.phase == 'ready':
            if not still:
                return self._abort('not_stationary')
            if age >= .6:
                self._enter('approach', now)
        elif self.phase == 'approach':
            if not clear(cloud, .15, 0) or front < .27:
                self.stop_x = x
                self._enter('thinking', now)
            elif x-self.x0 >= .55:
                return self._abort('rack_not_found')
            else:
                cmd = (self.speed, 0., 0.)
        elif self.phase == 'thinking':
            if age < .5:
                return self._result()
            if not still or clear(cloud, .20, 0):
                return self._abort('scene_changed')
            options = candidates(cloud)
            if not self.info['choice']:
                if not options:
                    return self._abort('no_route')
                self.info.update(options=options, choice='waiting')
                threading.Thread(target=self._query, args=(options,), daemon=True).start()
            elif age > 16:
                return self._abort('llm_timeout')
            elif self.answer is not None:
                choice, latency = self.answer
                self.info.update(choice=choice, latency_s=latency)
                if choice not in options or choice not in self.info['options'] or latency >= 15:
                    return self._abort('llm_hold_or_route_changed')
                self.sign = SIGNS[choice]
                self._enter('turn_out', now)
        elif self.phase in ('turn_out', 'turn_back'):
            outward = self.phase == 'turn_out'
            goal = self.sign*math.pi/2 if outward else 0.
            direction = self.sign if outward else -self.sign
            error = direction*(goal-yaw)
            self.info['goal_rad'] = goal
            if (error < -.025 or error > math.pi/2+.04 or age > 12
                    or abs(x-self.stop_x) > .04
                    or abs(y-self.y0-(0 if outward else self.sign*SIDE)) > .04):
                return self._abort('turn_drift')
            # The padded square contains the swept disc of the chassis during rotation.
            if error <= .006:
                self._enter('face_aisle' if outward else 'align', now)
            else:
                cmd = (0., 0., direction*min(.2, max(.035, 2*error)))
        elif self.phase in ('face_aisle', 'align'):
            if age >= .5:
                if not still or abs(yaw-self.info['goal_rad']) > .02:
                    return self._abort('turn_not_settled')
                if not clear(cloud, SIDE, 0) or front < .27:
                    return self._abort('lane_blocked')
                self._enter('cross' if self.phase == 'face_aisle' else 'bypass', now)
        elif self.phase == 'cross':
            remaining = SIDE-self.sign*(y-self.y0)
            if (remaining < -.03 or remaining > SIDE+.03 or abs(x-self.stop_x) > .03
                    or abs(yaw-self.sign*math.pi/2) > .02):
                return self._abort('cross_drift')
            if remaining <= 0:
                self._enter('brake', now)
            elif not clear(cloud, remaining, 0) or front < .27:
                return self._abort('side_blocked')
            else:
                cmd = (self.speed, 0., 0.)
        elif self.phase == 'brake' and age >= .5:
            if not still or abs(yaw-self.sign*math.pi/2) > .02:
                return self._abort('cross_not_settled')
            self._enter('turn_back', now)
        elif self.phase == 'bypass':
            if abs(y-self.y0-self.sign*SIDE) > .04:
                return self._abort('lane_drift')
            if x-self.stop_x >= 1.05:
                self._enter('finish', now)
            elif not clear(cloud, .15, 0) or front < .27:
                return self._abort('new_obstacle')
            else:
                cmd = (self.speed, 0., 0.)
        elif self.phase == 'finish' and age >= .5:
            if not still:
                return self._abort('stop_not_held')
            self.held += 1
            self.done = self.held >= 4 and age >= 1.2
        return dict(self._result(), cmd=cmd)
