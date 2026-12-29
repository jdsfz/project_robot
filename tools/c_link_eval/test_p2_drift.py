"""No ROS needed. Synthetic worlds written in the recorder's own file layout."""
import json
import math

import pytest

import p2_drift as drift

DT = 0.05


class Robot:
    """Truth moves; odometry reports the same motion times scale."""

    def __init__(self, scale=1.0):
        self.scale, self.t = scale, 20.0
        self.x, self.y, self.yaw = drift.START
        self.odom = (0.0, 0.0, 0.0)
        self.begin()

    def begin(self):
        self.rows, self.events, self.path = [], [], []
        self.step(0, 0)

    def step(self, v, w):
        self.rows.append(dict(kind='odom', stamp=self.t, mono=self.t + 1000, sim=self.t,
                              speed=abs(v) * self.scale, turn=w))
        self.path.append((self.t, self.odom, (self.x, self.y, self.yaw)))

    def move(self, v, w, seconds):
        # The recorded rate changes linearly inside one step, as the integrator assumes.
        old = self.rows[-1]['speed'] / self.scale, self.rows[-1]['turn']
        for _ in range(round(seconds / DT)):
            mv, mw = (old[0] + v) / 2, (old[1] + w) / 2
            mid = self.yaw + mw * DT / 2
            self.x += mv * DT * math.cos(mid)
            self.y += mv * DT * math.sin(mid)
            self.yaw += mw * DT
            ox, oy, oyaw = self.odom
            s = mv * DT * self.scale
            self.odom = (ox + s*math.cos(oyaw + mw*DT/2), oy + s*math.sin(oyaw + mw*DT/2),
                         oyaw + mw * DT)
            self.t += DT
            self.step(v, w)
            old = v, w

    def rest(self, phase, seconds=1.0):
        self.move(0, 0, seconds)
        self.events.append(dict(event='sample', phase=phase, valid=True, sim=self.t,
                                mono=self.t + 1000, status_time=self.t + 1000,
                                x=round(self.x, 3), y=round(self.y, 3)))

    def delivery(self, home_wait=1.0):
        self.rest('idle')
        self.move(.18, 0, 9)
        self.rest('receipt')
        self.move(0, .8, math.pi / .8)
        self.move(.18, 0, 8.5)
        self.move(0, .8, math.pi / .8)
        self.rest('completed', home_wait)

    def save(self, world, name, geometry=True):
        folder = world / name
        (folder / 'run').mkdir(parents=True)
        (folder / 'metrics.jsonl').write_text('\n'.join(map(json.dumps, self.rows)))
        (folder / 'run/events.jsonl').write_text('\n'.join(map(json.dumps, self.events)))
        (folder / 'exit').write_text('0\n')
        if geometry:
            t, odom, truth = self.path[100]
            yaw = truth[2] - odom[2]
            c, s = math.cos(yaw), math.sin(yaw)
            tf = truth[0] - c*odom[0] + s*odom[1], truth[1] - s*odom[0] - c*odom[1], yaw
            (folder / 'geometry.json').write_text(json.dumps(dict(
                truth_localizer_enabled=True, matched=9, simulated_duration_s=42,
                peak=dict(sample=dict(odom_ns=round(t * 1e9), odom_xy=odom[:2], map_odom=tf)))))


@pytest.fixture
def place(tmp_path):
    world = tmp_path / 'run-1/soak'
    (world / 'live').mkdir(parents=True)
    (world / 'live/nav.log').write_text('정답 위치 로 map→odom 보정 (GZ_PARTITION=x)\n')
    return world


def read(world):
    return drift.world(world, world.parents[1])


def rows(*speeds, turn=0.0):
    return [dict(stamp=float(i), mono=float(i), speed=v, turn=turn) for i, v in enumerate(speeds)]


def test_straight_line_and_circle():
    track, info = drift.integrate(rows(1, 1, 1))
    assert (track[-1]['x'], track[-1]['y']) == pytest.approx((2, 0))
    assert info['distance_m'] == pytest.approx(2)
    n = 1000
    arc = [dict(stamp=i / n, mono=i, speed=2 * math.pi, turn=2 * math.pi) for i in range(n + 1)]
    end = drift.integrate(arc)[0][-1]
    assert math.hypot(end['x'], end['y']) < 1e-6 and end['yaw'] == pytest.approx(2 * math.pi)


def test_stamp_reset_and_moving_gap():
    with pytest.raises(ValueError):
        drift.integrate([*rows(0, 1), *rows(0)])
    still = drift.integrate(rows(0, 0))[1]
    moving = drift.integrate(rows(0, 1))[1]
    assert (still['max_gap_s'], still['max_gap_moving_s']) == (1, 0)
    assert moving['max_gap_moving_s'] == 1


def test_perfect_odometry_carries_across_trials(place):
    robot = Robot()
    robot.delivery(home_wait=.4)            # too short to settle, confirmed by the next start
    robot.save(place, 'round_01')
    robot.move(0, 0, 2)
    robot.begin()
    robot.delivery()
    robot.save(place, 'round_02')
    result = read(place)
    assert result['valid'], result['problems']
    home = result['trials'][0]['stops'][-1]
    assert home['stop'] == 'home' and home['settled'] and home['seen_in'] == 'round_02'
    summary = drift.summarize([result])
    assert summary['standstill']['home']['difference_m']['n'] == 2
    assert summary['delivery_worst_case_estimate_m'] < .002
    assert result['distance_m'] == pytest.approx(2 * 17.5 * .18, abs=.02)


def test_scale_error_shows_one_way_and_mostly_cancels_at_home(place):
    robot = Robot(scale=1.15)
    robot.delivery()
    robot.save(place, 'round_01')
    result = read(place)
    stops = {s['stop']: s for s in result['trials'][0]['stops']}
    assert result['valid'], result['problems']
    assert stops['receipt']['difference_m'] == pytest.approx(.15 * 9 * .18, abs=.002)
    assert stops['home']['difference_m'] < .1 * stops['receipt']['difference_m']
    assert drift.leg_ratio(result['trials'][0]) == pytest.approx(1.15, abs=.002)
    # The replay itself still matches the odometry that was logged.
    assert result['trials'][0]['odom_position_check']['reconstruction_error_m'] < 1e-6


def test_unrecorded_motion_is_invalid(place):
    robot = Robot()
    robot.delivery()
    robot.save(place, 'round_01')
    robot.move(.18, 0, 1)
    robot.move(0, 0, 1)
    robot.begin()
    robot.delivery()
    robot.save(place, 'round_02')
    assert read(place)['problems'] == ['round_02: truth moved while nothing was recorded']


def test_odometry_reset_between_trials_is_invalid(place):
    for name in ('round_01', 'round_02'):
        robot = Robot()
        robot.delivery()
        robot.save(place, name)
    result = read(place)
    assert not result['valid'] and 'stamps overlap' in result['problems'][0]


def test_stale_truth_and_missing_localizer(place):
    robot = Robot()
    robot.delivery()
    robot.save(place, 'round_01', geometry=False)
    log = place / 'live/nav.log'
    log.write_text(log.read_text() + '정답 위치가 1.0 s 넘게 없음 → 마지막 보정값 유지\n')
    assert read(place)['stale_truth_warnings'] == 1 and not read(place)['valid']
    log.write_text('')
    assert not read(place)['valid']


def test_missing_position_check_gives_no_bound(place):
    robot = Robot()
    robot.delivery()
    robot.save(place, 'round_01', geometry=False)
    result = read(place)
    assert result['valid'] and result['trials'][0]['odom_position_check'] is None
    assert drift.summarize([result])['delivery_worst_case_estimate_m'] is None


def test_incomplete_or_failed_trials_are_invalid(place):
    robot = Robot(scale=1.15)
    robot.delivery()
    robot.events = robot.events[:1]
    robot.save(place, 'round_01')
    (place / 'round_01/exit').write_text('1\n')
    (place / 'round_02').mkdir()
    result = read(place)
    assert result['problems'] == [
        'round_02: no metrics.jsonl', 'round_01: trial did not exit 0',
        'round_01: delivery without a settled receipt and home']
    assert drift.summarize([dict(result, valid=True)])['delivery_worst_case_estimate_m'] is None


def test_settling_uses_simulated_time():
    # 0.4x simulation: 1 s on the recorder clock is only 0.4 s for the transform.
    track = [dict(stamp=i * .04, mono=i * .1, x=0, y=0, yaw=0, speed=0, turn=0, distance=0)
             for i in range(31)]
    event = dict(valid=True, phase='idle', sim=0, x=-1.6, y=2.9)
    assert not drift.stops(track, [dict(event, mono=1.01, status_time=1.01)])[0]['settled']
    assert drift.stops(track, [dict(event, mono=2.01, status_time=2.01)])[0]['settled']


def test_peak_separates_lag_from_sideways_error():
    track = [dict(stamp=float(i), mono=i, x=i * .18, y=0, yaw=0, speed=.18, turn=0,
                  distance=i * .18) for i in range(3)]
    report = dict(matched=2, simulated_duration_s=1, peak=dict(sample=dict(
        odom_ns=10**9, odom_xy=(.18, 0), map_odom=(-1.603, 2.902, 0))))
    r = drift.peak(report, track)
    assert (r['along_m'], r['cross_m']) == pytest.approx((.003, -.002))
    assert r['along_as_lag_ms'] == pytest.approx(16.67, abs=.01)
    report['peak']['sample']['odom_ns'] = 9 * 10**9
    assert drift.peak(report, track) is None
