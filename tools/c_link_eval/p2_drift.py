"""Uncorrected odometry drift over recorded P2 worlds. Offline, reads local raw logs only.

One fixed map->odom transform per Gazebo world, never re-anchored between trials, is
compared with the simulator truth. metrics.jsonl holds no /odom position, only speed
magnitude and turn rate, so the track between points is a reconstruction. It is checked
against the /odom positions kept in geometry.json: one peak sample per delivery, taken
while moving. Standstill differences of that size cannot be told apart from its error.
"""
import argparse
from bisect import bisect_right
import hashlib
import json
import math
from pathlib import Path
import sys

START = (-1.6, 2.9, 0.0)     # tools/demo_front/place.py puts the robot here in every P2 world
# The limits below are C choices for this reading, not agreed with other parts.
QUIET_SPEED, QUIET_TURN = 1e-3, 1e-3
DWELL_S = 0.7                # simulated time, longer than the 0.5 s lead of the map->odom stamp
MOVING_GAP_S = 0.6           # longest hole in /odom while moving that is still integrated
SAME_POSE_M = 0.002          # truth is logged with 1 mm rounding
LAG_SPEED = 0.02             # below this a time lag is not computed from a distance
ROUNDING_M = math.hypot(.0005, .0005)
PROVISIONAL = 'C 임의, 다른 파트 미합의'
STARTED, STALE = 'map→odom 보정', '마지막 보정값 유지'


def compose(tf, pose):
    c, s = math.cos(tf[2]), math.sin(tf[2])
    return tf[0] + c*pose[0] - s*pose[1], tf[1] + s*pose[0] + c*pose[1], tf[2] + pose[2]


def quiet(row):
    return abs(row['speed']) < QUIET_SPEED and abs(row['turn']) < QUIET_TURN


def integrate(rows, pose=(0.0, 0.0, 0.0)):
    """Midpoint integration on source stamps. Speed is a magnitude: forward motion assumed."""
    x, y, yaw = pose
    track, distance, turned, gap, gap_moving = [], 0.0, 0.0, 0.0, 0.0
    before = None
    for row in rows:
        if before:
            dt = row['stamp'] - before['stamp']
            if dt <= 0:
                raise ValueError('odometry stamp did not increase: reset or mixed worlds')
            v, w = (before['speed'] + row['speed']) / 2, (before['turn'] + row['turn']) / 2
            middle = yaw + w * dt / 2
            x, y, yaw = x + v*dt*math.cos(middle), y + v*dt*math.sin(middle), yaw + w*dt
            distance, turned, gap = distance + v*dt, turned + abs(w)*dt, max(gap, dt)
            if not (quiet(before) and quiet(row)):
                gap_moving = max(gap_moving, dt)
        before = row
        track.append(dict(stamp=row['stamp'], mono=row['mono'], x=x, y=y, yaw=yaw,
                          speed=row['speed'], turn=row['turn'], distance=distance))
    return track, dict(distance_m=distance, turned_rad=turned, max_gap_s=gap,
                       max_gap_moving_s=gap_moving)


def at_stamp(track, stamp):
    i = bisect_right([p['stamp'] for p in track], stamp)
    if not i or (i == len(track) and track[-1]['stamp'] != stamp):
        return None
    a, b = track[i-1], track[min(i, len(track)-1)]
    f = (stamp - a['stamp']) / (b['stamp'] - a['stamp']) if b is not a else 0
    return {k: a[k] + f*(b[k] - a[k]) for k in ('x', 'y', 'yaw', 'speed', 'turn', 'distance')}


def stops(track, events):
    """Last truth pose per standstill. settled: the pose is newer than the stop by DWELL_S."""
    monos, since, start = [p['mono'] for p in track], [], None
    for p in track:
        start = (p['mono'] if start is None else start) if quiet(p) else None
        since.append(start)
    found = {}
    for e in events:
        if e.get('valid') is not True or e.get('x') is None or e.get('status_time') is None:
            continue
        i = bisect_right(monos, e['mono']) - 1
        if i < 0 or since[i] is None or e['status_time'] < since[i]:
            continue
        # The recorder clock runs faster than a slowed simulation: compare source stamps.
        stamps = [track[bisect_right(monos, t) - 1]['stamp'] for t in (since[i], e['status_time'])]
        found[since[i]] = (e, track[i], stamps[1] - stamps[0])
    result = []
    for e, p, rested in found.values():
        label = {'idle': 'start', 'receipt': 'receipt', 'completed': 'home'}.get(e['phase'], 'hold')
        fixed = compose(START, (p['x'], p['y'], p['yaw']))
        result.append(dict(stop=label, settled=rested >= DWELL_S, sim_s=e['sim'],
                           truth_xy=[e['x'], e['y']],
                           fixed_xy=[round(v, 5) for v in fixed[:2]],
                           difference_m=math.dist(fixed[:2], (e['x'], e['y'])),
                           from_start_m=math.dist((e['x'], e['y']), START[:2]),
                           distance_m=p['distance']))
    return result


def peak(report, track):
    """The logged /odom position is exact here. Split its fixed-transform error by heading."""
    sample = report['peak']['sample']
    odom, tf = sample['odom_xy'], sample['map_odom']
    p = at_stamp(track, sample['odom_ns'] / 1e9)
    if p is None:
        return None
    truth = compose(tf, (*odom, 0))
    fixed = compose(START, (*odom, 0))
    dx, dy = fixed[0] - truth[0], fixed[1] - truth[1]
    heading = START[2] + p['yaw']
    along = dx*math.cos(heading) + dy*math.sin(heading)
    return dict(sim_s=sample['odom_ns'] / 1e9, distance_m=p['distance'], speed_mps=p['speed'],
                reconstruction_error_m=math.dist(odom, (p['x'], p['y'])),
                fixed_minus_truth_m=math.hypot(dx, dy), along_m=along,
                cross_m=dy*math.cos(heading) - dx*math.sin(heading),
                along_as_lag_ms=1000 * along / p['speed'] if p['speed'] > LAG_SPEED else None,
                map_odom_yaw_rad=tf[2] - START[2], window_samples=report['matched'],
                window_s=report['simulated_duration_s'])


def lines(path):
    with path.open() as stream:
        return [json.loads(line) for line in stream]


def digest(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def world(path, root):
    problems, trials, used = [], [], []
    loaded = []
    for folder in sorted(path.iterdir()):
        if folder.is_dir() and folder.name != 'live' and not (folder / 'metrics.jsonl').is_file():
            problems.append(folder.name + ': no metrics.jsonl')
    for metrics in path.glob('*/metrics.jsonl'):
        odom = [r for r in lines(metrics) if r['kind'] == 'odom']
        if odom:
            loaded.append((odom[0]['stamp'], metrics, odom))
        else:
            problems.append(metrics.parent.name + ': no odometry')
    pose, travelled, turned, last, end = (0.0, 0.0, 0.0), 0.0, 0.0, None, None
    for _, metrics, odom in sorted(loaded, key=lambda t: t[0]):
        name = metrics.parent.name
        if end and not (odom[0]['stamp'] > end['stamp'] and quiet(end) and quiet(odom[0])):
            problems.append(name + ': not at rest across the recorder gap, or stamps overlap')
            break
        try:
            track, info = integrate(odom, pose)
        except ValueError as exc:
            problems.append(f'{name}: {exc}')
            break
        for p in track:
            p['distance'] += travelled
        events = sorted(metrics.parent.glob('*/events.jsonl'))
        rows = [r for f in events for r in lines(f)]
        seen = stops(track, rows)
        reference = last['truth_xy'] if last else START[:2]
        if not seen or seen[0]['stop'] != 'start' or not seen[0]['settled']:
            problems.append(name + ': no settled truth before the first motion')
        elif math.dist(seen[0]['truth_xy'], reference) > SAME_POSE_M:
            problems.append(name + ': truth moved while nothing was recorded')
        elif last and not last['settled']:
            # Same standstill, seen again once it was long enough.
            last.update({k: seen[0][k] for k in ('settled', 'sim_s', 'truth_xy', 'fixed_xy',
                                                 'difference_m', 'from_start_m')}, seen_in=name)
        if info['max_gap_moving_s'] > MOVING_GAP_S:
            problems.append(name + ': odometry hole while moving')
        geometry = metrics.parent / 'geometry.json'
        check = None
        if geometry.is_file():
            report = json.loads(geometry.read_text())
            check = peak(report, track) if report.get('peak') else None
            if check is None or not report['truth_localizer_enabled']:
                problems.append(name + ': unusable geometry record')
        exit_file = metrics.parent / 'exit'
        trials.append(dict(trial=name, exit=int(exit_file.read_text()) if exit_file.is_file() else None,
                           sim_s=[odom[0]['stamp'], odom[-1]['stamp']], **info,
                           odom_position_check=check, stops=seen))
        used += [metrics, *events, *([geometry] if geometry.is_file() else [])]
        travelled, turned = travelled + info['distance_m'], turned + info['turned_rad']
        pose, end = tuple(track[-1][k] for k in ('x', 'y', 'yaw')), odom[-1]
        last = seen[-1] if seen else None
    for t in trials:
        ends = {s['stop'] for s in t['stops'] if s['settled']}
        if t['exit'] != 0:
            problems.append(t['trial'] + ': trial did not exit 0')
        if t['odom_position_check'] and not {'receipt', 'home'} <= ends:
            problems.append(t['trial'] + ': delivery without a settled receipt and home')
    nav = path / 'live/nav.log'
    text = nav.read_text(errors='replace') if nav.is_file() else ''
    stale = text.count(STALE)
    if STARTED not in text or stale:
        problems.append('truth localizer start missing or truth went stale')
    if nav.is_file():
        used.append(nav)
    run = path.parent
    manifest = run / 'manifest.json'
    source = json.loads(manifest.read_text()).get('source_unchanged') if manifest.is_file() else None
    return dict(world=str(path.relative_to(root)), valid=not problems, problems=problems,
                plan_recorded=(run / 'plan.json').is_file(), source_unchanged=source,
                stale_truth_warnings=stale, distance_m=travelled, turned_rad=turned, trials=trials,
                inputs={str(p.relative_to(root)): digest(p) for p in sorted(used)})


def span(series):
    data = sorted(v for v in series if v is not None)
    return dict(n=len(data), min=data[0], max=data[-1]) if data else dict(n=0, min=None, max=None)


def leg_ratio(trial):
    """Odometry over truth for the one-way outbound leg. A round trip would hide scale error."""
    ends = {s['stop']: s for s in trial['stops'] if s['settled'] and s['stop'] in ('start', 'receipt')}
    if len(ends) < 2:
        return None
    a, b = ends['start'], ends['receipt']
    return math.dist(a['fixed_xy'], b['fixed_xy']) / math.dist(a['truth_xy'], b['truth_xy'])


def summarize(worlds):
    good = [w for w in worlds if w['valid']]
    trials = [t for w in good for t in w['trials']]
    checks = [t['odom_position_check'] for t in trials if t['odom_position_check']]
    error = span(c['reconstruction_error_m'] for c in checks)
    table = {}
    for label in ('receipt', 'home', 'hold'):
        rows = [s for t in trials for s in t['stops']
                if s['stop'] == label and s['settled']]
        table[label] = dict(difference_m=span(s['difference_m'] for s in rows),
                            from_start_m=span(s['from_start_m'] for s in rows))
    checked = [s['difference_m'] for t in trials if t['odom_position_check']
               for s in t['stops'] if s['settled'] and s['stop'] in ('receipt', 'home')]
    return dict(
        valid_worlds=len(good), worlds=len(worlds), trials=len(trials),
        distance_m=sum(w['distance_m'] for w in good),
        longest_world=max(({k: w[k] for k in ('world', 'distance_m', 'turned_rad')} for w in good),
                          key=lambda w: w['distance_m'], default=None),
        reconstruction_error_m=error, standstill=table,
        outbound_leg_odom_over_truth=span(leg_ratio(t) for t in trials),
        # Largest difference + largest check error + truth rounding. Not a bound: see LIMITS.
        delivery_worst_case_estimate_m=(max(checked) + error['max'] + ROUNDING_M) if checked else None,
        while_moving=dict(
            fixed_minus_truth_m=span(c['fixed_minus_truth_m'] for c in checks),
            along_m=span(c['along_m'] for c in checks),
            abs_cross_m=span(abs(c['cross_m']) for c in checks),
            along_as_lag_ms=span(c['along_as_lag_ms'] for c in checks),
            abs_map_odom_yaw_rad=span(abs(c['map_odom_yaw_rad']) for c in checks)))


LIMITS = [
    '보정을 켠 채 주행한 기록의 오프라인 재계산이다. 보정 없이 Nav2로 주행한 결과가 아니다.',
    '원시 로그에 /odom 위치가 없다. 정차 지점의 고정 변환 위치는 속력 크기와 회전 속도를 적분해 재구성했다. '
    '실제 /odom 위치와 대조한 지점은 배송 주행마다 1개다.',
    '속력은 크기만 있어 전진으로 가정했다. 후진과 횡이동은 구분할 수 없다.',
    '정답은 sim_truth_localizer를 거친 /robot/status 위치이며 1 mm로 반올림돼 있다. '
    '정답 갱신은 지연 경고가 없었다는 사실로만 추정했다.',
    '정차 지점의 정답 방향각은 기록되지 않았다. 방향 오차는 geometry.json의 표본에서만 알 수 있다.',
    'geometry.json은 약 37~44초 구간에서 차이가 가장 큰 표본만 보존한다. 분포와 구간 밖의 값은 알 수 없다.',
    'delivery_worst_case_estimate_m은 배송의 receipt·home 최대 차이, 재구성 오차 최댓값, 정답 반올림을 더한 추정치다. '
    '재구성 오차는 주행 중 표본에서 구했고 정차 지점에서는 확인하지 못했으므로 보증된 상한이 아니다. hold 정차는 제외한다.',
    'reconstruction_error_m은 사다리꼴 속도와 중간 방향각 적분 기준이다. 적분 방식을 바꾸면 이 값이 달라진다.',
    'outbound_leg_odom_over_truth는 정차 사이 직선거리의 비율이다. 정답 반올림만으로도 약 0.0004가 달라질 수 있다.',
    '회차 사이 계측 공백에서는 위치 유지와 양끝 정지만 확인했다. 그동안 제자리 회전이 없었다고 가정한다.',
    '전력 급락·벽·복합 시험(hold)에는 실제 /odom 위치 대조가 없어 재구성 오차를 확인하지 못했다.',
    '주행 중 차이(along)는 진행 방향으로 정답이 14~17 ms 늦은 크기와 같아 드리프트로 해석하지 않는다. '
    '갱신 시차로 추정하며 직접 측정하지는 않았다. 표본의 속도가 모두 0.18 m/s라 일정한 거리 차이와 구분할 수 없다.',
    'home은 왕복 후 지점이라 거리 비율 오차가 상쇄된다. 거리 비율은 편도 정차(receipt)로 판단한다.',
    '같은 월드의 회차는 누적 기록이며 독립 표본이 아니다. 모든 월드가 시드 42를 요청했다.',
    'nav.launch.py에는 12-21 실측으로 시뮬 오도메트리가 이동 거리를 약 15% 크게 센다고 적혀 있다. '
    '이 기록에서는 재현되지 않았고 원인은 확인하지 않았다.',
    '실물에는 적용할 수 없다. raspbot_driver는 엔코더 없이 명령 속도를 적분한다.',
    'plan_recorded가 false인 실행은 P2 README의 현재 재판독 기준에서 전체 판정이 무효다.']


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path, help='day folder, e.g. log/C/p2/2026-12-30')
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    folders = sorted({p.parent for p in args.root.glob('*/*/live')})
    worlds, excluded = [], []
    for path in folders:
        if any(path.glob('*/metrics.jsonl')):
            worlds.append(world(path, args.root))
        else:
            excluded.append(dict(world=str(path.relative_to(args.root)), reason='metrics.jsonl 없음'))
    report = dict(
        schema=1, scope='Gazebo 기록 재계산, 고정 변환 대 시뮬레이션 정답',
        evidence_valid=bool(worlds) and all(w['valid'] for w in worlds),
        evidence_valid_note='기록의 연속성만 뜻한다. 드리프트 합격 기준은 정하지 않았다.',
        fixed_map_odom=START,
        settings=dict(status=PROVISIONAL, quiet_speed_mps=QUIET_SPEED, quiet_turn_radps=QUIET_TURN,
                      dwell_s=DWELL_S, moving_gap_s=MOVING_GAP_S, same_pose_m=SAME_POSE_M,
                      lag_min_speed_mps=LAG_SPEED),
        summary=summarize(worlds), limitations=LIMITS, excluded=excluded, worlds=worlds)
    text = json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + '\n'
    if args.out:
        args.out.write_text(text, encoding='utf-8')
        print(json.dumps(report['summary'], ensure_ascii=False, indent=1))
    else:
        print(text, end='')
    return 0 if report['evidence_valid'] else 1


if __name__ == '__main__':
    sys.exit(main())
