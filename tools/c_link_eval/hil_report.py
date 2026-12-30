#!/usr/bin/env python3
"""hil_gazebo.py 가 남긴 trace.jsonl 을 다시 읽어 정지 지연과 전진거리 오차를 계산한다.

    python3 tools/c_link_eval/hil_report.py <실행폴더>/trace.jsonl [--json]

파일만 읽는다. ROS·네트워크·장비에 접근하지 않고 표준 라이브러리만 쓴다.

행 형식 (hil_gazebo.py 의 row): t(시작부터 단조 시계 초), phase, x(시작점 기준 odom x, m),
odom·safe·target([vx, vy, wz]), previous_wheels(직전 target 으로 계산한 바퀴 4개 rad/s).

- 전진거리 오차: i 행의 바퀴는 i-1 행의 target 으로 돈다. 그래서 구간 [t(i-1), t(i)] 에
  target(i-1) 의 x 속도를 곱해 더한 값(명령 거리)과 odom x 의 변화(주행 거리)를 비교한다.
  target 에는 이미 Gazebo 실시간 배율이 곱해져 있으므로 단조 시계로 적분한다.
- 정지 지연: 정지 단계(기본 stop, estop)에 들어선 행부터 target 이 0, 바퀴가 0, odom 속도가
  정지 기준 미만이 된 뒤 그 단계가 끝날 때까지 유지되기 시작한 행까지의 시간.
  표본 간격만큼 거칠다 (간격은 결과의 sample_period_s).

정지 기준 0.002 는 hil_gazebo.py 의 *_held 검사와 같은 값이며 C 가 시험을 위해 임의로 정한
잠정 값이다 (다른 파트 미합의). 이 도구는 합격·불합격을 판정하지 않고 수치만 낸다.
종료 코드: 0 계산함, 2 파일을 못 읽거나 형식이 다름.
"""
import argparse
import json
import math
import statistics
import sys

STILL = 0.002   # C 임의, 다른 파트 미합의. hil_gazebo.py 의 정지 유지 검사와 같은 값


def load(path):
    rows = []
    with open(path, encoding='utf-8') as f:
        for n, line in enumerate(f, 1):
            if not line.strip():
                continue
            try:
                r = json.loads(line)
                row = {'t': float(r['t']), 'phase': str(r['phase']), 'x': float(r['x']),
                       'odom': [float(v) for v in r['odom']],
                       'target': [float(v) for v in r['target']],
                       'wheels': [float(v) for v in r['previous_wheels']]}
            except (ValueError, KeyError, TypeError) as e:
                raise ValueError(f'{n}행: {type(e).__name__} {e}') from None
            if len(row['odom']) != 3 or len(row['target']) != 3 or len(row['wheels']) != 4:
                raise ValueError(f'{n}행: odom·target 은 3개, previous_wheels 는 4개여야 한다')
            if not all(map(math.isfinite, [row['t'], row['x'], *row['odom'], *row['target'],
                                           *row['wheels']])):
                raise ValueError(f'{n}행: 유한하지 않은 값')
            if rows and row['t'] < rows[-1]['t']:
                raise ValueError(f'{n}행: t 가 되돌아감')
            rows.append(row)
    if len(rows) < 2:
        raise ValueError('행이 2개 미만이다')
    return rows


def distance(rows):
    """이전 target 의 x 속도를 시간 적분한 거리와 odom x 변화. 전체와 단계별."""
    phases = {}
    for prev, row in zip(rows, rows[1:]):
        p = phases.setdefault(row['phase'], {'commanded_m': 0., 'odom_m': 0., 'seconds': 0.})
        dt = row['t'] - prev['t']
        p['commanded_m'] += prev['target'][0] * dt
        p['odom_m'] += row['x'] - prev['x']
        p['seconds'] += dt
    total = {k: sum(p[k] for p in phases.values()) for k in ('commanded_m', 'odom_m', 'seconds')}
    for p in (total, *phases.values()):
        p['error_m'] = p['commanded_m'] - p['odom_m']
    # 0 에 가까운 거리로 나누지 않는다
    total['error_percent'] = (100 * total['error_m'] / total['odom_m']
                              if abs(total['odom_m']) > 1e-6 else None)
    return {'total': total, 'phases': phases}


def settled(seg, quiet):
    """단계가 끝날 때까지 quiet 가 유지되기 시작한 행까지의 시간. 끝까지 안 되면 None."""
    first = None
    for row in seg:
        if quiet(row):
            first = row if first is None else first
        else:
            first = None
    return None if first is None else first['t'] - seg[0]['t']


def stops(rows, names, still):
    out = []
    start = 0
    for i in range(1, len(rows) + 1):
        if i < len(rows) and rows[i]['phase'] == rows[start]['phase']:
            continue
        seg = rows[start:i]
        start = i
        if seg[0]['phase'] not in names:
            continue
        out.append({
            'phase': seg[0]['phase'], 't_start_s': seg[0]['t'],
            'duration_s': seg[-1]['t'] - seg[0]['t'], 'rows': len(seg),
            'target_zero_s': settled(seg, lambda r: not any(r['target'])),
            'wheels_zero_s': settled(seg, lambda r: not any(r['wheels'])),
            'odom_still_s': settled(seg, lambda r: max(map(abs, r['odom'])) < still),
            # 정지 단계에 들어선 뒤 더 나아간 거리 (odom x)
            'travel_after_m': seg[-1]['x'] - seg[0]['x'],
        })
    return out


def report(rows, names, still):
    return {'rows': len(rows), 'duration_s': rows[-1]['t'] - rows[0]['t'],
            'sample_period_s': statistics.median(b['t'] - a['t'] for a, b in zip(rows, rows[1:])),
            'still_threshold': still, 'stop_phases': sorted(names),
            'distance': distance(rows), 'stops': stops(rows, names, still)}


def text(r):
    def s(v, unit='s', scale=1):
        return '없음' if v is None else f'{v * scale:.3f} {unit}'

    d = r['distance']
    lines = [f"행 {r['rows']}개, {r['duration_s']:.3f} s, 표본 간격 {r['sample_period_s']:.4f} s",
             '', '전진거리 (이전 target x 속도 적분 − odom x)',
             f"  전체: 명령 {s(d['total']['commanded_m'], 'm')}, odom {s(d['total']['odom_m'], 'm')}, "
             f"오차 {s(d['total']['error_m'], 'mm', 1000)} "
             f"({s(d['total']['error_percent'], '%')})"]
    for name, p in d['phases'].items():
        lines.append(f"  {name}: 명령 {s(p['commanded_m'], 'm')}, odom {s(p['odom_m'], 'm')}, "
                     f"오차 {s(p['error_m'], 'mm', 1000)}, {p['seconds']:.3f} s")
    lines += ['', f"정지 지연 (단계 진입부터, odom 정지 기준 {r['still_threshold']})"]
    for e in r['stops']:
        lines.append(f"  {e['phase']} @ {e['t_start_s']:.3f} s: target 0 {s(e['target_zero_s'])}, "
                     f"바퀴 0 {s(e['wheels_zero_s'])}, odom 정지 {s(e['odom_still_s'])}, "
                     f"진입 후 이동 {s(e['travel_after_m'], 'mm', 1000)}")
    if not r['stops']:
        lines.append(f"  정지 단계({', '.join(r['stop_phases'])})가 trace 에 없다")
    return '\n'.join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description='HIL trace.jsonl 의 정지 지연과 전진거리 오차')
    ap.add_argument('trace', help='hil_gazebo.py 가 쓴 trace.jsonl 경로')
    ap.add_argument('--stop-phases', default='stop,estop', help='정지로 볼 phase 이름 (쉼표)')
    ap.add_argument('--still', type=float, default=STILL,
                    help='odom 정지 기준 (m/s, rad/s). 기본값은 C 임의, 다른 파트 미합의')
    ap.add_argument('--json', action='store_true', help='JSON 으로 출력')
    args = ap.parse_args(argv)
    try:
        rows = load(args.trace)
    except (OSError, ValueError) as e:
        print(f'hil_report: {e}', file=sys.stderr)
        return 2
    result = report(rows, set(filter(None, args.stop_phases.split(','))), args.still)
    print(json.dumps(result, ensure_ascii=False, indent=2) if args.json else text(result))
    return 0


if __name__ == '__main__':
    sys.exit(main())
