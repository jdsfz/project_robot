"""Read the fixed-transform world, compare stationary positions and audit return faults."""
import json
import math
from pathlib import Path
import sqlite3
import sys

from p0_report import summarize


def stationary(row):
    return (row['valid'] and row['speed'] < .02 and abs(row['turn']) < .05
            and abs(row['v']) < .02 and abs(row['w']) < .05
            and all(-.001 <= row['mono'] - row[key] < 1
                    for key in ('odom_time', 'velocity_time', 'status_time')))


def position(row):
    x, y, stamp = row['truth']
    if not stationary(row) or not -.001 <= row['mono'] - stamp < .25:
        raise ValueError('Need fresh stationary Gazebo and ROS evidence')
    return dict(sim_s=row['sim'], estimate=[row['x'], row['y']], truth=[x, y],
                difference_m=round(math.hypot(x - row['x'], y - row['y']), 6),
                distance_to_base_m=round(math.hypot(x + 1.6, y - 2.9), 6))


def inspect_case(path):
    rows = [json.loads(line) for line in (path / 'events.jsonl').read_text().splitlines()]
    marks = {r['event']: r for r in rows if r['event'] != 'sample'}
    ready = marks['ready']
    report = summarize(path, simulated=True)
    fault = path.name in ('missing', 'reject')
    end = marks['locked' if fault else 'home']
    result = dict(case=path.name, session=ready['session'], mission_id=end['mid'],
                  receipt=position(marks['receipt']), end=position(end),
                  events=report['events'])
    ok = ((path / 'result').read_text().strip() == '0'
          and ready['decision']['model'] == 'simulated' and ready['decision']['sim'] is True
          and end['mid'] == marks['receipt']['mid'] == report['mission_id']
          and all(r.get('session', ready['session']) == ready['session'] for r in rows)
          and report['claims'] == ['handover', 'base'])
    if not fault:
        return dict(result, passed=ok and report['passed'] and result['end']['distance_to_base_m'] < .2)
    db = sqlite3.connect((path / 'mission.db').resolve().as_uri() + '?mode=ro', uri=True)
    try:
        snapshots = [json.loads(s) for s, in db.execute('SELECT snapshot FROM events ORDER BY seq')]
    finally:
        db.close()
    last = snapshots[-1]
    begin = marks['interrupted']['mono']
    held = [r for r in rows if r['mono'] >= begin]
    duration = round(end['mono'] - begin, 3)
    evidence = (path / 'mission.log').read_text()
    base = report['events'][len(report['events']) - report['events'][::-1].index('claim'):]
    ok = (ok and duration >= 7 and last['recovering'] and last['point'] == 'base'
          and all(m['mid'] == end['mid'] and m['phase'] != 'completed' for m in snapshots)
          and all(r['recovering'] and stationary(r) and r['mid'] == end['mid'] for r in held))
    if path.name == 'missing':
        ok = (ok and 'P2 suppressed stop ' in evidence and last['reason'] == 'stop_timeout'
              and base[:2] == ['accepted', 'success'] and 'stopped' not in base
              and not last['stop_ns'])
    else:
        ok = (ok and 'P2 injected rejection' in evidence and last['reason'] == 'return_failed'
              and base[0] == 'rejected' and 'accepted' not in base)
    return dict(result, passed=bool(ok), reason=last['reason'], hold_s=duration,
                stop_ns=last['stop_ns'], result=last['result'])


def assess(root):
    nav = (root / 'live/nav.log').read_text()
    cases = [inspect_case(root / name) for name in ('normal-1', 'normal-2', 'missing', 'reject')]
    ok = ('static_transform_publisher' in nav and 'sim_truth_localizer' not in nav
          and len({c['session'] for c in cases}) == 1 and len({c['mission_id'] for c in cases}) == 4
          and all(c['passed'] for c in cases)
          and all(a['end']['sim_s'] < b['receipt']['sim_s'] for a, b in zip(cases, cases[1:])))
    return dict(run=root.name, passed=ok, decision='simulated', cases=cases)


if __name__ == '__main__':
    data = assess(Path(sys.argv[1]))
    print(json.dumps(data, indent=2))
    sys.exit(int(not data['passed']))
