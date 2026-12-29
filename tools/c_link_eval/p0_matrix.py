"""Recheck every P0 interruption trial. Missing or incomplete rounds are failures."""
import argparse
from collections import Counter
import json
from pathlib import Path
import sqlite3
import statistics
import sys

from p0_report import summarize

CASES = tuple(f'{kind}-{stage}' for kind in ('camera_up', 'internet')
              for stage in ('moving', 'receipt'))


def verify_case(path, *, simulated=False):
    report = summarize(path, simulated=True) if simulated else summarize(path)
    marks = {row['event']: row for row in report.pop('evidence')}
    key, stage = path.name.split('-')
    if 'unexpected_return' in marks:
        report.update(passed=False, failed=['returned before intended fault injection'])
        return report
    trigger = marks[key + '=False']
    home = marks['home']
    loss = marks['interrupted']
    state = loss['decision']
    checks = {
        'success': report['passed'] and (path / 'result').read_text().strip() == '0',
        'stage': trigger['phase'] == stage,
        'isolated': (state.get('internet_ok') is (key == 'camera_up')
                     and state.get('cctv_ok') is (key == 'internet')),
        'order': trigger['mono'] <= loss['mono'] < home['mono'] and trigger['sim'] < home['sim'],
        'fresh': all(0 <= home['mono'] - home[name] < 1 for name in
                     ('status_time', 'odom_time', 'velocity_time')),
        'identity': trigger['mid'] == loss['mid'] == home['mid'] == report['mission_id'],
        'rules': home['decision'].get('local_requests') == 0,
    }
    report.update(passed=all(checks.values()), failed=[k for k, ok in checks.items() if not ok],
                  injection_s=trigger['sim'], interruption_s=loss['sim'],
                  stop_speed=home['speed'], final_cmd=home['v'])
    return report


def matrix(root, rounds=5, retries=(), *, simulated=False):
    cases, seen = [], set()
    planned = [(n, root / (f'round-{n}' if rounds > 1 else 'suite'),
                tuple(c for c in CASES if c != 'internet-moving') if simulated else CASES)
               for n in range(1, rounds+1)]
    for i, retry in enumerate(retries, 1):
        names = [name for name in CASES if (retry / name).is_dir()]
        if not names:
            raise ValueError('no recognized trials in ' + str(retry))
        planned.append((f'retry-{i}', retry, names))
    for number, folder, names in planned:
        for name in names:
            path = folder / name
            try:
                result = verify_case(path, simulated=simulated)
                if result['mission_id'] in seen:
                    result['passed'] = False
                    result['failed'].append('duplicate mission')
                seen.add(result['mission_id'])
            except (OSError, ValueError, sqlite3.Error, KeyError, TypeError, IndexError) as exc:
                result = dict(case=name, passed=False, failed=[str(exc)])
            cases.append(dict(round=number, source=str(folder.relative_to(folder.parent.parent)), **result))
    passed = [r for r in cases if r['passed']]
    return dict(passed=len(passed), total=len(cases),
                successes=Counter(r['case'] for r in passed),
                max_error_m=max((r['base_error_m'] for r in passed), default=None),
                mean_time_s=round(statistics.mean(r['elapsed_s'] for r in passed), 3) if passed else None,
                cases=cases)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--rounds', type=int, default=5, choices=range(1, 100), metavar='N')
    parser.add_argument('--retry', type=Path, action='append', default=[],
                        help='additional suite directory; retains every original failure')
    parser.add_argument('--simulated-retest', action='store_true',
                        help='P2 simulated decisions only, three previously failed scenarios')
    args = parser.parse_args()
    if args.simulated_retest and args.retry:
        parser.error('Use a separate root for simulated retests')
    data = matrix(args.root, args.rounds, args.retry, simulated=args.simulated_retest)
    if args.simulated_retest:
        data['decision'] = 'simulated'
    print(json.dumps(data, ensure_ascii=False, indent=2))
    sys.exit(int(data['passed'] != data['total']))
