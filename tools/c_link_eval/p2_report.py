"""Read-only reduction of recorded P2 trials. No control or external connections."""
import json
from pathlib import Path
import sys

import p2_evidence
import p2_metrics
import p1_report
import p2_recovery


def read(path):
    return json.loads(path.read_text())


def timings(folder):
    with (folder / 'metrics.jsonl').open() as stream:
        m = p2_metrics.summarize(json.loads(line) for line in stream)
    return dict(
        samples=m['counts'], camera_status=m['observation_status'],
        sessions=len(m['sessions']), rejected_stamp_count=m['rejected_clock_stamps'],
        gap_ms={k: m['wall_gap_ms'].get(k) for k in ('raw', 'observations', 'heartbeat')},
        age_sim_ms={k: m['sim_age_ms'].get(k) for k in ('raw', 'observations')},
        cancel_to_quiet_ms=[r['wall_ms'] for r in m['canceling_to_first_quiet_odom']],
        rtf=m['rtf'], cpu_pct=m['cpu_pct_cores'], rss_mib=m['rss_mib_sum'])


def analyze(folder):
    run = next((folder / name for name in ('run', 'restart-moving', 'wall-return')
                if (folder / name).is_dir()), None)
    result = {'status': 'invalid'}
    if run is None:
        return result
    try:
        result['mission'] = p2_evidence.trial(run)
        result['exit'] = int((folder / 'exit').read_text())
        result['timing'] = m = timings(folder)
        with (run / 'events.jsonl').open() as lines:
            events = [json.loads(line) for line in lines]
        if events:
            result['end_sim_s'] = events[-1]['sim']
            result['last_event'] = events[-1]['event']
        if result['exit'] or result['mission']['status'] == 'failed':
            result['status'] = 'failed'
            return result
        if result['mission']['status'] not in ('verified_p1', 'verified_p2'):
            return result
        checks = dict(samples=all(m['samples'].get(k, 0) > 1 for k in
                                  ('raw', 'observations', 'odom', 'heartbeat', 'resources')),
                      age=bool(m['age_sim_ms']['observations']),
                      resources=m['cpu_pct']['n'] > 0 and m['rss_mib']['n'] > 0,
                      rtf=m['rtf']['n'] > 0)
        if run.name == 'run' and folder.name != 'critical':
            geom = read(folder / 'geometry.json')
            checks['geometry'] = geom['passed'] and geom['truth_localizer_enabled']
            result['geometry'] = dict(max_correction_m=geom['peak']['result']['fixed_difference_m'],
                                      at_base_flips=geom['at_base_disagreements'],
                                      matched=geom['matched'])
            checks['delivery'] = result['mission']['outcome'] == '배송 완료'
        if folder.parent.name == 'recovery':
            _, commands = p1_report.read(run)
            checks['same_return_goal'] = p2_recovery.verify(events, commands, p1_report.goal_map(run))
            result['recovery'] = [{k: r.get(k) for k in ('event', 'mono', 'sim', 'speed', 'nav')}
                                  | {'online': r['decision'].get('internet_ok')} for r in events
                                  if r['event'] in ('online_return', 'offline_return', 'restored_return',
                                                    'arrived', 'home')]
        if folder.name == 'slow':
            result['clock'] = clock = read(folder / 'clock.log')
            checks['slow'] = clock['ok'] and abs(clock['changed'] - .4) <= .08
            checks['source_healthy'] = set(m['camera_status']) == {1}
        if run.name in p2_evidence.FAULT_CASES:
            saved = read(run / 'checks.json')
            result['checks_on_robot'] = saved['checks']
            result['events'] = saved['events']
            marks = {row['event']: row for row in events}
            if run.name == 'wall-return':
                result['wall'] = dict(
                    receive_to_lock_sim_s=round(marks['interrupted']['sim'] - next(
                        r['sim'] for r in events if r['event'].startswith('receive True')), 3),
                    locked_xy=[marks['locked'][k] for k in ('x', 'y')],
                    held_s=round(marks['locked']['mono'] - marks['interrupted']['mono'], 3))
            elif 'camera_paused' in marks:
                paused = marks['camera_paused']
                samples = [json.loads(line) for line in (run / 'load.jsonl').read_text().splitlines()]
                result['overlap'] = dict(speed_mps=paused['speed'], benchmark_cpu_pct=[
                    r['cpu'] for r in samples if saved['pause_mono'] <= r['mono'] <= paused['mono']])
            if run.name == 'restart-moving':
                result['recovery_hold_s'] = round(
                    marks['locked']['mono'] - marks['camera_recovered']['mono'], 3)
                checks['session_changed'] = m['sessions'] >= 2
                result['bench'] = saved['load']
        if folder.name == 'critical':
            checks['critical_stop'] = result['mission']['outcome'] == '취소 후 정지 관측'
        result.update(checks=checks, status='passed' if all(checks.values()) else 'failed')
    except (OSError, ValueError, TypeError, KeyError, IndexError, StopIteration) as exc:
        result['missing_or_invalid'] = type(exc).__name__
    return result


def missing(plan, cases):
    required = {'baseline': ['delivery', 'slow', 'combined'], 'stress': ['combined'],
                'obstacle': ['blocked'], 'recovery': ['delivery'], 'soak': ['critical']}
    if not isinstance(plan, list) or not plan or any(
            not isinstance(name, str) or name not in required for name in plan):
        return ['invalid_plan']
    absent = [name + '/' + mode for name in plan for mode in required[name]
              if name + '/' + mode not in cases]
    if 'soak' in plan:
        rounds = sorted(k for k in cases if k.startswith('soak/round_'))
        if (not 1 <= len(rounds) <= 8 or rounds != [
                f'soak/round_{i:02d}' for i in range(1, len(rounds) + 1)]
                or cases[rounds[-1]].get('end_sim_s', 0) < 380):
            absent.append('soak/window')
    return absent


def report(root):
    root = Path(root).resolve()
    folders = {f.parent for name in ('metrics.jsonl', 'exit')
               for f in root.rglob(name) if not f.is_symlink()}
    cases = {str(d.relative_to(root)): analyze(d) for d in sorted(folders)}
    for marker in root.rglob('suite_failed'):
        cases[str(marker.parent.relative_to(root))] = {'status': 'failed', 'reason': 'suite_failed'}
    for sim in root.rglob('live/sim.log'):
        world = sim.parent.parent
        if not any(world.rglob('metrics.jsonl')):
            cases[str(world.relative_to(root))] = {'status': 'invalid', 'reason': 'no trial'}
    try:
        plan = read(root / 'plan.json')
        for key in missing(plan, cases):
            cases[key] = {'status': 'invalid', 'reason': 'missing planned evidence'}
        if not (root / 'before.json').is_file() or read(root / 'manifest.json').get('source_unchanged') is not True:
            cases['inputs'] = {'status': 'invalid', 'reason': 'unverified source'}
    except (OSError, ValueError, TypeError, AttributeError):
        cases['plan'] = {'status': 'invalid', 'reason': 'incomplete plan or manifest'}
    return {'cases': cases, 'p3': 'hold', 'scope': 'Gazebo only'}


if __name__ == '__main__':
    data = report(Path(sys.argv[1]))
    print(json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False))
    sys.exit(0 if data['cases'] and all(x['status'] == 'passed'
                                       for x in data['cases'].values()) else 1)
