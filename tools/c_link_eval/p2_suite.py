"""Repeatable P2 single-AMR suite. Own one local classroom at a time."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

from p0_resilience import stack
from p2_guard import isolated
from robot_mission import project_logs

HERE = Path(__file__).resolve().parent


def trial(world, mode, label=None):
    if (world / 'live/stop').exists():
        raise RuntimeError('world stopped')
    subprocess.run(['bash', HERE / 'p2_trial.sh', world, mode, label or mode], check=True)


def run(root, case):
    world = root / case
    world.mkdir()
    with stack(world):
        if case == 'baseline':
            for mode in ('delivery', 'slow', 'combined'):
                trial(world, mode)
        elif case == 'recovery':
            trial(world, 'delivery')
        elif case == 'stress':
            trial(world, 'combined')
        elif case == 'obstacle':
            trial(world, 'blocked')
        else:
            # Cross the 347.2 s stale event seen in P1 before the final battery stop.
            for i in range(1, 9):
                label = 'round_%02d' % i
                trial(world, 'delivery', label)
                events = world / label / 'run/events.jsonl'
                last = json.loads(events.read_text().splitlines()[-1])
                if last['event'] != 'home':
                    raise RuntimeError('missing home evidence')
                if last['sim'] >= 380:
                    break
            else:
                raise RuntimeError('simulation did not reach the observation window')
            trial(world, 'critical')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cases', nargs='+', choices=['baseline', 'obstacle', 'soak', 'stress', 'recovery'])
    args = parser.parse_args()
    if not isolated(os.environ) or len(set(args.cases)) != len(args.cases):
        parser.error('unique scenarios and localhost Gazebo required')
    os.umask(0o077)
    root = project_logs.new_run('p2')
    print(root, flush=True)
    os.environ.update(P2_GAZEBO='1', P0_RESILIENCE='1', HF_HUB_OFFLINE='1',
                      TRANSFORMERS_OFFLINE='1', ROS_LOG_DIR=str(root / 'ros'))
    for key in ('P0_LOCAL_LLM', 'P1_MISSION_PORT', 'P0_AUDIT_PORT'):
        os.environ.pop(key, None)
    (root / 'ros').mkdir()
    (root / 'plan.json').write_text(json.dumps(args.cases))
    failures = []
    subprocess.run([sys.executable, HERE / 'p2_evidence.py', root, '--seed', '42',
                    '--before'], check=True)
    try:
        for case in args.cases:
            try:
                run(root, case)
            except (RuntimeError, subprocess.SubprocessError, TimeoutError) as exc:
                failures.append(case)
                (root / case / 'suite_failed').write_text(type(exc).__name__)
                print(case, str(exc), file=sys.stderr, flush=True)
    finally:
        subprocess.run([sys.executable, HERE / 'p2_evidence.py', root, '--seed', '42'], check=True)
        with (root / 'report.json').open('x') as report:
            status = subprocess.run([sys.executable, HERE / 'p2_report.py', root], stdout=report)
        if status.returncode:
            failures.append('report')
        project_logs.finish(root)
    return int(bool(failures))


if __name__ == '__main__':
    sys.exit(main())
