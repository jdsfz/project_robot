"""Index a stopped, isolated P2 run. No raw log, credential or absolute path export."""
import argparse
import ast
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import sqlite3
import subprocess
from xml.etree import ElementTree

import p1_diagnostic
import p1_report


REPO = Path(__file__).resolve().parents[2]
ROLES = {'relay': 'camera_relay', 'cctv_again': 'restarted_fixed_perception',
         'sim': 'world', 'place': 'placement', 'cctv': 'fixed_perception',
         'onboard': 'onboard_perception', 'nav': 'navigation', 'mission': 'mission',
         'devices': 'virtual_boards', 'link': 'chassis_link', 'metrics': 'observer'}
TRIAL_FILES = {'mission.db', 'mission.log', 'events.jsonl', 'diagnostic.json',
               'result', 'verified_result', 'checks.json', 'bench.json'}
OUTCOMES = {'배송 완료', '미수령 복귀', '취소 후 정지 관측'}
ROS_LOGS = 'ros'   # folder name p2_suite and p0_resilience give ROS_LOG_DIR
SOURCE_KEYS = ('git_at_collection', 'inputs', 'configured_models_not_proof_of_use')


def fingerprint(path):
    if not path.is_file():
        return None
    with path.open('rb') as stream:
        return {'bytes': path.stat().st_size, 'sha256': hashlib.file_digest(stream, 'sha256').hexdigest()}


def checkout(repo):
    def git(*args):
        return subprocess.check_output(['git', *args], cwd=repo).decode()

    dirty = {}
    changes = git('status', '--porcelain=v1', '-z', '--no-renames', '-uall')
    for line in changes.split('\0'):
        if not line:
            continue
        name = line[3:]
        path = repo / name
        if name.startswith(('src/', 'tools/', 'simulation/')) and path.suffix in {
                '.py', '.sh', '.xml', '.yaml', '.sdf', '.pgm', '.cfg'}:
            dirty[name] = {'change': line[:2],
                           'working_tree': None if path.is_symlink() else fingerprint(path)}
    return {'commit': git('rev-parse', 'HEAD').strip(), 'dirty': bool(changes),
            'changed_code_and_config': dirty}


def inputs(repo, env):
    prefixes = [Path(p) for p in env.get('AMENT_PREFIX_PATH', '').split(os.pathsep) if p]
    packages = {}
    world = Path('simulation/examples/classroom/classroom.sdf')
    for name in ('raspbot_bringup', 'robot_perception', 'robot_mission', 'nav2_bringup',
                 'ros_gz_sim', 'rclpy'):
        share = next((p / 'share' / name for p in prefixes
                      if (p / 'share' / name / 'package.xml').is_file()), None)
        if share is None:
            packages[name] = None
            continue
        package = {'version': ElementTree.parse(share / 'package.xml').findtext('version')}
        if name in ('raspbot_bringup', 'robot_perception', 'robot_mission'):
            package['files'] = {str(p.relative_to(share)): fingerprint(p)
                                for pattern in ('maps/*', 'config/*.yaml', 'launch/*.py')
                                for p in sorted(share.glob(pattern)) if p.is_file()}
        if name == 'raspbot_bringup':
            # sim.launch.py resolves the world relative to the installed prefix.
            package['world'] = fingerprint(share.parents[3] / world)
        if name == 'robot_mission':
            package['modules'] = {p.name: fingerprint(p) for p in sorted(
                share.parents[1].glob('lib/python*/site-packages/robot_mission/*.py'))}
        packages[name] = package
    return {'installed': packages, 'source_world': fingerprint(repo / world),
            'mission_profile': fingerprint(repo / 'src/robot_mission/config/mission.gazebo_demo.yaml'),
            'source_map': {ext: fingerprint(repo / ('src/raspbot_bringup/maps/classroom.' + ext))
                           for ext in ('yaml', 'pgm')}}


def api_model(repo):
    source = repo / 'src/robot_mission/robot_mission/onboard_inference.py'
    for stmt in ast.parse(source.read_text()).body:
        if (isinstance(stmt, ast.Assign) and isinstance(stmt.targets[0], ast.Name)
                and stmt.targets[0].id == 'API_MODEL' and isinstance(stmt.value, ast.Constant)):
            return stmt.value.value
    return None


FAULT_CASES = {'restart-moving', 'wall-return'}


def fault_verified(path):
    """Recompute P0 checks from the raw DB and observations, then apply P2-only checks."""
    from p0_resilience import verify

    actual = verify(path.resolve())
    stored = json.loads((path / 'checks.json').read_text())
    if not actual['passed'] or stored['passed'] is not True:
        return False
    if any(stored[k] != actual[k] for k in ('case', 'claims', 'events', 'evidence')):
        return False
    if (actual['events'].count('approve') != 1 or not stored['checks']
            or not all(v is True for v in stored['checks'].values())
            or not actual['checks'].keys() <= stored['checks'].keys()):
        return False
    marks = {r['event']: r for r in actual['evidence']}
    locked = marks['locked']
    if locked['recovering'] is not True or locked['auto_on'] is not False:
        return False
    # A run recorded before these checks existed stays in the index for comparison, but
    # is never verified_p2: trial() reports it as invalid. C choice, not agreed.
    if path.name == 'wall-return':
        if 'timeout_cancel_confirmed' not in stored['checks']:
            return False
        with sqlite3.connect((path / 'mission.db').as_uri() + '?mode=ro', uri=True) as db:
            last = json.loads(db.execute(
                'SELECT snapshot FROM events ORDER BY seq DESC LIMIT 1').fetchone()[0])
        if not (last['reason'] == 'return_timeout' and last['result'] == 'canceled'
                and last['stop_ns'] > last['result_ns'] >= last['cancel_ns']
                and last['cancel_ns'] - last['claim_ns'] >= 45_000_000_000):
            return False
        tail = actual['events'][max(i for i, ev in enumerate(actual['events']) if ev == 'claim'):]
        terminal = next((i for i, ev in enumerate(tail) if ev in ('canceled', 'aborted', 'rejected')), None)
        if terminal is None or 'stopped' not in tail[terminal+1:]:
            return False
        return (marks['wall_created']['mono'] <= marks['interrupted']['mono'] < locked['mono']
                and locked['phase'] == 'failed' and locked['x'] >= -.8)
    if 'camera_paused' not in marks or 'moving_under_load' not in stored['checks']:
        return False
    paused = stored['pause_mono']
    interrupted = marks['camera_paused']
    samples = [json.loads(line) for line in (path / 'load.jsonl').read_text().splitlines()]
    if not (marks['outbound']['mono'] <= paused <= interrupted['mono']
            and interrupted['speed'] > .02 and interrupted['phase'] == 'moving'
            and any(paused <= r['mono'] <= interrupted['mono'] and r['cpu'] > 100
                    for r in samples)):
        return False
    bench = json.loads((path / 'bench.json').read_text())
    if not isinstance(bench, list) or not bench:
        return False
    load = [{k: r[k] for k in ('n_prompt', 'n_gen', 'avg_ts')} for r in bench]
    return (load == stored['load'] and all(math.isfinite(r['avg_ts']) and r['avg_ts'] > 0 for r in load)
            and stored['checks']['camera_recovered_locked'] is True
            and marks['restarted']['mono'] <= marks['camera_recovered']['mono']
            and locked['mono'] - marks['camera_recovered']['mono'] >= 6.99
            and locked['decision']['camera'] == 'ok')


def trial(path):
    if any((path / n).is_symlink() for n in TRIAL_FILES | {'../exit'}):
        return {'status': 'invalid', 'reason': 'symlink'}

    def code(name):
        try:
            return int((path / name).read_text())
        except (OSError, ValueError):
            return None

    raw, verified = code('result'), code('verified_result')
    try:
        diagnostic = json.loads((path / 'diagnostic.json').read_text())
    except (OSError, ValueError):
        diagnostic = None
    if not isinstance(diagnostic, dict):
        diagnostic = {}
    outcome = diagnostic.get('outcome')
    out = {'result': raw, 'verified_result': verified,
           'outcome': outcome if outcome in (*OUTCOMES, '시험 중단', '미확인') else None,
           'status': 'invalid', 'claims': None, 'claims_before_approval': None,
           'duplicate_goal_claims': None, 'home_error_m': None}
    failed = raw not in (0, None) or verified not in (0, None) or outcome == '시험 중단'
    if path.name in FAULT_CASES:
        out['exit'] = code('../exit')
        failed = failed or out['exit'] not in (0, None)
    if failed:
        out['status'] = 'failed'
    try:
        rows, events = p1_report.read(path)
        approved, goals = set(), []
        early = 0
        for event in events:
            if event['event'] == 'approve' and event['mid']:
                approved.add(event['mid'])
            if event['event'] == 'claim':
                if not event['goal'] or not event['mid']:
                    return out
                early += event['mid'] not in approved
                goals.append((event['mid'], event['goal']))
        if not goals or not rows:
            return out
        duplicates = len(goals) - len(set(goals))
        out.update(claims=len(goals), claims_before_approval=early, duplicate_goal_claims=duplicates)
        if rows[-1].get('event') == 'home' and rows[-1].get('valid') is True:
            out['home_error_m'] = p1_report.measured(rows[-1]).get('base_error_m')
        if early or duplicates:
            out['status'] = 'failed'
        elif path.name in FAULT_CASES:
            if not failed and out['exit'] == 0 and fault_verified(path):
                out.update(status='verified_p2', outcome=path.name)
        elif (not failed and raw == verified == diagnostic.get('trial_exit') == 0
              and out['outcome'] in OUTCOMES and diagnostic.get('warnings') == []
              and diagnostic.get('samples') == len(rows)
              and diagnostic.get('mission_ids') == sorted({mid for mid, _ in goals})
              and diagnostic == p1_diagnostic.diagnose(path)):
            out['status'] = 'verified_p1'
    except (OSError, ValueError, TypeError, AttributeError, KeyError, IndexError,
            OverflowError, sqlite3.Error):
        pass
    return out


def inventory(root):
    artifacts, trials = {}, {}
    logs = {'files': 0, 'bytes': 0}
    for p in sorted(root.rglob('*')):
        if p.is_symlink() or not p.is_file() or p == root / 'manifest.json':
            continue
        name = p.relative_to(root)
        if ROS_LOGS in name.parts[:-1]:
            # ROS_LOG_DIR: launch folders and node logs are named after the host and PIDs.
            # Only a total is kept, so no such name reaches the index. C choice, not agreed.
            logs['files'] += 1
            logs['bytes'] += p.stat().st_size
            continue
        if p.name not in TRIAL_FILES | {'exit'} and p.suffix not in (
                '.json', '.jsonl', '.png', '.db', '.sqlite', '.log', '.stderr', '.yaml'):
            continue
        if p.name in TRIAL_FILES:
            trials[str(p.parent.relative_to(root))] = p.parent
        artifacts[str(name)] = dict(fingerprint(p), role=ROLES.get(p.stem, 'evidence'))
    return {'artifacts': artifacts, 'ros_logs_not_indexed': logs,
            'trials': {k: trial(p) for k, p in trials.items()}}


def source_unchanged(before, result):
    """
    Whether code, installed inputs and model files match the start record: True/False/None.

    None only without a start record. One that cannot be read, or lacks a compared
    part, counts as changed: the run cannot show that it ended on the code it began with.
    """
    if not before.is_file() or before.is_symlink():
        return False if before.is_symlink() else None
    try:
        first = json.loads(before.read_text())
        return all(first[key] == result[key] for key in SOURCE_KEYS)
    except (OSError, ValueError, TypeError, KeyError):
        return False


def manifest(root, seed):
    env = os.environ
    paths = {'local_llm': Path(env.get('ONBOARD_MODEL_FILE') or '').expanduser(),
             'person_default': Path.home() / '.cache/roboflow/models/rf-detr-small.pth',
             'ppe_default': Path.home() / 'ppe_runs/rfdetr_s_v1/checkpoint_best_ema.pth'}
    evidence = inventory(root)
    # This index cannot prove a recovery window or authorize hardware policy.
    return {'schema': 1, 'git_at_collection': checkout(REPO), 'requested_seed': seed,
            'sim_seed_verified': False, 'python': platform.python_version(),
            'p2_gazebo_at_collection': env.get('P2_GAZEBO') == '1',
            'ros': {k: env.get(k) for k in ('ROS_DISTRO', 'ROS_DOMAIN_ID',
                                             'ROS_AUTOMATIC_DISCOVERY_RANGE', 'GZ_PARTITION')},
            'inputs': inputs(REPO, env), 'configured_api': api_model(REPO),
            'configured_models_not_proof_of_use': {k: fingerprint(p) for k, p in paths.items()},
            **evidence,
            'p3_gate': {'status': 'hold', 'manual_review_required': [
                'p0_required_scenarios', 'approval_and_goal_history', 'post_recovery_motion',
                'p1_hardware_policy', 'p2_failures_and_risks']}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--seed', required=True, type=int)
    parser.add_argument('--before', action='store_true')
    args = parser.parse_args()
    if not args.out.is_dir():
        parser.error('expected an existing run directory')
    result = manifest(args.out.resolve(), args.seed)
    target = args.out / ('before.json' if args.before else 'manifest.json')
    if not args.before:
        result['source_unchanged'] = source_unchanged(args.out / 'before.json', result)
    with target.open('x', encoding='utf-8') as stream:
        json.dump(result, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write('\n')
    print(json.dumps({'records': len(result['trials']), 'p3_gate': 'hold'}))


if __name__ == '__main__':
    main()
