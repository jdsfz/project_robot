"""Run selected fault cases in one isolated Gazebo instance, with live Haiku."""
import argparse
from contextlib import contextmanager
import json
import os
from pathlib import Path
import signal
import sqlite3
import subprocess
import sys
import time

from p0_baseline_cancel import isolated, stop_process
from p0_log_views import generate
from robot_mission import project_logs

HERE = Path(__file__).resolve().parent
CASES = ('both-moving', 'both-receipt', 'audit-moving', 'demand-receipt',
         'cmd_up-moving', 'sensor_up-moving', 'heartbeat-moving', 'restart-moving',
         'estop-moving', 'estop-receipt', 'estop-return', 'nav-moving',
         'idle-away', 'rearm-only', 'baseline', 'clock-pause', 'clock-speed', 'clock-reset')


def save(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n')


def until(test, timeout):
    limit = time.monotonic() + timeout
    while not test():
        if time.monotonic() > limit:
            raise TimeoutError('condition timed out')
        time.sleep(.15)


@contextmanager
def stack(root):
    live = root / 'live'
    proc = subprocess.Popen([sys.executable, HERE / 'p0_stack.py', live])
    try:
        def ready():
            if proc.poll() is not None:
                raise RuntimeError('stack failed')
            return all((live / f'{name}.log').exists()
                       and token in (live / f'{name}.log').read_text(errors='replace')
                       for name, token in [('nav', 'Managed nodes are active'),
                                           ('cctv', 'confirmed=NOT_WORN'),
                                           ('onboard', 'confirmed=NOT_WORN')])
        until(ready, 135)
        yield live
    finally:
        if live.exists():
            (live / 'stop').touch()
        try:
            proc.wait(timeout=50)
        except subprocess.TimeoutExpired:
            proc.terminate()
            proc.wait(30)


def launch(folder, port):
    with (folder / 'mission.log').open('a') as log:
        return subprocess.Popen([
            'ros2', 'launch', 'robot_mission', 'mission.launch.py', 'env:=gazebo',
            'p0:=true', 'p0_haiku:=true', 'd_tcp_enable:=false',
            'params_file:=' + str(Path('src/robot_mission/config/mission.gazebo_demo.yaml').resolve()),
            'db_path:=' + str(folder / 'mission.db')],
            env=dict(os.environ, P0_AUDIT_PORT=port), start_new_session=True,
            stdout=log, stderr=subprocess.STDOUT)


def audit_server(folder):
    from robot_mission.decision_feed import FeedStore, make_server
    store = FeedStore(journal=lambda event: project_logs.append_decision(folder, event))
    with make_server('127.0.0.1', 0, store=store) as server:
        (folder / 'port').write_text(str(server.server_address[1]))
        server.serve_forever()


def supervise(folder, live, mode, stage):
    mission = trial = audit = metrics = None
    port = ''
    try:
        if mode == 'audit':
            sub = folder / 'feed'
            sub.mkdir()
            audit = subprocess.Popen([sys.executable, __file__, '--feed', sub],
                                     start_new_session=True)
            until(lambda: (sub / 'port').exists() and (sub / 'port').stat().st_size, 6)
            port = (sub / 'port').read_text()
        mission = launch(folder, port)
        metrics = subprocess.Popen([sys.executable, HERE / 'p0_metrics.py', folder, str(os.getpid())])
        with (folder / 'events.jsonl').open('w') as events, (folder / 'trial.stderr').open('w') as err:
            trial = subprocess.Popen([sys.executable, HERE / 'p0_trial.py', folder, mode, stage],
                                     stdout=events, stderr=err, start_new_session=True)
        deadline = time.monotonic() + 170
        restarted = False
        while trial.poll() is None:
            if time.monotonic() > deadline or mission.poll() is not None:
                raise RuntimeError('trial timed out or mission exited')
            if mode == 'audit' and audit is not None:
                if (folder / 'feed/events.jsonl').is_file():
                    (folder / 'connected').touch()
                if (folder / 'shutdown_feed').exists():
                    if audit.poll() is not None:
                        raise RuntimeError('audit exited before injection')
                    audit.terminate()
                    audit.wait(5)
                    audit = None
                    (folder / 'offline').touch()
            if mode == 'restart' and not restarted and (folder / 'restart').exists():
                stop_process(mission)
                if mission.poll() is None:
                    raise RuntimeError('old node still running')
                mission = launch(folder, port)
                restarted = True
            if mode == 'nav' and (folder / 'shutdown_nav').exists():
                (live / 'shutdown_nav').touch()
                if (live / 'nav_exited').exists():
                    (folder / 'nav_exited').touch()
            if mode == 'clock' and (folder / 'ready').exists() and not (folder / 'finished').exists():
                with (folder / 'clock.log').open('w') as log:
                    subprocess.run([sys.executable, HERE / 'p0_clock.py', stage],
                                   stdout=log, stderr=subprocess.STDOUT, check=True, timeout=65)
                (folder / 'finished').touch()
            time.sleep(.1)
        if trial.returncode:
            raise RuntimeError(f'trial exit {trial.returncode}, see trial.stderr')
    finally:
        for process in (trial, mission, audit):
            if process:
                stop_process(process)
        if metrics:
            metrics.terminate()
            metrics.wait(4)
        generate(folder)


def verify(folder):
    mode, stage = folder.name.split('-')
    if mode == 'both':
        from p0_report import summarize
        return summarize(folder)
    rows = [json.loads(line) for line in (folder / 'events.jsonl').read_text().splitlines()]
    marks = {r['event']: r for r in rows}
    db = sqlite3.connect((folder / 'mission.db').as_uri() + '?mode=ro', uri=True)
    try:
        events = [(e, json.loads(s)) for e, s in db.execute(
            'SELECT event,snapshot FROM events ORDER BY seq')]
    finally:
        db.close()
    labels = [e for e, _ in events]
    claims = [s['point'] for e, s in events if e == 'claim']
    ids = {s['mid'] for _, s in events}
    checks = {}
    if mode in ('rearm', 'clock'):
        checks['no_goal'] = not claims and ('after' if mode == 'clock' else 'rearmed') in marks
    else:
        checks['one_mission'] = len(ids) == 1 and all(not r['mid'] or r['mid'] in ids for r in rows)
        if mode != 'idle':
            ready = marks.get('ready', {}).get('decision', {})
            checks['haiku'] = ready.get('api') == 'proceed' and ready.get('model') == 'claude-haiku-5-5'
            checks['in_motion'] = any(r.get('speed', 0) > .02 and r.get('v', 0) > .02 for r in rows)
        if mode in ('audit', 'idle', 'demand'):
            checks['goals'] = claims == (['base'] if mode == 'idle' else ['handover', 'base'])
            checks['home'] = ('home' in marks and marks['home']['nav'] == 2 and
                              labels[-2:] == ['success', 'stopped'])
            if mode == 'audit':
                checks['server'] = ('server_off' in marks and (folder / 'connected').exists()
                                    and (folder / 'offline').exists() and 'receive' in labels)
            if mode == 'idle':
                checks['idle'] = labels.count('idle_return') == 1 and 'approve' not in labels
            if mode == 'demand':
                advice = marks.get('advice', {})
                checks['advice_only'] = (advice.get('phase') == 'operator_wait'
                                         and advice.get('peak_stopped') == 0
                                         and advice['decision']['local'] == 'hold'
                                         and advice['decision']['local_requests'] == 1
                                         and not advice['decision']['internet_ok']
                                         and 'return_unreceived' in labels)
        else:
            locked = marks.get('locked', {})
            checks['no_reissue'] = claims == (['handover', 'base'] if stage == 'return' else ['handover'])
            transition = marks.get('interrupted') or marks.get('restarted') or marks.get('nav_exited')
            checks['stopped'] = bool(transition and locked.get('peak_stopped') == 0 and
                                     locked.get('velocity_samples', 0) > 5 and not locked.get('auto_on')
                                     and locked['mono'] - transition['mono'] >= 6.99)
            if mode in ('sensor_up', 'cmd_up'):
                checks['locked'] = locked.get('decision', {}).get('link_ok') is False
            if mode == 'restart':
                checks['recovery'] = 'restart' in labels and locked.get('recovering') is True
            if mode == 'estop':
                checks['estop'] = (marks['interrupted']['estop'] == 'active'
                                   and locked['estop'] == 'released')
            if mode == 'nav':
                checks['nav_off'] = locked['a_ready'] is False and 'nav_exited' in marks
            if mode == 'heartbeat':
                checks['heartbeat'] = ('interrupted' in marks and locked['decision']['heartbeat_up']
                                       and 'canceled' in labels)
    return dict(case=folder.name, passed=all(checks.values()), checks=checks, events=labels,
                claims=claims, evidence=[r for r in rows if r['event'] != 'sample'])


def main():
    if not isolated(os.environ):
        sys.exit('requires isolated Gazebo')
    if sys.argv[1:2] == ['--feed']:
        audit_server(Path(sys.argv[2]))
        return 0
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scenarios', choices=CASES, nargs='+')
    args = parser.parse_args()
    os.umask(0o077)
    root = project_logs.new_run('gazebo')
    print(root, flush=True)
    os.environ.update(P0_RESILIENCE='1', ROS_LOG_DIR=str(root / 'ros'),
                      HF_HUB_OFFLINE='1', TRANSFORMERS_OFFLINE='1')
    os.environ.pop('P0_LOCAL_LLM', None)
    (root / 'ros').mkdir()
    results = []
    with stack(root) as live:
        for n, name in enumerate(args.scenarios):
            directory = root / f'{n+1:02d}' / name
            print(directory, flush=True)
            try:
                if name == 'baseline':
                    subprocess.run([sys.executable, HERE / 'p0_baseline_cancel.py', directory],
                                   timeout=120, check=True)
                    result = dict(json.loads((directory / 'result.json').read_text()), case=name)
                else:
                    directory.mkdir(parents=True)
                    supervise(directory, live, *name.split('-'))
                    result = verify(directory)
            except Exception as exc:
                result = dict(case=name, passed=False, error=str(exc))
            results.append(result)
            save(root / 'report.json', results)
            print(name, result['passed'], result.get('error', result.get('checks', '')), flush=True)
            if not result['passed']:
                break
    project_logs.finish(root)
    return int(not all(r['passed'] for r in results))


if __name__ == '__main__':
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(130))
    sys.exit(main())
