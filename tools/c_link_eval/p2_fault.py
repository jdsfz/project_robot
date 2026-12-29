"""One live fault per isolated classroom. End the world after either case."""
import json
import os
from pathlib import Path
import sqlite3
import subprocess
import sys
import threading
import time

import psutil

from p0_clock import World
from p0_resilience import supervise, until, verify
from p2_guard import isolated


def barrier():
    # Between base (-1.6, 2.9) and handover (0.2, 2.9), after the outward leg.
    shape = '<geometry><box><size>0.10 10 0.70</size></box></geometry>'
    sdf = ("<sdf version='1.9'><model name='p2_wall'><static>true</static>"
           "<pose>-0.8 2.9 0.35 0 0 0</pose><link name='wall'>"
           f"<collision name='block'>{shape}</collision><visual name='red'>{shape}"
           "<material><diffuse>1 0.05 0.05 1</diffuse></material></visual></link></model></sdf>")
    World()._request('create', 'EntityFactory', 'sdf: ' + json.dumps(sdf))


def combined(folder, live):
    # A separate CPU benchmark cannot send commands or influence mission policy.
    runner = Path(os.environ['LLAMA_SERVER']).with_name('llama-bench')
    command = [str(runner), '-m', os.environ['ONBOARD_MODEL_FILE'], '-ngl', '0',
               '-t', '4', '-p', '256', '-n', '48', '-r', '9', '-o', 'json']
    errors = []
    cancel = threading.Event()

    def stress():
        try:
            until(lambda: cancel.is_set() or (folder / 'start_load').exists(), 95)
            if cancel.is_set():
                return
            with (folder / 'bench.json').open('x') as output, (folder / 'bench.log').open('x') as log:
                proc = subprocess.Popen(command, stdout=output, stderr=log)
                try:
                    monitor = psutil.Process(proc.pid)
                    start = time.monotonic()
                    monitor.cpu_percent()
                    with (folder / 'load.jsonl').open('x') as samples:
                        while proc.poll() is None:
                            if cancel.is_set() or time.monotonic() - start > 65:
                                raise RuntimeError('benchmark interrupted')
                            try:
                                cpu = monitor.cpu_percent(interval=.2)
                            except psutil.NoSuchProcess:
                                break
                            print(json.dumps(dict(mono=time.monotonic(), cpu=cpu)), file=samples)
                            if (live / 'delayed').exists() and not (live / 'restart_camera').exists():
                                (live / 'restart_camera').touch()
                    if proc.wait(timeout=2) or not (live / 'restart_camera').exists():
                        raise RuntimeError('load did not cover interruption')
                finally:
                    if proc.poll() is None:
                        proc.kill()
                        proc.wait()
        except Exception as error:
            errors.append(error)

    task = threading.Thread(target=stress)
    task.start()
    try:
        supervise(folder, live, 'restart', 'moving')
    finally:
        cancel.set()
        task.join()
    if errors:
        raise errors[0]
    log = live / 'cctv_again.log'
    until(lambda: log.exists() and 'confirmed=NOT_WORN' in log.read_text(errors='replace'), 65)
    report = verify(folder)
    marks = {row['event']: row for row in report['evidence']}
    report['checks']['camera_recovered_locked'] = (
        'camera_recovered' in marks and 'locked' in marks
        and marks['locked']['mono'] - marks['camera_recovered']['mono'] >= 6.99
        and marks['locked']['decision']['camera'] == 'ok')
    paused = float((live / 'paused').read_text())
    interrupted = marks['camera_paused']
    samples = [json.loads(line) for line in (folder / 'load.jsonl').read_text().splitlines()]
    report['pause_mono'] = paused
    report['checks']['moving_under_load'] = (
        marks['outbound']['mono'] <= paused <= interrupted['mono']
        and interrupted['speed'] > .02 and interrupted['phase'] == 'moving'
        and any(paused <= row['mono'] <= interrupted['mono'] and row['cpu'] > 100
                for row in samples))
    report['passed'] = all(report['checks'].values())
    report['load'] = [{'n_prompt': r['n_prompt'], 'n_gen': r['n_gen'],
                       'avg_ts': r['avg_ts']} for r in json.loads((folder / 'bench.json').read_text())]
    return report


def main(root, mode):
    if not isolated(os.environ) or os.getenv('P2_GAZEBO') != '1' or os.getenv('P0_RESILIENCE') != '1':
        raise SystemExit('isolated P2 only')
    live = root / 'live'
    if not live.is_dir() or (live / 'stop').exists() or mode not in ('combined', 'blocked'):
        raise SystemExit('requires a live P2 world')
    folder = root / mode / ('restart-moving' if mode == 'combined' else 'wall-return')
    folder.mkdir()
    if mode == 'combined':
        result = combined(folder, live)
    else:
        supervise(folder, live, 'wall', 'return')
        result = verify(folder)
        with sqlite3.connect((folder / 'mission.db').as_uri() + '?mode=ro', uri=True) as db:
            snapshots = [json.loads(row[0]) for row in db.execute(
                'SELECT snapshot FROM events ORDER BY seq')]
        state = snapshots[-1]
        result['checks']['timeout_cancel_confirmed'] = (
            state['reason'] == 'return_timeout' and state['phase'] == 'failed'
            and state['recovering'] and state['result'] == 'canceled'
            and state['stop_ns'] > state['result_ns'] >= state['cancel_ns']
            and state['cancel_ns'] - state['claim_ns'] >= 45_000_000_000)
        result['passed'] = all(result['checks'].values())
    (folder / 'checks.json').write_text(json.dumps(result, ensure_ascii=False, indent=2))
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    sys.exit(main(Path(sys.argv[1]).resolve(), sys.argv[2]))
