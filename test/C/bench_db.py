#!/usr/bin/env python3
"""
C mission SQLite hot-path benchmark (no ROS, no robot).

Drives MissionBridge with the same fake inputs as the unit tests (test_mission_node.Run)
and counts the SQL statements the Controller's connection runs, per kind, plus the wall
time of the loop. The same workloads run on any copy of the package, so a baseline copy
and the working tree can be compared:

  python3 test/C/bench_db.py                                   # src/robot_mission
  python3 test/C/bench_db.py --src /path/to/baseline/robot_mission

Workloads (each ITER steps of 0.1 s of C's clock, file database in a temp dir):
  idle            no mission: tick + heartbeat + B frame per step
  moving          handover goal accepted, A silent apart from heartbeats
  estop_moving    return goal live, A's e-stop on: + on_estop(True) 2.5x per step
                  (RobotStatus 5 Hz + /safety/stop_reason 20 Hz arrive as 25 reports/s)
  estop_wait      return waiting for the operator after the e-stop, e-stop still on
"""

import argparse
import collections
import json
import os
from pathlib import Path
import sys
import tempfile
import time

ITER = 600   # 60 s at 10 Hz


def load(src):
    sys.path[:0] = [str(src), str(src / 'test')]
    import test_mission_node as tm   # noqa: E402 - after the path is set
    return tm


class Counter:
    def __init__(self, db):
        self.kinds = collections.Counter()
        db.set_trace_callback(self.trace)

    def trace(self, sql):
        word = sql.lstrip().split(None, 1)[0].upper() if sql.strip() else ''
        if word == 'BEGIN':
            word = 'BEGIN ' + ('IMMEDIATE' if 'IMMEDIATE' in sql.upper() else 'DEFERRED')
        self.kinds[word] += 1


def estop(r, active):
    r.bridge.on_estop(active, r.now, r.mono)


def setup(tm, name, path):
    r = tm.Run(path)
    r.step()
    if name == 'idle':
        return r
    assert r.approve()[0]
    r.reply('accepted')
    if name == 'moving':
        return r
    tm._receipt(r)
    estop(r, False)
    assert r.bridge.receive(r.now, r.mono)[0]
    r.reply('accepted')
    estop(r, True)
    if name == 'estop_moving':
        return r
    r.reply('canceled')
    r.reply('stopped')
    assert r.state.phase == 'operator_wait', r.state.phase
    return r


def run(tm, name, path):
    r = setup(tm, name, path)
    phase_before = r.state.phase if r.state else 'none'
    count = Counter(r.bridge.controller.db)
    t0 = time.perf_counter()
    for i in range(ITER):
        r.step()                          # heartbeat + frame
        r.bridge.tick(r.now, r.mono)
        if name.startswith('estop'):
            for _ in range(3 if i % 2 else 2):
                estop(r, True)
    elapsed = time.perf_counter() - t0
    r.bridge.controller.db.set_trace_callback(None)
    phase_after = r.state.phase if r.state else 'none'
    out = {'workload': name, 'iterations': ITER, 'phase': [phase_before, phase_after],
           'sent': [c['kind'] for c in r.sent][-3:], 'ms_total': round(elapsed * 1e3, 1),
           'us_per_step': round(elapsed * 1e6 / ITER, 1),
           'statements': dict(sorted(count.kinds.items())),
           'statements_per_step': round(sum(count.kinds.values()) / ITER, 2)}
    r.bridge.close()
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--src', default=str(Path(__file__).resolve().parents[2]
                                         / 'src' / 'robot_mission'))
    ap.add_argument('--repeat', type=int, default=3)
    args = ap.parse_args()
    tm = load(Path(args.src))
    results = []
    for name in ('idle', 'moving', 'estop_moving', 'estop_wait'):
        best = None
        for k in range(args.repeat):
            with tempfile.TemporaryDirectory() as d:
                res = run(tm, name, os.path.join(d, 'm.db'))
            if best is None or res['ms_total'] < best['ms_total']:
                best = res
        results.append(best)
    print(json.dumps({'src': args.src, 'results': results}, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main()
