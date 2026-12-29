"""Run P1 delivery with a temporary loopback HTTP outage and check replay."""
import json
import os
from pathlib import Path
import sqlite3
import subprocess
import sys
import threading
import time

from p1_telemetry import isolated
from robot_mission.decision_feed import FeedStore, make_server


def main(root):
    if not isolated(os.environ):
        raise SystemExit('isolated Gazebo only')
    root.mkdir()
    spool = root / 'pending.sqlite'
    records = []

    def serve(port):
        store = FeedStore(journal=records.append)
        store.remember({row['session']: row['seq'] for row in records})
        web = make_server(port=port, store=store)
        threading.Thread(target=web.serve_forever, args=(0.05,), daemon=True).start()
        return web

    def pending():
        if not spool.exists():
            return []
        with sqlite3.connect(spool.as_uri() + '?mode=ro', uri=True) as db:
            return [r[0] for r in db.execute('SELECT seq FROM outbox ORDER BY id')]

    def wait(check):
        deadline = time.monotonic() + 35
        while not check():
            if trial.poll() is not None or time.monotonic() >= deadline:
                raise RuntimeError('outage trial timed out or ended prematurely')
            time.sleep(0.05)

    web = serve(0)
    port = web.server_address[1]
    trial = None
    try:
        trial = subprocess.Popen(['bash', 'tools/c_link_eval/p1_trial.sh',
                                  str(root / 'delivery'), 'p1_delivery'],
                                 env=dict(os.environ, P0_RESILIENCE='1', P0_AUDIT_PORT=str(port),
                                          C_DECISION_SPOOL=str(spool)))
        wait(lambda: records and not pending())
        web.shutdown()
        web.server_close()
        web = None
        wait(lambda: len(pending()) >= 2)
        retained = pending()
        web = serve(port)
        wait(lambda: not pending())
        delivery_exit = trial.wait(timeout=160)
        received = [row['seq'] for row in records]
        ok = (not pending() and set(retained) <= set(received)
              and received == list(range(1, len(received) + 1)))
        print(json.dumps(dict(passed=ok and delivery_exit == 0, replay_ok=ok,
                              delivery_exit=delivery_exit, offline=retained, received=received,
                              remaining=pending(), duplicates=len(received) - len(set(received)))))
        return 0 if ok and delivery_exit == 0 else 1
    finally:
        if trial and trial.poll() is None:
            trial.terminate()
            trial.wait(timeout=100)
        if web:
            web.shutdown()
            web.server_close()


if __name__ == '__main__':
    sys.exit(main(Path(sys.argv[1]).resolve()))
