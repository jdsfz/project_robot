"""Cross-check P0 trial telemetry against persisted mission events (read-only)."""
import json
import math
from pathlib import Path
import sqlite3
import sys


def local_evidence(row, action):
    d = row.get('decision', {})
    trace = d.get('last_local') or {}
    facts = trace.get('facts', {})
    return (d.get('local_backend') == 'llama.cpp' and d.get('local_file', '').endswith('.gguf')
            and d.get('local') == trace.get('verdict') == action
            and trace.get('elapsed_ms', 0) > 0
            and 0 <= row['mono'] - trace.get('finished_mono', -100) <= 60
            and facts.get('internet_ok') == d.get('internet_ok')
            and facts.get('cctv_ok') == d.get('cctv_ok')
            and facts.get('at_base') == d.get('at_base')
            and facts.get('has_candidate') == bool(d.get('candidate_id'))
            and facts.get('has_mission') == bool(d.get('mission_id'))
            and facts.get('phase') == (d.get('phase') or 'none'))


def summarize(path, *, simulated=False):
    rows = [json.loads(line) for line in (path / 'events.jsonl').read_text().splitlines()]
    db = sqlite3.connect((path / 'mission.db').resolve().as_uri() + '?mode=ro', uri=True)
    try:
        events = [(e, json.loads(s)) for e, s in db.execute(
            'SELECT event, snapshot FROM events ORDER BY seq')]
        checks = list(db.execute('SELECT observation,result FROM ppe_rechecks WHERE mission=? ORDER BY seq',
                                 (events[-1][1]['mid'],))) if (
            events and db.execute("SELECT name FROM sqlite_master WHERE name='ppe_rechecks'").fetchone()) else []
    finally:
        db.close()
    if not events or not rows:
        return dict(case=path.name, passed=False, error='missing evidence')
    last = events[-1][1]
    mid = last['mid']
    labels = [e for e, _ in events]
    marks = {r['event']: r for r in rows if r['event'] != 'sample'}
    ready = marks.get('ready', {}).get('decision', {})
    home = marks.get('home', rows[-1])
    error = math.hypot(home['x'] + 1.6, home['y'] - 2.9)
    stopped = (home['valid'] and home['speed'] < .02 and abs(home['turn']) < .05 and
               abs(home['v']) < .02 and abs(home['w']) < .05)
    claims = [s['point'] for e, s in events if e == 'claim']
    consistent = (all(s['mid'] == mid for _, s in events)
                  and all(r.get('mid') in ('', None, mid) for r in rows))
    api = (ready.get('model') == 'claude-haiku-5-5' and ready.get('api') == 'proceed'
           and ready.get('action') == 'proceed' and ready.get('link_ok') is True
           and ready.get('candidate_id', '').startswith('cctv_0/'))
    local = (ready.get('local_backend') == 'llama.cpp' and ready.get('local') == 'proceed'
             and ready.get('action') == 'proceed' and ready.get('link_ok') is True
             and ready.get('candidate_id', '').startswith('cctv_0/')
             and local_evidence(marks['ready'], 'proceed'))
    permitted = api
    if ready.get('model') == 'local-only':
        permitted = (local and ready.get('api') == 'unavailable'
                     and ready.get('reason', '').startswith('local '))
    elif ready.get('local_backend') == 'llama.cpp':
        permitted = api and local
    if simulated:
        permitted = (ready.get('model') == 'simulated' and ready.get('sim') is True
                     and ready.get('api') == ready.get('action') == 'proceed'
                     and ready.get('link_ok') is True
                     and ready.get('candidate_id', '').startswith('cctv_0/'))
    returned = (consistent and stopped and error < .2 and home['nav'] == 2
                and home['phase'] == last['phase'] and labels[-2:] == ['success', 'stopped']
                and claims == ['handover', 'base'])
    if path.name.startswith('link_up'):
        locked = marks.get('locked', {})
        ok = (locked and not locked['decision']['link_ok'] and stopped
              and locked['mono'] - marks.get('interrupted', locked)['mono'] >= 7
              and claims == ['handover'] and 'canceled' in labels
              and last['phase'] == 'cancelled'
              and all(not r['decision']['link_ok'] and r['speed'] < .02 and abs(r['v']) < .02
                      and abs(r['w']) < .05 and abs(r['turn']) < .05
                      for r in rows if r['mono'] >= marks['interrupted']['mono']))
    elif path.name.startswith('normal'):
        # Additional stop confirmations may arrive while waiting for the operator.
        sequence = [e for i, e in enumerate(labels)
                    if not (i and e == labels[i-1] == 'stopped')]
        target = '/'.join(map(str, events[0][1].get('target', ())))
        ok = (returned and last['phase'] == 'completed' and last.get('received') is True
              and sequence == ['approve', 'claim', 'accepted', 'success', 'stopped',
                               'receive', 'claim', 'accepted', 'success', 'stopped']
              and ready.get('candidate_id') == target and 'home' in marks
              and home['mid'] == mid and marks.get('receipt', {}).get('mid') == mid
              and any(result in ('worn', 'not_worn') for _, result in checks)
              and all(obs.startswith('raspbot_cam_0-') for obs, _ in checks))
    else:
        key = path.name.split('-')[0]
        fault = marks.get('interrupted', {}).get('decision', {})
        expected = 'internet_ok' if key == 'internet' else 'cctv_ok'
        ok = (returned and last['phase'] == 'unreceived' and fault.get(expected) is False
              and fault.get('action') == 'return_base' and 'receive' not in labels
              and 'return_unreceived' in labels
              and 'stopped' in labels[:labels.index('return_unreceived')])
        if key == 'both':
            ok = (ok and fault.get('internet_ok') is False
                  and fault.get('cctv_ok') is False)
        if path.name.endswith('receipt'):
            ok = ok and marks.get(('internet' if key == 'both' else key) + '=False', {}).get('phase') == 'receipt'
        if path.name.endswith('moving'):
            ok = ok and 'canceled' in labels and labels.index('canceled') < labels.index('stopped')
    if ready.get('local_backend') == 'llama.cpp':
        ok = ok and all(r['decision'].get('local_file') == ready['local_file']
                        and r['decision'].get('local_backend') == 'llama.cpp'
                        for r in rows if r['mono'] >= marks['ready']['mono'])
    supporting = []
    local_offline = None
    if path.name.startswith('internet-') and ready.get('local_backend') == 'llama.cpp':
        offline = [r for r in rows if r.get('decision', {}).get('internet_ok') is False]
        local_offline = dict(
            return_seen=any(local_evidence(r, 'return_base') and not r['decision']['at_base']
                            and r['decision']['action'] == 'return_base' for r in offline),
            hold_seen=any(local_evidence(r, 'hold') and r['decision']['at_base']
                          and r['decision']['action'] == 'hold' for r in offline),
            api_blocked=bool(offline) and all(r['decision'].get('api') == 'unavailable' for r in offline))
        for action in ('return_base', 'hold'):
            first = next((r for r in offline if r['decision']['action'] == action
                          and local_evidence(r, action)), None)
            if first:
                supporting.append(first)
        ok = ok and all(local_offline.values())
    return dict(case=path.name, offline=local_offline, mission_id=mid, passed=bool(ok and permitted and consistent), local_proceed=local,
                phase=last['phase'], reason=last['reason'], api_proceed=api,
                events=labels, claims=claims, rechecks=checks, returned=returned,
                stopped=stopped, base_error_m=round(error, 4), sim_s=round(
                    home['sim'] - marks.get('ready', rows[0])['sim'], 3),
                elapsed_s=round(home['mono'] - marks.get('ready', rows[0])['mono'], 3),
                evidence=[r for r in rows if r['event'] != 'sample' or r in supporting])


if __name__ == '__main__':
    simulated = sys.argv[2:] == ['--simulated-retest']
    results = [summarize(path.parent, simulated=simulated)
               for path in sorted(Path(sys.argv[1]).glob('*/events.jsonl'))]
    print(json.dumps(results, ensure_ascii=False, indent=2))
    sys.exit(0 if results and all(r['passed'] for r in results) else 1)
