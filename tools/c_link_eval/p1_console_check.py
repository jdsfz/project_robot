"""Read only the local D HTTP state during an isolated P1 delivery."""
import http.client
import json
import os
from pathlib import Path
import sys
import time

from p1_telemetry import isolated


def fetch(port, path):
    conn = http.client.HTTPConnection('127.0.0.1', port, timeout=2)
    try:
        conn.request('GET', '/api/' + path)
        reply = conn.getresponse()
        data = reply.read()
        return data if reply.status == 200 else b''
    finally:
        conn.close()


def verified(rows, images):
    modes = {r['battery_mode'] for r in rows if r['onboard_block'] == 'battery_' +
             str(r['battery_mode']) and r['onboard_block'] in (r['onboard_reasons'] or [])}
    if not (modes >= {'unknown', 'charging', 'insufficient_return'} and len(images) == 3):
        return False
    return any(r['mission_id'] and r['phase'] == 'moving'
               and (r['onboard_decision'] or {}).get('mission_id') == r['mission_id']
               and r['telemetry'] == 'ok' and r['cctv'] == 'ok' for r in rows)


def main(root, port, tcp):
    if not isolated(os.environ):
        raise SystemExit('localhost Gazebo only')
    rows = []
    images = {}
    deadline = time.monotonic() + 150
    while time.monotonic() < deadline and not (root / 'done').exists():
        time.sleep(0.2)
        try:
            state = json.loads(fetch(port, 'state'))
            link = state['mission_link']
            item = state['shared']['mission']
            if not (state['mock']['mission_link'] is False and link['kind'] == 'tcp'
                    and link['port'] == tcp and link['env'] == 'gazebo'
                    and link['status'] == 'connected' and item['status'] == 'ok'):
                continue
            value = item['value']
            row = {k: value.get(k) for k in (
                'mission_id', 'phase', 'battery_mode', 'hold_reason', 'onboard_block',
                'onboard_reasons', 'onboard_decision')}
            row['telemetry'] = state['input_link']['status']
            row['cctv'] = state['shared']['cctv_observations']['status']
            if not rows or rows[-1] != row:
                rows.append(row)
                print(json.dumps(row), flush=True)
            for path in ('map.png', 'camera.jpg?robot=r1', 'cctv.jpg'):
                if path not in images:
                    data = fetch(port, path)
                    if data.startswith(b'\x89PNG' if path.endswith('png') else b'\xff\xd8'):
                        images[path] = len(data)
        except (OSError, ValueError, KeyError, http.client.HTTPException):
            continue
    ok = verified(rows, images)
    (root / 'console.json').write_text(json.dumps(dict(passed=ok, tcp=tcp, images=images,
                                                       samples=rows), indent=2))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main(Path(sys.argv[1]), int(sys.argv[2]), int(os.environ['P1_MISSION_PORT'])))
