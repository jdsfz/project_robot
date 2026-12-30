"""Local read-only three-board research monitor. No ROS or control endpoints."""
import argparse
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import re
import subprocess
import threading
import time

from pi_fleet import TARGET

QUERY = """cat /sys/class/thermal/thermal_zone0/temp
awk '/MemTotal:/{t=$2} /MemAvailable:/{print int(100*(1-$2/t))}' /proc/meminfo
vcgencmd get_throttled 2>/dev/null | grep '^throttled=' || echo unknown
awk '/^cpu /{print $2+$3+$4+$5+$6+$7+$8+$9, $5+$6}' /proc/stat
ps -eo comm= | grep -Ex 'llama-server|controller_serv|planner_server|mission_node|raspbot_driver|safety_monitor|usb_cam_node_ex|device_agent|bt_navigator' || true"""
SSH = ['ssh', '-T', '-oBatchMode=yes', '-oStrictHostKeyChecking=yes',
       '-oUpdateHostKeys=no', '-oConnectTimeout=4', '-oForwardAgent=no',
       '-oClearAllForwardings=yes', '-oForwardX11=no']


def sample(cmd, previous):
    result = subprocess.run(cmd, timeout=7, capture_output=True, text=True, check=True)
    temp, memory, flag, cpu, *tasks = result.stdout.splitlines()
    total, idle = map(int, cpu.split())
    use = None
    if previous and total > previous[0]:
        use = round(100 * (1 - (idle - previous[1]) / (total - previous[0])))
    if not re.fullmatch('throttled=0x[0-9a-fA-F]+', flag):
        flag = '조회 불가'
    return dict(temp=round(int(temp)/1000, 1), mem=int(memory), cpu=use,
                flag=flag.replace('throttled=', ''), tasks=tasks), (total, idle)


def monitor(name, cmd, history):
    previous = None
    while True:
        try:
            row, previous = sample(cmd, previous)
        except (OSError, subprocess.SubprocessError, ValueError):
            row, previous = {}, None
        row.update(ts=int(time.time()))
        history.append(row)
        print(json.dumps(dict(device=name, **row)), flush=True)
        time.sleep(4)


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.headers.get('Host') not in ('127.0.0.1:18769', 'localhost:18769'):
            return self.send_error(403)
        if self.path == '/':
            data = Path(__file__).with_suffix('.html').read_bytes()
            mime = 'text/html'
        elif self.path == '/status':
            data = json.dumps({name: list(rows) for name, rows in self.server.data.items()}).encode()
            mime = 'application/json'
        else:
            return self.send_error(404)
        self.send_response(200)
        self.send_header('Content-Type', mime + '; charset=utf-8')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def log_message(self, *args):
        pass


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for role in ('robot', 'sub', 'cctv'):
        parser.add_argument('--'+role, required=True)
    args = parser.parse_args()
    if not all(TARGET.fullmatch(v) for v in vars(args).values()):
        parser.error('Use [user@]host')
    server = ThreadingHTTPServer(('127.0.0.1', 18769), Handler)
    server.data = {}
    for name, target in vars(args).items():
        cmd = SSH + (['-J', args.robot] if name == 'sub' else []) + ['--', target, QUERY]
        rows = server.data[name] = deque(maxlen=90)
        threading.Thread(target=monitor, args=(name, cmd, rows), daemon=True).start()
    server.serve_forever()
