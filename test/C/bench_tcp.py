#!/usr/bin/env python3
"""
D TCP link latency benchmark for the C mission node (C-owned test tool, loopback only).

Starts a real MissionNode (env=mock, in-memory DB, d_tcp_enable, a free port on
127.0.0.1), spins it in a thread like main() does, and sends N sequential auto_off
requests (always answered, nothing moves). It measures, on the client, the time from
writing a request line to reading its reply line: loopback round trip including the
server thread, the executor queue and the reply flush.

    source /opt/ros/jazzy/setup.bash && source install/setup.bash
    python3 test/C/bench_tcp.py [-n 200] [--pkg DIR]

--pkg puts DIR first on sys.path, so a saved copy of robot_mission (the code before
a change) runs with the same script. Requests are spaced by a random 0-100 ms so
they do not lock to the 0.1 s timer phase. Results (median, p90, max ms) go to
stdout; see test/C/TCP성능.md for the numbers measured on 12-21.
"""

import argparse
import itertools
import json
import random
import socket
import statistics
import sys
import threading
import time


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('-n', type=int, default=200)
    ap.add_argument('--pkg', help='directory holding a robot_mission package to test')
    ap.add_argument('--seed', type=int, default=1)
    args = ap.parse_args()
    if args.pkg:
        sys.path.insert(0, args.pkg)
    import rclpy
    from rclpy.executors import SingleThreadedExecutor

    from robot_mission import mission_node

    rclpy.init(args=['--ros-args', '-p', 'd_tcp_enable:=true', '-p', 'd_tcp_port:=0'])
    node = mission_node.MissionNode()
    print(f'robot_mission from {mission_node.__file__}')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    stop = threading.Event()

    def spin():
        while not stop.is_set():
            executor.spin_once(timeout_sec=0.1)
    spinner = threading.Thread(target=spin, daemon=True)
    spinner.start()

    host, port = node.d_server.address
    sock = socket.create_connection((host, port))
    sock.settimeout(5.0)
    buf = b''

    def read_until(pred):
        nonlocal buf
        while True:
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                msg = json.loads(line)
                if pred(msg):
                    return msg
            buf += sock.recv(65536)

    read_until(lambda m: m.get('type') == 'hello')
    rng = random.Random(args.seed)
    rtt = []
    for i in itertools.count():
        if i >= args.n:
            break
        time.sleep(rng.uniform(0.0, 0.1))
        rid = f'bench-{i}'
        line = json.dumps({'v': 1, 'type': 'request', 'sent_ms': int(time.time() * 1000),
                           'request_id': rid, 'kind': 'auto_off', 'mission_id': '',
                           'operator': 'bench', 'robot_id': None, 'args': {}})
        t0 = time.perf_counter()
        sock.sendall(line.encode() + b'\n')
        read_until(lambda m, rid=rid: m.get('type') in ('c_reply', 'error')
                   and m.get('request_id') == rid)
        rtt.append((time.perf_counter() - t0) * 1000)
    sock.close()
    stop.set()
    spinner.join(1.0)
    node.close_d_link()
    node.bridge.close()
    node.destroy_node()
    rclpy.try_shutdown()
    rtt.sort()
    p90 = rtt[int(0.9 * (len(rtt) - 1))]
    print(f'n={len(rtt)} request->reply ms: median {statistics.median(rtt):.1f} '
          f'p90 {p90:.1f} max {rtt[-1]:.1f} min {rtt[0]:.1f}')


if __name__ == '__main__':
    main()
