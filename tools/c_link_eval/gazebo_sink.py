"""Gazebo-only writer. EOF from a lost PC relay must also clear the last twist."""
import json
import signal
import sys
import time

from sight_io import Lines


def forward(node, cls, lines, ttl, ready):
    pub = node.advertise('/cmd_vel', cls)
    try:
        end = time.monotonic() + 5
        while not pub.has_connections():
            if time.monotonic() >= end:
                raise TimeoutError('Gazebo command subscriber not found')
            time.sleep(.01)
        # First discovery may take seconds. Finish before starting the watchdog.
        writers, readers = node.topic_info('/cmd_vel')
        if len(writers) != 1 or len(readers) != 1:
            raise RuntimeError('virtual chassis link changed')
        ready()
        deadline = time.monotonic() + ttl
        while True:
            raw = lines.read(1024, deadline)
            if not raw:
                return
            expires, x, y, yaw = json.loads(raw)
            now = time.monotonic()
            if not now < min(deadline, expires):
                raise TimeoutError('expired Gazebo command')
            msg = cls()
            msg.linear.x, msg.linear.y, msg.angular.z = x, y, yaw
            if not pub.publish(msg):
                raise RuntimeError('Gazebo command failed')
            deadline = now + ttl
    finally:
        pub.publish(cls())


def shutdown(*_):
    raise SystemExit(1)


if __name__ == '__main__':
    from gz.msgs10.twist_pb2 import Twist
    from gz.transport13 import Node
    signal.signal(signal.SIGHUP, shutdown)
    signal.signal(signal.SIGTERM, shutdown)
    forward(Node(), Twist, Lines(sys.stdin.buffer), float(sys.argv[1]),
            lambda: print('ready', flush=True))
