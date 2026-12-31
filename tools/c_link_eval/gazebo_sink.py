"""Gazebo-only writer. EOF from a lost PC relay must also clear the last twist."""
# 중계가 끊기거나 늦어도 마지막 속도가 남지 않도록 Gazebo 쓰기를 별도 프로세스로 둔다.
# gazebo_loop.py 를 거쳐 Gazebo 통합 진단과 Sync 01(CCTV 제외)이 함께 쓴다.
import json
import signal
import sys
import time

from sight_io import Lines, raw_clock


def forward(node, cls, lines, ttl, ready, clock=time.monotonic, limit=None):
    """ttl 동안 새 명령이 없으면 0을 낸다. limit 을 주면 0을 낸 뒤에도 limit 까지는 새 명령을 받는다.

    limit 이 없으면 ttl 에서 0을 내고 바로 끝낸다(Sync 01 과 기존 동작).
    """
    limit = ttl if limit is None else limit
    if not 0 < ttl <= limit:
        raise ValueError('watchdog must not exceed the response limit')
    pub = node.advertise('/cmd_vel', cls)
    try:
        end = clock() + 5
        while not pub.has_connections():
            if clock() >= end:
                raise TimeoutError('Gazebo command subscriber not found')
            time.sleep(.01)
        # First discovery may take seconds. Finish before starting the watchdog.
        writers, readers = node.topic_info('/cmd_vel')
        if len(writers) != 1 or len(readers) != 1:
            raise RuntimeError('virtual chassis link changed')
        ready()
        now = clock()
        stop, deadline = now + ttl, now + limit
        while True:
            try:
                raw = lines.read(1024, stop)
            except TimeoutError:
                if stop >= deadline:
                    raise
                # 정지 감시: 마지막 속도를 남기지 않는다. 응답 기한 전의 새 명령만 다시 받는다.
                if not pub.publish(cls()):
                    raise RuntimeError('Gazebo command failed')
                print(f'gazebo_sink watchdog zero after {ttl*1000:.0f}ms, '
                      f'accepting until {limit*1000:.0f}ms', file=sys.stderr, flush=True)
                stop = deadline
                continue
            if not raw:
                return
            expires, x, y, yaw = json.loads(raw)
            now = clock()
            if not now < min(deadline, expires):
                raise TimeoutError('expired Gazebo command')
            msg = cls()
            msg.linear.x, msg.linear.y, msg.angular.z = x, y, yaw
            if not pub.publish(msg):
                raise RuntimeError('Gazebo command failed')
            stop, deadline = now + ttl, now + limit
    finally:
        pub.publish(cls())


def shutdown(*_):
    raise SystemExit(1)


if __name__ == '__main__':
    from gz.msgs10.twist_pb2 import Twist
    from gz.transport13 import Node
    signal.signal(signal.SIGHUP, shutdown)
    signal.signal(signal.SIGTERM, shutdown)
    # gazebo_sink.py TTL [--raw | LIMIT]. --raw 는 Sync 01, LIMIT 은 CCTV 포함 통합 진단의 응답 기한.
    args = sys.argv[2:]
    raw = args == ['--raw']
    limit = None
    if args and not raw:
        (text,) = args
        limit = float(text)
    clock = raw_clock if raw else time.monotonic
    forward(Node(), Twist, Lines(sys.stdin.buffer, clock), float(sys.argv[1]),
            lambda: print('ready', flush=True), clock, limit)
