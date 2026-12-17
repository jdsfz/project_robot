"""
Rehearsal stand-in for part A. It moves nothing and talks only JSON strings.

/mission_demo/command in, /mission_demo/status out. MockA holds the logic and has
no ROS dependency; main() wraps it in a node.

Per goal: accepted, then success (or canceled), then stopped with a strictly later
stamp. While idle, stopped is repeated for the last ended goal so that C always
has fresh stop evidence. A goal ID is executed at most once per session.
"""

import json
import math
import time
import uuid

NS_PER_SEC = 1_000_000_000
MAX_COMMAND_CHARS = 4096
MAX_GOALS = 256
CLOCK_START_NS = 100 * NS_PER_SEC
CLOCK_PERIOD_SEC = 0.01     # 100 Hz
CLOCK_TOPIC = '/mission_demo/clock'


class DemoClock:
    """Private demo time from 100 s on the monotonic clock; wall-clock steps cannot reach it."""

    def __init__(self, monotonic_ns=time.monotonic_ns, start_ns=CLOCK_START_NS):
        self._monotonic_ns = monotonic_ns
        self._base = monotonic_ns()
        self._start_ns = start_ns

    def now_ns(self):
        return self._start_ns + max(0, self._monotonic_ns() - self._base)


def parse_command(text):
    """Return (kind, goal, session), or None for anything malformed."""
    if not isinstance(text, str) or len(text) > MAX_COMMAND_CHARS:
        return None
    try:
        data = json.loads(text)
    except (ValueError, RecursionError):
        return None
    if not isinstance(data, dict) or data.get('kind') not in ('move', 'cancel'):
        return None
    goal, session = data.get('goal'), data.get('session')
    if not all(isinstance(v, str) and v and v.isprintable() for v in (goal, session)):
        return None
    return data['kind'], goal, session


class MockA:
    """One simulated robot session. Every time argument is ROS clock ns."""

    def __init__(self, travel_sec=1.0, session=None, max_goals=MAX_GOALS):
        if (isinstance(travel_sec, bool) or not isinstance(travel_sec, (int, float))
                or not math.isfinite(travel_sec) or travel_sec < 0):
            raise ValueError('travel_sec must be a finite number >= 0')
        self.session = session or 'mock-a-' + uuid.uuid4().hex
        self.travel_ns = int(travel_sec * NS_PER_SEC)
        self.max_goals = max_goals
        self.goals = {}         # goal -> 'active', 'canceling' or its final event
        self.active = None
        self.due_ns = 0
        self.event_ns = 0       # stamp of the last accepted or final event
        self.stopped_for = None

    def _event(self, event, goal, now):
        return {'event': event, 'session': self.session, 'goal': goal, 'stamp_ns': now}

    def command(self, text, now):
        """Handle one command message and return the status events to publish now."""
        parsed = parse_command(text)
        if parsed is None or now <= 0:
            return []
        kind, goal, session = parsed
        if session != self.session:
            # Answered under our own session, so it cannot match a goal of the old one.
            return [self._event('rejected', goal, now)]
        state = self.goals.get(goal)
        if kind == 'cancel':
            if state == 'active':
                self.goals[goal] = 'canceling'
            elif state is None and len(self.goals) < self.max_goals:
                # Cancel overtook its move: remember it so the move never starts.
                self.goals[goal] = 'canceled'
                return [self._event('canceled', goal, now)]
            return []
        if state is not None:
            return []  # Duplicate delivery, or a move for a goal already ended.
        if len(self.goals) >= self.max_goals:
            return [self._event('rejected', goal, now)]
        if self.active is not None:
            self.goals[goal] = 'rejected'
            return [self._event('rejected', goal, now)]
        self.goals[goal] = 'active'
        self.active, self.stopped_for = goal, None
        self.due_ns, self.event_ns = now + self.travel_ns, now
        return [self._event('accepted', goal, now)]

    def tick(self, now):
        """Advance to now and return the status events to publish, heartbeat first."""
        if now <= 0:
            return []
        out = [self._event('heartbeat', '', now)]
        if now <= self.event_ns:
            return out  # Never give two steps of a goal the same stamp.
        if self.active is not None:
            canceling = self.goals[self.active] == 'canceling'
            if canceling or now >= self.due_ns:
                result = 'canceled' if canceling else 'success'
                self.goals[self.active] = result
                out.append(self._event(result, self.active, now))
                self.stopped_for, self.active, self.event_ns = self.active, None, now
        elif self.stopped_for is not None:
            out.append(self._event('stopped', self.stopped_for, now))
        return out


def main(args=None):
    import rclpy
    from rclpy.clock import Clock as RosClock, ClockType
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rosgraph_msgs.msg import Clock as ClockMsg
    from std_msgs.msg import String

    class MockANode(Node):

        def __init__(self):
            super().__init__('mock_a')
            travel = self.declare_parameter('travel_sec', 1.0).value
            self.mock = MockA(travel)
            self.demo_clock = None
            if self.declare_parameter('publish_clock', False).value:
                # Only for the isolated demo. Never the global /clock; launch remaps
                # this node's own /clock subscription to the same private topic.
                self.demo_clock = DemoClock()
                self.clock_pub = self.create_publisher(ClockMsg, CLOCK_TOPIC, 10)
                self.create_timer(CLOCK_PERIOD_SEC, self.on_clock,
                                  clock=RosClock(clock_type=ClockType.STEADY_TIME))
            self.pub = self.create_publisher(String, '/mission_demo/status', 50)
            self.create_subscription(String, '/mission_demo/command', self.on_command, 10)
            self.create_timer(0.1, self.on_timer)
            self.get_logger().info(
                f'MOCK A, no motion: session={self.mock.session} travel_sec={travel} '
                f'publish_clock={self.demo_clock is not None}')

        def on_clock(self):
            ns = self.demo_clock.now_ns()
            msg = ClockMsg()
            msg.clock.sec, msg.clock.nanosec = divmod(ns, NS_PER_SEC)
            self.clock_pub.publish(msg)

        def send(self, events):
            for event in events:
                if event['event'] not in ('heartbeat', 'stopped'):
                    self.get_logger().info(
                        f"goal={event['goal']} phase={event['event']} "
                        f"session={event['session']}")
                self.pub.publish(String(data=json.dumps(event)))

        def on_command(self, msg):
            if parse_command(msg.data) is None:
                self.get_logger().warning('malformed command ignored')
                return
            self.send(self.mock.command(msg.data, self.get_clock().now().nanoseconds))

        def on_timer(self):
            self.send(self.mock.tick(self.get_clock().now().nanoseconds))

    rclpy.init(args=args)
    node = None
    try:
        node = MockANode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
