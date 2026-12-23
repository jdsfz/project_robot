"""
C(임무) 생존 신호가 끊기면 Nav2 목표를 모두 취소한다 (T-C-15, C-A3.3 C 제안값).

입력  /mission/heartbeat (std_msgs/String "세션 번호", C 제안 5 Hz)
      /navigate_to_pose/_action/status
      /navigate_to_pose/_action/feedback
출력  /navigate_to_pose/_action/cancel_goal 호출 (goal_id 0·stamp 0 = 전체 취소)
      /nav/stalled (std_msgs/Bool, transient local)  bt_navigator 무응답 여부 (C-A8 #3)
      bt_navigator 무응답이면 stall_actions(/follow_path 등)의 cancel_goal 전체 취소

- 신호를 한 번이라도 받은 뒤에만 감시한다. 처음부터 안 오면 아무것도 안 한다.
- 시한은 받은 쪽 단조 시계로 잰다 (벽시계 건너뜀에 잘못 걸리지 않게, C-A3.3 #4).
- 세션이 바뀌면 신호가 안 끊겼어도 이전 C가 죽은 것으로 보고 취소한다 (#2).
- 끊긴 동안 진행 중인 목표가 보이면 retry_period 마다 다시 취소한다.
  신호가 돌아와도 목표를 다시 보내지 않는다 (취소했으므로 이어갈 목표가 없음, #7).
- bt_navigator 무응답 (C-A8 #3): 목표 진행 중 feedback 이 stall_timeout 넘게 안 오거나,
  /navigate_to_pose 취소에 cancel_timeout 안에 답이 없으면, 멈춘 bt_navigator 를 거치지 않고
  살아 있는 controller_server·behavior_server 의 목표를 직접 취소한다. 속도 차단은 C-A9 뒤.
shortcut: 공용 메시지 합의 전이라 std_msgs/String 으로 받음. 합의되면 새 메시지로 바꿈.
"""
import signal
import time

from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, String

ACTIVE = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING)


def parse_beat(text):
    """'세션 번호' → (세션, 번호). 형식이 틀리면 None."""
    parts = text.split()
    if len(parts) != 2 or not parts[1].isdigit():
        return None
    return parts[0], int(parts[1])


class MissionWatch:
    """생존 신호 판정. 상태: never(받은 적 없음) → ok ↔ lost."""

    def __init__(self, timeout):
        self.timeout = timeout
        self.state = 'never'
        self.session = None
        self.seq = None
        self.last = None

    def beat(self, session, seq, now):
        """신호 하나를 받음. 살아 있던 중 세션이 바뀌었으면 'session_changed'."""
        changed = self.state == 'ok' and session != self.session
        self.state, self.session, self.seq, self.last = 'ok', session, seq, now
        return 'session_changed' if changed else None

    def check(self, now):
        """시한을 처음 넘긴 순간 한 번만 'timeout'."""
        if self.state == 'ok' and now - self.last > self.timeout:
            self.state = 'lost'
            return 'timeout'
        return None


class NavStall:
    """목표 진행 중 feedback 끊김 또는 취소 무응답 → 멈춤. 상태: ok ↔ stalled."""

    def __init__(self, stall_timeout, cancel_timeout):
        self.stall_timeout, self.cancel_timeout = stall_timeout, cancel_timeout
        self.since = None          # 진행이 시작됐거나 마지막 feedback 을 받은 단조 시각
        self.cancel_sent = None    # 답을 기다리는 /navigate_to_pose 취소를 보낸 시각
        self.stalled = False

    def on_status(self, active, now):
        if not active:
            self.since = self.cancel_sent = None
        elif self.since is None:
            self.since = now

    def on_feedback(self, now):
        self.since = now

    def on_cancel_sent(self, now):
        if self.cancel_sent is None:
            self.cancel_sent = now

    def on_cancel_answered(self):
        self.cancel_sent = None

    def check(self, now, active):
        """멈춤으로 바뀌는 순간 원인 문자열, 풀리는 순간 'recovered', 아니면 None."""
        reason = None
        if active and self.since is not None and now - self.since > self.stall_timeout:
            reason = f'feedback {now - self.since:.2f} s 없음'
        elif self.cancel_sent is not None and now - self.cancel_sent > self.cancel_timeout:
            reason = f'취소 응답 {now - self.cancel_sent:.2f} s 없음'
        if reason and not self.stalled:
            self.stalled = True
            return reason
        if self.stalled and not active and reason is None:
            self.stalled = False
            return 'recovered'
        return None


class MissionWatchdog(Node):
    def __init__(self):
        super().__init__('mission_watchdog')
        p = {k: self.declare_parameter(k, v).value for k, v in
             (('timeout', 1.0), ('check_period', 0.05), ('retry_period', 1.0),
              ('nav_stall_check', True), ('stall_timeout', 1.0), ('cancel_timeout', 1.0),
              ('stall_actions', ['follow_path', 'spin', 'backup', 'wait']))}
        self.retry_period = p['retry_period']
        self.watch = MissionWatch(p['timeout'])
        self.active = 0
        self.last_cancel = self.last_child_cancel = -float('inf')
        self.stall = NavStall(p['stall_timeout'], p['cancel_timeout']) if p['nav_stall_check'] \
            else None
        if self.stall:
            self.child_cancel = {a: self.create_client(CancelGoal, f'{a}/_action/cancel_goal')
                                 for a in p['stall_actions']}
            self.create_subscription(NavigateToPose.Impl.FeedbackMessage,
                                     'navigate_to_pose/_action/feedback',
                                     lambda m: self.stall.on_feedback(time.monotonic()), 10)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.stalled_pub = self.create_publisher(Bool, 'nav/stalled', latched)
            self.stalled_pub.publish(Bool(data=False))
        self.cancel = self.create_client(CancelGoal, 'navigate_to_pose/_action/cancel_goal')
        self.create_subscription(String, 'mission/heartbeat', self.on_beat, 10)
        self.create_subscription(
            GoalStatusArray, 'navigate_to_pose/_action/status', self.on_nav, 10)
        # use_sim_time 과 상관없이 단조 시계로 돈다
        self.create_timer(p['check_period'], self.tick,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f'감시 시작: 시한 {p["timeout"]} s (신호를 받기 전에는 감시 안 함)')
        if self.stall:
            self.get_logger().info(f'bt_navigator 무응답 감시: feedback {p["stall_timeout"]} s, '
                                   f'취소 응답 {p["cancel_timeout"]} s, 취소 대상 {p["stall_actions"]}')

    def on_beat(self, m):
        b = parse_beat(m.data)
        if b is None:
            self.get_logger().warn(f'신호 형식 오류, 무시: {m.data!r}')
            return
        old, was = self.watch.session, self.watch.state
        if self.watch.beat(*b, time.monotonic()) == 'session_changed':
            self.cancel_all(f'C 세션 바뀜 {old} → {b[0]}')
        elif was != 'ok':
            self.get_logger().info(f'C 신호 수신 (세션 {b[0]}, 번호 {b[1]}, 이전 상태 {was})')

    def on_nav(self, m):
        self.active = sum(s.status in ACTIVE for s in m.status_list)
        if self.stall:
            self.stall.on_status(self.active > 0, time.monotonic())

    def tick(self):
        now = time.monotonic()
        w = self.watch
        if w.check(now) == 'timeout':
            self.cancel_all(f'C 신호 끊김 {now - w.last:.2f} s (세션 {w.session}, 마지막 번호 {w.seq})')
        elif w.state == 'lost' and self.active and now - self.last_cancel >= self.retry_period:
            self.cancel_all(f'C 신호 끊긴 중 진행 중 목표 {self.active}개')
        if self.stall:
            self.check_stall(now)

    def check_stall(self, now):
        r = self.stall.check(now, self.active > 0)
        if r == 'recovered':
            self.stalled_pub.publish(Bool(data=False))
            self.get_logger().info('Nav2 진행 목표 없음: /nav/stalled false')
        elif r:
            self.stalled_pub.publish(Bool(data=True))
            self.cancel_children(f'bt_navigator 무응답: {r}')
        elif self.stall.stalled and self.active and \
                now - self.last_child_cancel >= self.retry_period:
            self.cancel_children('bt_navigator 무응답 계속')

    def cancel_children(self, reason):
        self.last_child_cancel = time.monotonic()
        self.get_logger().error(f'하위 액션 전체 취소: {reason} (진행 중 {self.active}개, '
                                f'단조 {self.last_child_cancel:.3f}, 벽시계 {time.time():.3f})')
        for name, c in self.child_cancel.items():
            if c.service_is_ready():
                c.call_async(CancelGoal.Request()).add_done_callback(
                    lambda f, n=name: self.on_child_canceled(n, f))
            else:
                self.get_logger().error(f'{name} 취소 서비스 없음')

    def on_child_canceled(self, name, f):
        r = None if f.exception() else f.result()
        if r is None:
            self.get_logger().error(f'{name} 취소 호출 실패: {f.exception()!r}')
        elif r.goals_canceling:
            self.get_logger().warn(f'{name} 취소 응답: 코드 {r.return_code}, '
                                   f'취소된 목표 {len(r.goals_canceling)}개')

    def cancel_all(self, reason):
        self.last_cancel = time.monotonic()
        self.get_logger().warn(f'Nav2 목표 전체 취소: {reason} (진행 중 {self.active}개, '
                               f'단조 {self.last_cancel:.3f}, 벽시계 {time.time():.3f})')
        if not self.cancel.service_is_ready():
            self.get_logger().error('Nav2 취소 서비스 없음: 취소 못 함')
            return
        if self.stall:
            self.stall.on_cancel_sent(time.monotonic())
        self.cancel.call_async(CancelGoal.Request()).add_done_callback(self.on_canceled)

    def on_canceled(self, f):
        # result() 는 예외가 있으면 다시 던지고, 취소된 future 면 None
        r = None if f.exception() else f.result()
        if r is None:
            self.get_logger().error(f'취소 호출 실패: {f.exception()!r}')
            return
        if self.stall:
            self.stall.on_cancel_answered()
        self.get_logger().warn(f'취소 응답: 코드 {r.return_code}, 취소된 목표 {len(r.goals_canceling)}개')


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    # 백그라운드(&)로 뜨면 SIGINT 가 '무시'로 물려와 Ctrl+C 를 못 받음. SIGTERM(launch 강제 종료)도 finally 를 거치게 함
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = MissionWatchdog()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
