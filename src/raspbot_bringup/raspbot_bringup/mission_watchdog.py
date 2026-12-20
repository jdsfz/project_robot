"""
C(임무) 생존 신호가 끊기면 Nav2 목표를 모두 취소한다 (T-C-15, C-A3.3 C 제안값).

입력  /mission/heartbeat (std_msgs/String "세션 번호", C 제안 5 Hz)
      /navigate_to_pose/_action/status
출력  /navigate_to_pose/_action/cancel_goal 호출 (goal_id 0·stamp 0 = 전체 취소)

- 신호를 한 번이라도 받은 뒤에만 감시한다. 처음부터 안 오면 아무것도 안 한다.
- 시한은 받은 쪽 단조 시계로 잰다 (벽시계 건너뜀에 잘못 걸리지 않게, C-A3.3 #4).
- 세션이 바뀌면 신호가 안 끊겼어도 이전 C가 죽은 것으로 보고 취소한다 (#2).
- 끊긴 동안 진행 중인 목표가 보이면 retry_period 마다 다시 취소한다.
  신호가 돌아와도 목표를 다시 보내지 않는다 (취소했으므로 이어갈 목표가 없음, #7).
shortcut: 공용 메시지 합의 전이라 std_msgs/String 으로 받음. 합의되면 새 메시지로 바꿈.
"""
import time

from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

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


class MissionWatchdog(Node):
    def __init__(self):
        super().__init__('mission_watchdog')
        p = {k: self.declare_parameter(k, v).value for k, v in
             (('timeout', 1.0), ('check_period', 0.05), ('retry_period', 1.0))}
        self.retry_period = p['retry_period']
        self.watch = MissionWatch(p['timeout'])
        self.active = 0
        self.last_cancel = -float('inf')
        self.cancel = self.create_client(CancelGoal, 'navigate_to_pose/_action/cancel_goal')
        self.create_subscription(String, 'mission/heartbeat', self.on_beat, 10)
        self.create_subscription(
            GoalStatusArray, 'navigate_to_pose/_action/status', self.on_nav, 10)
        # use_sim_time 과 상관없이 단조 시계로 돈다
        self.create_timer(p['check_period'], self.tick,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f'감시 시작: 시한 {p["timeout"]} s (신호를 받기 전에는 감시 안 함)')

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

    def tick(self):
        now = time.monotonic()
        w = self.watch
        if w.check(now) == 'timeout':
            self.cancel_all(f'C 신호 끊김 {now - w.last:.2f} s (세션 {w.session}, 마지막 번호 {w.seq})')
        elif w.state == 'lost' and self.active and now - self.last_cancel >= self.retry_period:
            self.cancel_all(f'C 신호 끊긴 중 진행 중 목표 {self.active}개')

    def cancel_all(self, reason):
        self.last_cancel = time.monotonic()
        self.get_logger().warn(f'Nav2 목표 전체 취소: {reason} (진행 중 {self.active}개, '
                               f'단조 {self.last_cancel:.3f}, 벽시계 {time.time():.3f})')
        if not self.cancel.service_is_ready():
            self.get_logger().error('Nav2 취소 서비스 없음: 취소 못 함')
            return
        self.cancel.call_async(CancelGoal.Request()).add_done_callback(self.on_canceled)

    def on_canceled(self, f):
        # result() 는 예외가 있으면 다시 던지고, 취소된 future 면 None
        r = None if f.exception() else f.result()
        if r is None:
            self.get_logger().error(f'취소 호출 실패: {f.exception()!r}')
            return
        self.get_logger().warn(f'취소 응답: 코드 {r.return_code}, 취소된 목표 {len(r.goals_canceling)}개')


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = MissionWatchdog()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
