"""
B 관측 읽기 전용 수신 노드 (C 2일차, OPEN-07 합의 전 잠정).

/perception/observations(TargetObservationArray)를 구독해 classify_frame()
결과를 로그로 남긴다. 발행자·임무 캐시·이동 명령은 없다.

파라미터
  topic               구독 토픽 (기본 /perception/observations)
  silence_timeout_sec 입력원별 무수신 보고 기준, 단조 수신 시계 (기본 2.0, 잠정)
  max_future_sec      header.stamp 미래 허용치 (기본 0.2, 잠정)
  log_every_frame     true면 매 프레임 로그, false면 결정이 바뀔 때만 (기본 false)

QoS: reliable, keep_last depth 10 (B 협업요청 10번 후보와 동일)

잠정 항목 (C provisional, not agreed with B — C-B1 #4): QoS, silence_timeout_sec,
max_future_sec 기본값은 C가 시험을 위해 임의로 정한 값이며 B와 합의된 것이 아니다.
토픽 이름 /perception/observations 와 메시지 형식은 B의 현재 구현을 따른 것이며
아직 합의되지 않았다 (follows B's current implementation, not yet agreed).
"""

import time

from project_robot_interfaces.msg import TargetObservationArray
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from robot_mission import observation_intake as oi
from robot_mission.mission_bridge import one_line

RECEIVER_CLOCK_UNSET = 'receiver_clock_unset'

# C provisional, not agreed with B (C-B1 #4); B request 10 candidate, not decided.
OBSERVATION_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
    depth=10)


class ObservationReader(Node):
    """관측을 분류해 로그만 남기는 읽기 전용 노드."""

    def __init__(self):
        super().__init__('observation_reader')
        topic = self.declare_parameter(
            'topic', '/perception/observations').value
        silence = float(self.declare_parameter(
            'silence_timeout_sec', 2.0).value)
        self.max_future_ns = int(float(self.declare_parameter(
            'max_future_sec', 0.2).value) * oi.NS_PER_SEC)
        self.log_every_frame = bool(self.declare_parameter(
            'log_every_frame', False).value)

        self.silence = oi.SilenceMonitor(int(silence * oi.NS_PER_SEC))
        self.start_mono = time.monotonic_ns()
        self.nothing_reported = False
        self.last_summary = {}

        self.create_subscription(
            TargetObservationArray, topic, self.on_frame, OBSERVATION_QOS)
        # 침묵 감시는 ROS 시계(use_sim_time이면 /clock)가 멈춰도 돌아야 하므로
        # steady 시계 타이머를 쓴다.
        self.create_timer(min(0.5, silence / 4.0), self.on_silence_timer,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(
            f'read-only intake on {topic} (reliable, depth 10), '
            f'silence_timeout={silence}s max_future='
            f'{self.max_future_ns / oi.NS_PER_SEC}s')

    def on_frame(self, msg):
        mono = time.monotonic_ns()
        now_ns = self.get_clock().now().nanoseconds
        # B가 보낸 문자열은 로그에 가짜 줄을 만들지 못하게 이스케이프한다(아래 로그의
        # 줄 나눔은 이 노드가 넣은 것만 남는다).
        source = msg.camera_id or '<empty camera_id>'

        resumed = self.silence.on_receive(source, mono)
        if resumed:
            # 재개 뒤 첫 프레임 결정은 이전과 같아도 다시 로그한다.
            self.last_summary.pop(source, None)
            self.get_logger().info(
                f'source={one_line(source)} event={oi.SilenceMonitor.RESUMED}')

        if now_ns <= 0:
            # 수신 측 ROS 시계 미시작(use_sim_time인데 /clock 미수신).
            # 만료·미래 시각을 판단할 수 없으므로 어떤 관측도 받아들이지 않는다.
            decisions = (RECEIVER_CLOCK_UNSET,)
        else:
            decisions = oi.classify_frame(
                msg, now_ns=now_ns, max_future_ns=self.max_future_ns)

        if (msg.observations and len(decisions) == len(msg.observations)
                and decisions != (RECEIVER_CLOCK_UNSET,)):
            lines = [
                one_line(f'  {oi.target_key(msg, ob)} decision={d} '
                         f'track_state={ob.track_state} {oi.ppe_summary(ob)}')
                for ob, d in zip(msg.observations, decisions)]
        else:
            lines = []
        summary = one_line(f'source={source} session={msg.session_id} '
                           f'status={msg.source_status} '
                           f'decisions={",".join(decisions)}')

        key = (summary, tuple(lines))
        if self.log_every_frame or self.last_summary.get(source) != key:
            self.last_summary[source] = key
            stamp = msg.header.stamp
            self.get_logger().info(
                '\n'.join([f'{summary} stamp={stamp.sec}.'
                           f'{stamp.nanosec:09d} now_ns={now_ns}'] + lines))

    def on_silence_timer(self):
        mono = time.monotonic_ns()
        for source, event, gap in self.silence.check(mono):
            self.get_logger().warning(
                f'source={one_line(source)} event={event} '
                f'no_message_for={gap / oi.NS_PER_SEC:.2f}s '
                '(receive silence, not an explicit DISCONNECTED)')
        if (not self.last_summary and not self.nothing_reported
                and mono - self.start_mono >= self.silence.timeout_ns):
            self.nothing_reported = True
            self.get_logger().warning(
                'event=no_source_yet: no observation frame received')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ObservationReader()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # 생성 중 예외가 나도 rclpy 컨텍스트는 정리한다.
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
