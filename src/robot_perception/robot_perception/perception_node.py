"""
B 관측 노드 (현재: 영상 입력 상태만 발행).

video_input으로 영상을 받고 frame_health로 입력 상태를 판정해,
관측 목록이 빈 TargetObservationArray를 /perception/observations에
publish_rate_hz로 발행한다. C가 실제 입력 상태(CAMERA_OK/STALE/
DISCONNECTED/INVALID)와 session_id 변화를 먼저 받을 수 있게 하는 것이
목적이며, 인식 모듈이 붙으면 observations를 채운다.

파라미터는 config/perception.yaml 참고. 시뮬레이션에서는 use_sim_time:=true.
"""

from builtin_interfaces.msg import Time
from project_robot_interfaces.msg import TargetObservationArray
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from robot_perception import video_input
from robot_perception.frame_health import (
    FrameHealth, HealthConfig, SOURCE_CAMERA_OK, STATUS_NAMES)


def _to_time(sec):
    ns = int(round(sec * 1e9))
    t = Time()
    t.sec, t.nanosec = divmod(ns, 1_000_000_000)
    return t


class PerceptionNode(Node):

    def __init__(self, **kwargs):
        super().__init__('perception_node', **kwargs)
        p = self.declare_parameter
        self.camera_id = p('camera_id', 'raspbot_cam_0').value
        input_type = p('input_type', 'image').value
        topic = p('image_topic', '/camera/image_raw').value
        # 임시(A-1 미회신): A-1 #2 합의 전 Gazebo 기본 이름
        camera_frame = p('camera_frame_id', 'raspbot/base_link/camera').value
        self.output_frame_id = p('output_frame_id', 'map').value
        output_topic = p('output_topic', '/perception/observations').value
        rate = p('publish_rate_hz', 5.0).value
        self.log_period = p('frame_log_period_sec', 5.0).value

        cfg = HealthConfig(
            max_latency_sec=p('health.max_latency_sec', 0.5).value,
            disconnect_after_sec=p('health.disconnect_after_sec', 2.0).value,
            min_rate_hz=p('health.min_rate_hz', 0.0).value,
            rate_window_sec=p('health.rate_window_sec', 2.0).value,
            recover_frames=p('health.recover_frames', 3).value,
            max_future_sec=p('health.max_future_sec', 0.2).value,
            expected_width=p('health.expected_width', 0).value,
            expected_height=p('health.expected_height', 0).value,
            allowed_encodings=p('health.allowed_encodings', ['']).value,
        )
        cfg.allowed_encodings = tuple(e for e in cfg.allowed_encodings if e)
        if input_type == 'file':
            # 저장 영상은 해상도가 제각각이므로 해상도 검사를 하지 않는다
            cfg.expected_width = cfg.expected_height = 0

        # 끊김 판정·발행 타이머는 steady 시계: 브리지가 /clock과 함께 끊겨
        # 시뮬레이션 시각이 멈춰도 DISCONNECTED를 발행할 수 있게 한다
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.health = FrameHealth(cfg, self._steady())
        self.last_frame = None
        self.last_log = None
        self.prev_status = None

        self.source = video_input.make_source(
            self, input_type, self.camera_id, camera_frame, self._on_frame,
            topic=topic,
            file_path=p('file_path', '').value,
            file_rate_hz=p('file_rate_hz', 0.0).value,
            file_loop=p('file_loop', False).value,
        )
        self.pub = self.create_publisher(
            TargetObservationArray, output_topic, 10)
        self.create_timer(1.0 / rate, self._on_timer, clock=self.steady)
        self.get_logger().info(
            f'camera_id={self.camera_id} input={self.source.describe()} '
            f'-> {output_topic} @ {rate}Hz '
            f'(camera_frame default {camera_frame!r})')

    def _steady(self):
        return self.steady.now().nanoseconds * 1e-9

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_frame(self, frame):
        self.last_frame = frame
        self.health.on_frame(frame, self._now())
        if self.last_log is None or (
                frame.received - self.last_log >= self.log_period):
            self.last_log = frame.received
            self.get_logger().info(
                f'frame camera_id={frame.camera_id} seq={frame.seq} '
                f'stamp={frame.stamp:.3f} frame_id={frame.frame_id} '
                f'{frame.width}x{frame.height} {frame.encoding}'
                + (f' src={frame.source}' if frame.source else ''))

    def session_id(self, index):
        return f'{self.camera_id}-s{index}'

    def _on_timer(self):
        now = self._now()
        st = self.health.evaluate(self._steady(), now)

        msg = TargetObservationArray()
        # CAMERA_OK면 마지막 프레임 촬영 시각, 아니면(촬영 프레임이 없거나 못 씀)
        # 상태를 판정한 현재 시각
        ok = st.status == SOURCE_CAMERA_OK
        stamp = st.last_stamp if ok else now
        msg.header.stamp = _to_time(stamp)
        msg.header.frame_id = self.output_frame_id
        msg.camera_id = self.camera_id
        msg.session_id = self.session_id(st.session_index)
        msg.source_status = st.status
        # 아직 인식 모듈이 없으므로 observations는 항상 빈 목록.
        # 인식 모듈이 붙어도 CAMERA_OK가 아니면 비워 둔다 (C-1 메시지 규칙).

        if st.changed or st.new_session:
            f = self.last_frame
            self.get_logger().info(
                f'source_status {STATUS_NAMES.get(self.prev_status, "-")}'
                f' -> {STATUS_NAMES[st.status]} camera_id={self.camera_id}'
                f' session={msg.session_id}'
                f' last_stamp={st.last_stamp:.3f}'
                f' last_seq={f.seq if f else 0}'
                + (f' reason={st.reason}' if st.reason else ''))
            self.prev_status = st.status
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PerceptionNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Ctrl+C가 launch와 노드에 두 번 들어와도 정리 중 traceback을 내지 않음
        try:
            if node is not None:
                node.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
