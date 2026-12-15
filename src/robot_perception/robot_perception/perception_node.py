"""
B 관측 노드: 영상 입력 → 입력 상태 판정 → 사람·안전모 인식 → 추적 → 발행.

video_input으로 영상을 받고 frame_health로 입력 상태를 판정한다.
publish_rate_hz마다 TargetObservationArray를 /perception/observations에
발행한다.

- CAMERA_OK이고 새 프레임이 있으면 그 프레임을 인식(ppe_pipeline)하고
  tracker로 이어 붙여 사람별 관측을 채운다 (12-15).
- CAMERA_OK인데 지난 발행 뒤 새 프레임이 없으면 이번 주기는 발행하지 않는다
  (같은 관측을 다시 보내거나 빈 목록으로 '대상 없음'을 알리지 않기 위함).
- CAMERA_OK가 아니면 관측 목록을 비워 입력 상태만 보낸다 (C-1 메시지 규칙).
- 새 세션이 시작되면 tracker를 초기화해 track_id를 1부터 다시 준다.

recognition.enabled가 false이면 인식 없이 입력 상태만 발행한다 (빈 목록).
인식 모델은 rfdetr·torch가 있는 환경에서만 불러올 수 있으며, 켜져 있는데
불러오지 못하면 노드를 시작하지 않는다 (CAMERA_OK에 빈 목록을 보내 '대상
없음'으로 오해되지 않게).

위치(position)는 아직 계산하지 않으므로 position_valid=false (12-16 좌표 변환).

파라미터는 config/perception.yaml 참고. 시뮬레이션에서는 use_sim_time:=true.
"""

from builtin_interfaces.msg import Time
import cv2
import numpy as np
from project_robot_interfaces.msg import (
    PpeState, TargetObservation, TargetObservationArray)
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from robot_perception import video_input
from robot_perception.association import (
    AssociationConfig, not_in_scope, STATE_NAMES)
from robot_perception.frame_health import (
    FrameHealth, HealthConfig, SOURCE_CAMERA_OK, STATUS_NAMES)
from robot_perception.tracker import (
    TRACK_STATE_NAMES, TRACKED, Tracker, TrackerConfig)
from sensor_msgs.msg import RegionOfInterest


def _to_time(sec):
    ns = int(round(sec * 1e9))
    t = Time()
    t.sec, t.nanosec = divmod(ns, 1_000_000_000)
    return t


def _to_ppe(r, confirmed=0):
    m = PpeState()
    m.state = r.state
    m.confidence = float(r.confidence)
    m.reason = r.reason
    m.confirmed_state = confirmed
    return m


def _to_roi(box, width, height):
    """(x1, y1, x2, y2) → RegionOfInterest (영상 범위로 자름). None이면 0."""
    roi = RegionOfInterest()
    if box is None:
        return roi
    x1 = min(max(int(round(box[0])), 0), width)
    y1 = min(max(int(round(box[1])), 0), height)
    x2 = min(max(int(round(box[2])), 0), width)
    y2 = min(max(int(round(box[3])), 0), height)
    roi.x_offset, roi.y_offset = x1, y1
    roi.width, roi.height = max(x2 - x1, 0), max(y2 - y1, 0)
    return roi


class PerceptionNode(Node):

    def __init__(self, pipeline=None, **kwargs):
        """pipeline: 시험용 인식기 (process(rgb) → (FrameResult, 초))."""
        super().__init__('perception_node', **kwargs)
        p = self.declare_parameter
        self.camera_id = p('camera_id', 'raspbot_cam_0').value
        input_type = p('input_type', 'image').value
        topic = p('image_topic', '/camera/image_raw').value
        # A-1 #2 합의 (12-13 A 동의): 영상 메시지는 광학 좌표계
        camera_frame = p('camera_frame_id', 'camera_optical_frame').value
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

        self.tracker = Tracker(self._tracker_config())
        self.pipeline = pipeline
        if self.pipeline is None and p('recognition.enabled', False).value:
            self.pipeline = self._load_pipeline()
        self.last_processed_seq = None
        self.obs_seq = 0
        self.prev_tracks = {}         # track_id → (track_state, confirmed)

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
            f'(camera_frame default {camera_frame!r}) recognition='
            + ('on' if self.pipeline else 'off'))

    def _tracker_config(self):
        d = TrackerConfig()
        return TrackerConfig(**{
            k: self.declare_parameter(f'tracking.{k}', v).value
            for k, v in vars(d).items()})

    def _load_pipeline(self):
        # rfdetr·torch는 여기서만 불러온다 (꺼져 있으면 필요 없음)
        from robot_perception.detectors import DetectorConfig
        from robot_perception.ppe_pipeline import PipelineConfig, PpePipeline

        def section(prefix, default):
            return type(default)(**{
                k: self.declare_parameter(f'recognition.{prefix}.{k}', v).value
                for k, v in vars(default).items()})

        cfg = PipelineConfig(
            section('person_detector', DetectorConfig()),
            section('ppe_detector', DetectorConfig()),
            section('association', AssociationConfig()))
        self.get_logger().info('loading recognition models ...')
        pipeline = PpePipeline(cfg)
        # 첫 추론은 초기화로 수 초 걸려 그동안 영상 수신이 막힌다 → 시작 전에 한 번
        _, elapsed = pipeline.process(np.zeros((480, 640, 3), np.uint8))
        self.get_logger().info(f'recognition warm-up {elapsed:.2f}s')
        return pipeline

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
        if st.new_session:
            self.tracker.reset()
            self.prev_tracks = {}
        # CAMERA_OK가 아니면 observations는 빈 목록 (C-1 메시지 규칙)
        if ok and self.pipeline is not None:
            f = self.last_frame
            if f is None or f.seq == self.last_processed_seq:
                # 새 프레임 없음: 같은 관측을 반복하지 않도록 이번 주기는 건너뜀
                return
            self.last_processed_seq = f.seq
            outputs = self._recognize(f)
            if outputs is None:
                return
            msg.header.stamp = _to_time(f.stamp)
            for o in outputs:
                msg.observations.append(
                    self._to_observation(o, msg.session_id, f))

        self.pub.publish(msg)

    def _recognize(self, f):
        """프레임 하나 인식·추적. 촬영 시각이 거꾸로면 None."""
        bgr = f.to_bgr()
        if bgr is None:
            return None
        result, elapsed = self.pipeline.process(
            cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
        outputs = self.tracker.update(f.stamp, result.people)
        if outputs is None:
            return None
        self._log_tracks(outputs, f, elapsed)
        return outputs

    def _log_tracks(self, outputs, f, elapsed):
        """트랙 상태나 확정 상태가 바뀐 것만 남긴다 (시간별 상태 로그)."""
        now = {o.track_id: (o.track_state, o.helmet_confirmed)
               for o in outputs}
        for o in outputs:
            if self.prev_tracks.get(o.track_id) != now[o.track_id]:
                self.get_logger().info(
                    f'track t{o.track_id} {TRACK_STATE_NAMES[o.track_state]}'
                    f' helmet={STATE_NAMES[o.helmet.state]}'
                    + (f'({o.helmet.reason})' if o.helmet.reason else '')
                    + f' confirmed={STATE_NAMES[o.helmet_confirmed]}'
                    f' stamp={f.stamp:.3f} last_seen={o.last_seen:.3f}'
                    f' proc={elapsed * 1000:.0f}ms')
        for tid in self.prev_tracks.keys() - now.keys():
            self.get_logger().info(f'track t{tid} removed stamp={f.stamp:.3f}')
        self.prev_tracks = now

    def _to_observation(self, o, session_id, f):
        self.obs_seq += 1
        ob = TargetObservation()
        ob.observation_id = f'{session_id}-t{o.track_id}-{self.obs_seq}'
        ob.track_id = o.track_id
        ob.track_state = o.track_state
        ob.helmet = _to_ppe(o.helmet, o.helmet_confirmed)
        ob.vest = _to_ppe(not_in_scope())
        ob.gloves = _to_ppe(not_in_scope())
        ob.bbox = _to_roi(o.box if o.track_state == TRACKED else None,
                          f.width, f.height)
        ob.position_valid = False     # 좌표 변환은 12-16
        ob.last_seen = _to_time(o.last_seen)
        ob.valid_until = _to_time(o.valid_until)
        return ob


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
