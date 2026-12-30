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

위치(position)는 사람 박스 아래쪽 가운데를 바닥면에 투영해 map 좌표로 낸다
(12-16, ground_projection). 보정 정보는 camera_info_topic, 카메라 자세는 촬영
시각의 TF(output_frame_id ← 영상 frame_id)를 쓴다. 못 쓰면 position_valid=false
이고 사유는 로그에만 남긴다 (메시지에 위치 사유 필드 없음).
촬영 시각 TF가 아직 안 왔으면 그 프레임의 발행을 한 주기 미룬다 (12-19). 추론하는
동안에는 TF 콜백이 처리되지 않아, 움직이는 중에는 TF가 늦게 보일 수 있다.

파라미터는 config/perception.yaml 참고. 시뮬레이션에서는 use_sim_time:=true.
"""

import os
import secrets
import signal
import threading
import time

from builtin_interfaces.msg import Time
import cv2
import numpy as np
from project_robot_interfaces.msg import (
    PpeState, TargetObservation, TargetObservationArray)
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time as RosTime

from robot_perception import ground_projection as gp
from robot_perception import video_input
from robot_perception import zones
from robot_perception.association import (
    AssociationConfig, not_in_scope, STATE_NAMES)
from robot_perception.frame_health import (
    FrameHealth, HealthConfig, SOURCE_CAMERA_OK, STATUS_NAMES)
from robot_perception.tracker import (
    TRACK_STATE_NAMES, TRACKED, Tracker, TrackerConfig)
from sensor_msgs.msg import CameraInfo, RegionOfInterest
import tf2_ros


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
        # C-1.6 #6: 노드를 다시 띄워도 session_id가 겹치지 않도록 시작마다 다른 꼬리표를 붙인다.
        # 비워 두면 무작위로 정하고, 시험에서는 고정값을 줄 수 있다.
        self.session_tag = p('session_tag', '').value or secrets.token_hex(3)
        input_type = p('input_type', 'image').value
        topic = p('image_topic', '/camera/image_raw').value
        # A-1 #2 합의 (12-13 A 동의): 영상 메시지는 광학 좌표계
        camera_frame = p('camera_frame_id', 'camera_optical_frame').value
        self.output_frame_id = p('output_frame_id', 'map').value
        output_topic = p('output_topic', '/perception/observations').value
        rate = p('publish_rate_hz', 5.0).value
        self.log_period = p('frame_log_period_sec', 5.0).value
        self.timing_log = bool(p('timing_log', False).value)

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
        self.period = 1.0 / rate
        # 추론은 별도 스레드: 추론하는 동안에도 영상을 받아야 다음에 최신 프레임을
        # 처리한다 (12-28 Pi 5: 약 0.2초 추론이 수신을 막아 2.5 Hz)
        self.job = None               # 추론 중인 (msg, frame, 세션 번호)
        self.done = None              # 끝난 (결과, 예외)
        self.last_submit = None
        self.wake = threading.Event()
        self.closing = False
        self.result_ready = None
        self.worker = None
        self.obs_seq = 0
        self.prev_tracks = {}         # track_id → (track_state, confirmed)

        # 위치 산출 (12-16): 보정 정보 + 촬영 시각 TF
        self.position_cfg = gp.PositionConfig(**{
            k: p(f'position.{k}', v).value
            for k, v in vars(gp.PositionConfig()).items()})
        self.camera_model = None
        self.pending = None           # 촬영 시각 TF를 기다리는 (msg, frame, outputs)
        self.pending_since = 0.0
        self.prev_positions = {}      # track_id → (valid, reason)

        # 위험구역 경계 이벤트 (12-22, VIS-08): zones.file이 비어 있으면 끔
        self.zone_tracker = None
        self.zone_margin = bool(p('zones.use_margin', True).value)
        self.zone_hysteresis = float(p('zones.hysteresis_m', 0.3).value)
        # 지도·보정 버전 (C-1 #15): B·C가 실행 설정에서 같은 값을 읽는다.
        # 비워 두면 검사하지 않는다. 값이 바뀌면 새 세션으로 다시 시작한다.
        self.map_version = str(p('map_version', '').value)
        self.calibration_id = str(p('calibration_id', '').value)
        self.zones_all = None         # 구역 파일 (map_version, ZoneTracker)
        zones_file = os.path.expanduser(p('zones.file', '').value)
        if zones_file:
            file_version, zone_list = zones.load_zones(
                zones_file, self.output_frame_id)
            self.zones_all = (file_version, zones.ZoneTracker(zone_list))
            self.get_logger().info(
                f'zones {[z.zone_id for z in zone_list]} '
                f'map_version={file_version!r} from {zones_file}')
        self._apply_zone_version()
        self.get_logger().info(
            f'map_version={self.map_version!r} '
            f'calibration_id={self.calibration_id!r}')
        self.add_on_set_parameters_callback(self._on_parameters)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        info_topic = p('camera_info_topic', '/camera/camera_info').value
        if info_topic:
            self.create_subscription(CameraInfo, info_topic,
                                     self._on_camera_info,
                                     qos_profile_sensor_data)

        self.source = video_input.make_source(
            self, input_type, self.camera_id, camera_frame, self._on_frame,
            topic=topic,
            file_path=p('file_path', '').value,
            file_rate_hz=p('file_rate_hz', 0.0).value,
            file_loop=p('file_loop', False).value,
            reliability=p('image_reliability', 'best_effort').value,
        )
        self.pub = self.create_publisher(
            TargetObservationArray, output_topic, 10)
        self.create_timer(self.period, self._on_timer, clock=self.steady)
        if self.pipeline is not None:
            self.result_ready = self.create_guard_condition(self._on_result)
            self.worker = threading.Thread(
                target=self._work, name='recognition', daemon=True)
            self.worker.start()
        self.get_logger().info(
            f'camera_id={self.camera_id} input={self.source.describe()} '
            f'-> {output_topic} @ {rate}Hz '
            f'(camera_frame default {camera_frame!r}) recognition='
            + ('on' if self.pipeline else 'off'))

    def _apply_zone_version(self):
        """구역 파일의 map_version이 실행 설정과 다르면 구역 이벤트를 끈다."""
        self.zone_tracker = None
        if self.zones_all is None:
            return
        file_version, tracker = self.zones_all
        if self.map_version and file_version != self.map_version:
            self.get_logger().error(
                f'zones file map_version {file_version!r} != '
                f'map_version {self.map_version!r}: zone events off')
            return
        self.zone_tracker = tracker

    def _on_parameters(self, params):
        """map_version·calibration_id가 바뀌면 새 세션으로 다시 시작한다."""
        changed = False
        for prm in params:
            if prm.name == 'map_version' and str(prm.value) != self.map_version:
                self.map_version, changed = str(prm.value), True
            elif (prm.name == 'calibration_id'
                  and str(prm.value) != self.calibration_id):
                self.calibration_id, changed = str(prm.value), True
        if changed:
            self._apply_zone_version()
            self.health.request_new_session()
            self.get_logger().warn(
                f'map_version={self.map_version!r} '
                f'calibration_id={self.calibration_id!r} changed: new session')
        return SetParametersResult(successful=True)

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

    def _on_camera_info(self, msg):
        model = gp.CameraModel.from_camera_info(msg)
        if model != self.camera_model:
            self.get_logger().info(
                f'camera_info {msg.width}x{msg.height} '
                + (f'fx={model.fx:.2f} fy={model.fy:.2f} '
                   f'cx={model.cx:.1f} cy={model.cy:.1f}' if model
                   else 'invalid K'))
        self.camera_model = model

    def camera_pose(self, frame):
        """
        촬영 시각의 map ← 카메라 4×4 변환. (변환, 사유, 더 기다릴지)를 돌려준다.

        못 구하면 변환은 None. 시각이 TF 범위 밖이어서 실패했으면 마지막이 True.
        """
        target, source = self.output_frame_id, frame.frame_id
        when = RosTime(nanoseconds=int(round(frame.stamp * 1e9)))
        try:
            tf = self.tf_buffer.lookup_transform(target, source, when)
        except tf2_ros.ExtrapolationException as e:
            # 촬영 시각보다 TF가 조금 늦게 오는 경우만 가장 최근 값을 쓴다
            try:
                tf = self.tf_buffer.lookup_transform(target, source, RosTime())
            except tf2_ros.TransformException:
                return None, str(e).splitlines()[0], True
            gap = frame.stamp - (tf.header.stamp.sec
                                 + tf.header.stamp.nanosec * 1e-9)
            if not 0.0 <= gap <= self.position_cfg.tf_tolerance_sec:
                return None, str(e).splitlines()[0], True
        except tf2_ros.TransformException as e:
            return None, str(e).splitlines()[0], False
        t, q = tf.transform.translation, tf.transform.rotation
        return gp.transform_matrix((t.x, t.y, t.z), (q.x, q.y, q.z, q.w)), '', False

    def _steady(self):
        return self.steady.now().nanoseconds * 1e-9

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_frame(self, frame):
        self.last_frame = frame
        frame.received_ros = self._now()
        self.health.on_frame(frame, frame.received_ros)
        if self.last_log is None or (
                frame.received - self.last_log >= self.log_period):
            self.last_log = frame.received
            self.get_logger().info(
                f'frame camera_id={frame.camera_id} seq={frame.seq} '
                f'stamp={frame.stamp:.3f} frame_id={frame.frame_id} '
                f'{frame.width}x{frame.height} {frame.encoding}'
                + (f' src={frame.source}' if frame.source else ''))

    def session_id(self, index):
        return f'{self.camera_id}-{self.session_tag}-s{index}'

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
            # rx_age: 마지막 수신 뒤 경과, rx_delay: 그 프레임의 촬영→수신
            rx = (f' rx_age={self._steady() - f.received:.3f}'
                  f' rx_delay={f.received_ros - f.stamp:.3f}') if f else ''
            self.get_logger().info(
                f'source_status {STATUS_NAMES.get(self.prev_status, "-")}'
                f' -> {STATUS_NAMES[st.status]} camera_id={self.camera_id}'
                f' session={msg.session_id}'
                f' last_stamp={st.last_stamp:.3f}'
                f' last_seq={f.seq if f else 0}{rx}'
                + (f' reason={st.reason}' if st.reason else ''))
            self.prev_status = st.status
        if st.new_session:
            self.tracker.reset()
            self.prev_tracks = {}
            self.prev_positions = {}
            if self.zone_tracker:
                self.zone_tracker.reset()
            self._drop_pending()
        # TF를 기다리던 프레임을 먼저 내보낸다 (입력이 정상이 아니게 됐으면 버림)
        if not ok:
            self._drop_pending()
        elif (self.pending
              and self._steady() - self.pending_since >= 0.5 * self.period):
            self._flush_pending()
        # CAMERA_OK가 아니면 observations는 빈 목록 (C-1 메시지 규칙)
        if ok and self.pipeline is not None:
            # 추론 중이거나 새 프레임이 없으면 이번 주기는 건너뜀
            self._submit(msg)
            return

        self._publish(msg)

    def _flush_pending(self):
        held, self.pending = self.pending, None
        if held:
            self._publish_frame(*held, result='published_tf_wait')

    def _drop_pending(self):
        held, self.pending = self.pending, None
        if held:
            self._log_timing(held[0], held[1], 'dropped_input')

    def _log_timing(self, msg, f, result, pub=None):
        """처리한 프레임 한 장의 시각. stamp_ns는 발행한 header.stamp와 같다."""
        if not self.timing_log:
            return
        stamp = _to_time(f.stamp)
        pub_mono, pub_ros = (f'{t:.6f}' for t in pub) if pub else ('-', '-')
        self.get_logger().info(
            f'frame_timing camera_id={msg.camera_id} session_id={msg.session_id}'
            f' seq={f.seq} stamp_ns={stamp.sec * 1_000_000_000 + stamp.nanosec}'
            f' result={result}'
            f' cap_ros={f.stamp:.6f} rx_ros={f.received_ros:.6f} pub_ros={pub_ros}'
            f' rx_mono={f.received:.6f} infer_start_mono={f.infer_start:.6f}'
            f' infer_end_mono={f.infer_end:.6f} pub_mono={pub_mono}')

    def _submit(self, msg):
        """추론 스레드가 쉬고 있고 새 프레임이 있으면 넘긴다."""
        f = self.last_frame
        if (self.job is not None or f is None
                or f.seq == self.last_processed_seq):
            return
        self.last_processed_seq = f.seq
        self.last_submit = self._steady()
        self.job = (msg, f, self.health.session_index)
        self.wake.set()

    def _work(self):
        """추론 스레드: 영상 변환과 검출만 한다 (ROS 상태는 건드리지 않음)."""
        while True:
            self.wake.wait()
            self.wake.clear()
            if self.closing:
                return
            f = self.job[1]
            # time.monotonic은 steady 시계와 같은 기준이고 ROS 객체를 건드리지 않는다
            f.infer_start = time.monotonic()
            try:
                inferred, error = self._infer(f), None
            except Exception as e:  # noqa: B902  ROS 스레드에서 다시 올림
                inferred, error = None, e
            f.infer_end = time.monotonic()
            self.done = (inferred, error)
            try:
                self.result_ready.trigger()
            except Exception:  # noqa: B902  종료 중에는 버림
                if not self.closing and rclpy.ok(context=self.context):
                    raise

    def _infer(self, f):
        bgr = f.to_bgr()
        if bgr is None:
            return None
        return self.pipeline.process(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))

    def _on_result(self):
        """추론이 끝나면 추적·위치를 붙여 발행하고 다음 프레임을 넘긴다."""
        if self.done is None:
            return
        (inferred, error), self.done = self.done, None
        (msg, f, session), self.job = self.job, None
        if error is not None:
            raise error
        # 추론하는 동안 끊겼거나 세션이 바뀐 결과는 버림
        ok = (self.health.status == SOURCE_CAMERA_OK
              and self.health.session_index == session)
        if ok and inferred is not None:
            self._flush_pending()
            self._handle(msg, f, *inferred)
        else:
            self._log_timing(msg, f, 'dropped_decode' if ok else 'dropped_input')
        # 추론이 주기보다 길면 다음 타이머를 기다리지 않는다 (발행은 주기 이하)
        if (self.health.status == SOURCE_CAMERA_OK
                and self._steady() - self.last_submit >= 0.95 * self.period):
            self._submit(self._next_message())

    def _next_message(self):
        msg = TargetObservationArray()
        msg.header.frame_id = self.output_frame_id
        msg.camera_id = self.camera_id
        msg.session_id = self.session_id(self.health.session_index)
        msg.source_status = SOURCE_CAMERA_OK
        return msg

    def _handle(self, msg, f, result, elapsed):
        """검출 결과 하나를 추적에 반영하고 발행(또는 TF 대기)한다."""
        outputs = self.tracker.update(f.stamp, result.people)
        if outputs is None:       # 촬영 시각이 거꾸로
            self._log_timing(msg, f, 'dropped_order')
            return
        self._log_tracks(outputs, f, elapsed)
        msg.header.stamp = _to_time(f.stamp)
        _, _, wait = self.camera_pose(f)
        if wait and self.camera_model is not None and any(
                o.track_state == TRACKED for o in outputs):
            self.pending = (msg, f, outputs)
            self.pending_since = self._steady()
        else:
            self._publish_frame(msg, f, outputs)

    def destroy_node(self):
        self.closing = True
        if self.worker is not None:
            self.wake.set()
            self.worker.join(timeout=5.0)
        return super().destroy_node()

    def _publish(self, msg):
        """
        발행한다.

        종료 신호(SIGTERM 등)로 컨텍스트가 닫힌 뒤 처리 중이던 프레임은
        버린다 (12-22: 그대로 발행하면 RCLError traceback, 종료 코드 1).
        """
        if not rclpy.ok(context=self.context):
            return
        try:
            self.pub.publish(msg)
        except RuntimeError:  # rclpy의 RCLError는 RuntimeError를 상속
            if rclpy.ok(context=self.context):
                raise  # 종료 때문이 아닌 발행 실패는 숨기지 않음

    def _publish_frame(self, msg, f, outputs, result='published'):
        """인식한 프레임 하나에 위치를 붙여 발행한다."""
        pose, why, _ = self.camera_pose(f)
        if pose is None and self.camera_model is not None and any(
                o.track_state == TRACKED for o in outputs):
            self.get_logger().warning(
                f'no camera TF {self.output_frame_id} <- {f.frame_id} '
                f'at {f.stamp:.3f}: {why}', throttle_duration_sec=5.0)
        positions = {}
        for o in outputs:
            pos = gp.estimate(
                o.box if o.track_state == TRACKED else None,
                self.camera_model, pose, self.position_cfg,
                (f.width, f.height))
            positions[o.track_id] = pos
            msg.observations.append(
                self._to_observation(o, msg.session_id, f, pos,
                                     self._zone_event(o, pos)))
        if self.zone_tracker:
            self.zone_tracker.forget({o.track_id for o in outputs})
        self._log_positions(positions, f)
        pub = (self._steady(), self._now())
        self._publish(msg)
        self._log_timing(msg, f, result, pub)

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

    def _log_positions(self, positions, f):
        """트랙별 위치 유효 여부·사유가 바뀔 때만 남긴다."""
        for tid, pos in positions.items():
            key = (pos.valid, pos.reason)
            if self.prev_positions.get(tid) != key:
                self.get_logger().info(
                    f'position t{tid} '
                    + ('valid' if pos.valid else f'invalid({pos.reason})')
                    + (f' x={pos.x:.2f} y={pos.y:.2f} dist={pos.distance:.2f}'
                       f' err={pos.expected_error:.2f} by={pos.source}'
                       if pos.distance else '')
                    + f' stamp={f.stamp:.3f}')
        self.prev_positions = {
            tid: (pos.valid, pos.reason) for tid, pos in positions.items()}

    def _zone_event(self, o, pos):
        """트랙 하나의 위험구역 이벤트 (zone_event, zone_id). 위치가 무효면 갱신 안 함."""
        if self.zone_tracker is None:
            return zones.ZONE_NONE, ''
        point = None
        margin = 0.0
        if o.track_state == TRACKED and pos is not None and pos.valid:
            point = (pos.x, pos.y)
            if self.zone_margin:
                margin = self.position_cfg.allowed_error(pos.distance) or 0.0
        return self.zone_tracker.update(o.track_id, point, margin,
                                        self.zone_hysteresis)

    def _to_observation(self, o, session_id, f, pos=None, zone=(0, '')):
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
        if pos is not None and pos.valid:
            ob.position.x, ob.position.y = float(pos.x), float(pos.y)
            ob.position.z = float(self.position_cfg.ground_z)
            ob.position_valid = True
        else:
            ob.position_valid = False
        ob.last_seen = _to_time(o.last_seen)
        ob.valid_until = _to_time(o.valid_until)
        ob.zone_event, ob.zone_id = zone
        return ob


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PerceptionNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        # 종료 신호로 컨텍스트가 닫히는 중에 메시지를 받으면 RuntimeError (12-29 Pi)
        if rclpy.ok():
            raise
    finally:
        # Ctrl+C는 터미널과 launch에서 두 번 들어온다. 두 번째가 정리를 끊으면
        # 추론 스레드가 도는 채로 끝나 abort하므로 (12-29) 정리 중에는 무시한다
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
