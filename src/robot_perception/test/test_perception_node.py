"""perception_node 연동 시험: 영상 발행을 멈췄다 다시 보내며 상태 전이 확인."""

import os
import signal
import time

from project_robot_interfaces.msg import PpeState, TargetObservation
from project_robot_interfaces.msg import TargetObservationArray as Obs
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from robot_perception import perception_node
from robot_perception.frame_health import SOURCE_CAMERA_OK
from robot_perception.perception_node import PerceptionNode
from robot_perception.video_input import Frame
from sensor_msgs.msg import Image

TOPIC = '/test_perception/image_raw'
OUT = '/test_perception/observations'


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.try_shutdown()


def test_disconnect_and_recover(ros):
    params = [
        Parameter('camera_id', value='test_cam'),
        Parameter('session_tag', value='boot1'),
        Parameter('image_topic', value=TOPIC),
        Parameter('output_topic', value=OUT),
        Parameter('publish_rate_hz', value=20.0),
        Parameter('health.max_latency_sec', value=0.3),
        Parameter('health.disconnect_after_sec', value=0.6),
        Parameter('health.min_rate_hz', value=0.0),
        Parameter('health.expected_width', value=8),
        Parameter('health.expected_height', value=6),
        Parameter('health.allowed_encodings', value=['rgb8']),
    ]
    node = PerceptionNode(parameter_overrides=params)
    helper = rclpy.create_node('test_helper')
    pub = helper.create_publisher(Image, TOPIC, 10)
    got = []
    helper.create_subscription(Obs, OUT, got.append, 10)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    ex.add_node(helper)

    def run(seconds, send, until=None):
        """Seconds 동안(또는 until(최근 메시지)이 참이 될 때까지) 돌린다."""
        end = time.monotonic() + seconds
        next_send = 0.0
        while time.monotonic() < end:
            if until is not None and got and until(got[-1]):
                return True
            if send and time.monotonic() >= next_send:
                msg = Image()
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.header.frame_id = 'cam_optical'
                msg.width, msg.height, msg.encoding = 8, 6, 'rgb8'
                msg.step = 24
                msg.data = bytes(24 * 6)
                pub.publish(msg)
                next_send = time.monotonic() + 1 / 30
            ex.spin_once(timeout_sec=0.005)
        return until is None

    def status_is(status):
        return lambda m: m.source_status == status

    try:
        # 시작: 영상이 들어오면 CAMERA_OK, 첫 세션
        assert run(3.0, True, status_is(Obs.SOURCE_CAMERA_OK))
        assert got[-1].session_id == 'test_cam-boot1-s1'
        run(0.5, True)

        # 끊김: STALE을 거쳐 DISCONNECTED
        n = len(got)
        assert run(3.0, False, status_is(Obs.SOURCE_DISCONNECTED))
        seen = [m.source_status for m in got[n:]]
        assert Obs.SOURCE_STALE in seen
        assert seen.index(Obs.SOURCE_STALE) < seen.index(
            Obs.SOURCE_DISCONNECTED)

        # 복구: CAMERA_OK와 새 세션
        assert run(3.0, True, status_is(Obs.SOURCE_CAMERA_OK))
        assert got[-1].session_id == 'test_cam-boot1-s2'

        assert all(m.observations == [] for m in got)
        assert all(m.camera_id == 'test_cam' for m in got)
    finally:
        ex.shutdown()
        node.destroy_node()
        helper.destroy_node()


class FakePipeline:
    """모델 없이 사람 한 명을 내주는 인식기. present가 거짓이면 아무도 없음."""

    def __init__(self):
        self.present = True
        self.calls = 0

    def process(self, rgb):
        from robot_perception.association import (
            AssociationConfig, associate, Detection)
        self.calls += 1
        assert rgb.shape == (6, 8, 3)
        persons = [Detection('person', 0.9, (1, 1, 5, 6))] if self.present \
            else []
        heads = [Detection('head', 0.8, (2, 1, 4, 2))] if self.present else []
        # 8×6 영상이라 위 끝 검사(top_edge_px)는 끈다
        return associate(persons, heads,
                         AssociationConfig(top_edge_px=0.0)), 0.001


def test_tracks_published_with_tracker(ros):
    params = [
        Parameter('camera_id', value='test_cam'),
        Parameter('image_topic', value=TOPIC),
        Parameter('output_topic', value=OUT),
        Parameter('publish_rate_hz', value=10.0),
        Parameter('health.min_rate_hz', value=0.0),
        Parameter('tracking.min_hits', value=2),
        Parameter('tracking.expire_after_sec', value=0.5),
        Parameter('tracking.confirm_window_sec', value=0.5),
        Parameter('tracking.confirm_min_samples', value=3),
    ]
    fake = FakePipeline()
    node = PerceptionNode(pipeline=fake, parameter_overrides=params)
    helper = rclpy.create_node('test_helper2')
    pub = helper.create_publisher(Image, TOPIC, 10)
    got = []
    helper.create_subscription(Obs, OUT, got.append, 10)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    ex.add_node(helper)

    def run(seconds, until):
        end = time.monotonic() + seconds
        next_send = 0.0
        while time.monotonic() < end:
            if got and until(got[-1]):
                return True
            if time.monotonic() >= next_send:
                msg = Image()
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.header.frame_id = 'cam_optical'
                msg.width, msg.height, msg.encoding = 8, 6, 'rgb8'
                msg.step = 24
                msg.data = bytes(24 * 6)
                pub.publish(msg)
                next_send = time.monotonic() + 1 / 30
            ex.spin_once(timeout_sec=0.005)
        return False

    def track(state, confirmed=None):
        def check(m):
            return any(o.track_state == state and (
                confirmed is None or o.helmet.confirmed_state == confirmed)
                for o in m.observations)
        return check

    try:
        # 사람이 보이면 TRACKED, 0.5초 뒤 미착용 확정
        assert run(3.0, track(TargetObservation.TRACK_TRACKED))
        o = got[-1].observations[0]
        assert (o.track_id, o.helmet.state) == (1, PpeState.NOT_WORN)
        assert o.vest.reason == 'not_in_scope'
        assert (o.bbox.x_offset, o.bbox.width) == (1, 4)
        assert not o.position_valid
        assert got[-1].header.stamp == o.last_seen
        assert run(3.0, track(TargetObservation.TRACK_TRACKED,
                              PpeState.NOT_WORN))

        # 사라지면 같은 ID로 TEMPORARILY_LOST → EXPIRED → 빈 목록
        fake.present = False
        assert run(3.0, track(TargetObservation.TRACK_TEMPORARILY_LOST))
        lost = got[-1].observations[0]
        assert lost.track_id == 1 and lost.helmet.reason == 'track_lost'
        assert lost.helmet.confirmed_state == PpeState.UNKNOWN
        assert lost.bbox.width == 0
        assert run(3.0, track(TargetObservation.TRACK_EXPIRED))
        assert run(3.0, lambda m: m.observations == [])

        # 같은 프레임으로 두 번 발행하지 않음 (프레임 수 ≥ 인식 횟수)
        ids = [o.observation_id for m in got for o in m.observations]
        assert len(ids) == len(set(ids))
        assert all(m.source_status == Obs.SOURCE_CAMERA_OK for m in got)
    finally:
        ex.shutdown()
        node.destroy_node()
        helper.destroy_node()


class FakeWidePipeline:
    """64×48 영상에서 발밑이 (24, 40)인 사람 한 명 (위치 시험용)."""

    def process(self, rgb):
        from robot_perception.association import (
            AssociationConfig, associate, Detection)
        assert rgb.shape == (48, 64, 3)
        persons = [Detection('person', 0.9, (20, 5, 28, 40))]
        heads = [Detection('head', 0.8, (22, 5, 26, 9))]
        return associate(persons, heads, AssociationConfig()), 0.001


def test_position_from_camera_info_and_tf(ros):
    """보정 정보와 TF가 생기면 position_valid=true, 값은 투영 결과와 같음."""
    import math

    from geometry_msgs.msg import TransformStamped
    import numpy as np
    from robot_perception import ground_projection as gp
    from sensor_msgs.msg import CameraInfo
    from tf2_ros import StaticTransformBroadcaster

    info_topic = '/test_perception/camera_info'
    params = [
        Parameter('camera_id', value='test_cam'),
        Parameter('image_topic', value=TOPIC),
        Parameter('camera_info_topic', value=info_topic),
        Parameter('output_topic', value=OUT),
        Parameter('output_frame_id', value='map'),
        Parameter('publish_rate_hz', value=10.0),
        Parameter('health.min_rate_hz', value=0.0),
    ]
    node = PerceptionNode(pipeline=FakeWidePipeline(),
                          parameter_overrides=params)
    helper = rclpy.create_node('test_helper3')
    pub = helper.create_publisher(Image, TOPIC, 10)
    info_pub = helper.create_publisher(CameraInfo, info_topic, 10)
    got = []
    helper.create_subscription(Obs, OUT, got.append, 10)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    ex.add_node(helper)

    info = CameraInfo()
    info.width, info.height = 64, 48
    info.k = [50.0, 0.0, 32.0, 0.0, 50.0, 24.0, 0.0, 0.0, 1.0]
    info.d = [0.0] * 5

    # map ← 광학: 카메라 (1, 2, 1) 위치에서 +x를 보며 30° 아래로
    pitch = math.radians(30)
    base = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)  # 광학 → 앞 수평
    down = np.array([[math.cos(pitch), 0, math.sin(pitch)], [0, 1, 0],
                     [-math.sin(pitch), 0, math.cos(pitch)]])
    rot = down @ base
    w = math.sqrt(max(0.0, 1 + rot[0, 0] + rot[1, 1] + rot[2, 2])) / 2
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = 'map', 'cam_optical'
    tf.transform.translation.x = 1.0
    tf.transform.translation.y = 2.0
    tf.transform.translation.z = 1.0
    tf.transform.rotation.w = w
    tf.transform.rotation.x = (rot[2, 1] - rot[1, 2]) / (4 * w)
    tf.transform.rotation.y = (rot[0, 2] - rot[2, 0]) / (4 * w)
    tf.transform.rotation.z = (rot[1, 0] - rot[0, 1]) / (4 * w)
    pose = np.eye(4)
    pose[:3, :3], pose[:3, 3] = rot, (1.0, 2.0, 1.0)
    cam = gp.CameraModel.from_camera_info(info)
    expect = gp.ground_point(cam, pose, 24.0, 40.0)

    def run(seconds, until, with_info):
        end = time.monotonic() + seconds
        next_send = 0.0
        while time.monotonic() < end:
            if got and until(got[-1]):
                return True
            if time.monotonic() >= next_send:
                msg = Image()
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.header.frame_id = 'cam_optical'
                msg.width, msg.height, msg.encoding = 64, 48, 'rgb8'
                msg.step = 64 * 3
                msg.data = bytes(64 * 3 * 48)
                pub.publish(msg)
                if with_info:
                    info.header = msg.header
                    info_pub.publish(info)
                next_send = time.monotonic() + 1 / 30
            ex.spin_once(timeout_sec=0.005)
        return False

    def tracked(valid):
        return lambda m: any(
            o.track_state == TargetObservation.TRACK_TRACKED
            and o.position_valid == valid for o in m.observations)

    broadcaster = None
    try:
        # 보정 정보·TF가 없으면 추적은 되지만 위치는 무효
        assert run(3.0, tracked(False), with_info=False)
        # 보정 정보만 있으면 아직 무효 (no_tf)
        n = len(got)
        run(0.5, lambda m: False, with_info=True)
        assert got[n:] and not any(
            o.position_valid for m in got[n:] for o in m.observations)
        # TF까지 있으면 유효
        broadcaster = StaticTransformBroadcaster(helper)
        tf.header.stamp = helper.get_clock().now().to_msg()
        broadcaster.sendTransform(tf)
        assert run(3.0, tracked(True), with_info=True)
        o = got[-1].observations[0]
        assert o.position.x == pytest.approx(expect[0], abs=1e-4)
        assert o.position.y == pytest.approx(expect[1], abs=1e-4)
        assert o.position.z == 0.0
        assert got[-1].header.frame_id == 'map'
    finally:
        ex.shutdown()
        node.destroy_node()
        helper.destroy_node()


def test_position_waits_for_late_tf(ros):
    """촬영 시각 TF가 영상보다 늦게 와도 한 주기 미뤄 유효한 위치를 낸다."""
    from geometry_msgs.msg import TransformStamped
    from sensor_msgs.msg import CameraInfo
    from tf2_ros import TransformBroadcaster

    info_topic = '/test_perception/late_camera_info'
    node = PerceptionNode(pipeline=FakeWidePipeline(), parameter_overrides=[
        Parameter('camera_id', value='test_cam'),
        Parameter('image_topic', value=TOPIC),
        Parameter('camera_info_topic', value=info_topic),
        Parameter('output_topic', value=OUT),
        Parameter('publish_rate_hz', value=5.0),
        Parameter('health.min_rate_hz', value=0.0),
        Parameter('position.tf_tolerance_sec', value=0.0),
    ])
    helper = rclpy.create_node('test_helper_late_tf')
    pub = helper.create_publisher(Image, TOPIC, 10)
    info_pub = helper.create_publisher(CameraInfo, info_topic, 10)
    broadcaster = TransformBroadcaster(helper)
    got = []
    helper.create_subscription(Obs, OUT, got.append, 10)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    ex.add_node(helper)

    info = CameraInfo()
    info.width, info.height = 64, 48
    info.k = [50.0, 0.0, 32.0, 0.0, 50.0, 24.0, 0.0, 0.0, 1.0]
    info.d = [0.0] * 5

    waiting = []  # (TF를 보낼 시각, 영상 stamp)
    next_send = 0.0
    end = time.monotonic() + 3.0
    try:
        while time.monotonic() < end:
            now = time.monotonic()
            if now >= next_send:
                msg = Image()
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.header.frame_id = 'cam_optical'
                msg.width, msg.height, msg.encoding = 64, 48, 'rgb8'
                msg.step = 64 * 3
                msg.data = bytes(64 * 3 * 48)
                pub.publish(msg)
                info.header = msg.header
                info_pub.publish(info)
                waiting.append((now + 0.12, msg.header.stamp))
                next_send = now + 1 / 30
            while waiting and now >= waiting[0][0]:
                tf = TransformStamped()
                tf.header.stamp = waiting.pop(0)[1]
                tf.header.frame_id, tf.child_frame_id = 'map', 'cam_optical'
                # 높이 1 m에서 앞(+x)을 수평으로 보는 광학 좌표계
                tf.transform.translation.z = 1.0
                q = tf.transform.rotation
                q.x, q.y, q.z, q.w = -0.5, 0.5, -0.5, 0.5
                broadcaster.sendTransform(tf)
            ex.spin_once(timeout_sec=0.005)

        tracked = [m for m in got if any(
            o.track_state == TargetObservation.TRACK_TRACKED
            for o in m.observations)]
        assert len(tracked) >= 5
        # 첫 몇 개는 TF가 하나도 없어 무효일 수 있다
        assert all(m.observations[0].position_valid for m in tracked[3:])
        stamps = [m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
                  for m in got]
        assert stamps == sorted(stamps)
    finally:
        ex.shutdown()
        node.destroy_node()
        helper.destroy_node()


def test_session_id_differs_after_restart(ros):
    """C-1.6 #6: 같은 설정으로 노드를 다시 띄우면 session_id가 달라야 한다."""
    def make():
        node = PerceptionNode(parameter_overrides=[
            Parameter('camera_id', value='test_cam'),
            Parameter('image_topic', value=TOPIC + '_restart'),
            Parameter('output_topic', value=OUT + '_restart')])
        try:
            return node.session_id(1)
        finally:
            node.destroy_node()

    first, second = make(), make()
    assert first != second
    assert first.startswith('test_cam-') and first.endswith('-s1')


def _zone_run(tmp_path, zone_points):
    """보정·TF가 있는 카메라로 고정된 한 사람을 보고 위험구역 이벤트를 모은다."""
    import math

    from geometry_msgs.msg import TransformStamped
    import numpy as np
    from robot_perception import ground_projection as gp
    from sensor_msgs.msg import CameraInfo
    from tf2_ros import StaticTransformBroadcaster

    zones_file = tmp_path / 'zones.yaml'
    zones_file.write_text(
        'map_version: t\nzones:\n  - zone_id: zz\n    frame_id: map\n'
        f'    points: {zone_points}\n', encoding='utf-8')
    info_topic = '/test_perception/camera_info_z'
    out = '/test_perception/observations_z'
    params = [
        Parameter('camera_id', value='test_cam'),
        Parameter('image_topic', value=TOPIC),
        Parameter('camera_info_topic', value=info_topic),
        Parameter('output_topic', value=out),
        Parameter('output_frame_id', value='map'),
        Parameter('publish_rate_hz', value=10.0),
        Parameter('health.min_rate_hz', value=0.0),
        Parameter('zones.file', value=str(zones_file)),
    ]
    node = PerceptionNode(pipeline=FakeWidePipeline(),
                          parameter_overrides=params)
    helper = rclpy.create_node('test_helper_zone')
    pub = helper.create_publisher(Image, TOPIC, 10)
    info_pub = helper.create_publisher(CameraInfo, info_topic, 10)
    got = []
    helper.create_subscription(Obs, out, got.append, 10)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    ex.add_node(helper)
    info = CameraInfo()
    info.width, info.height = 64, 48
    info.k = [50.0, 0.0, 32.0, 0.0, 50.0, 24.0, 0.0, 0.0, 1.0]
    info.d = [0.0] * 5
    pitch = math.radians(30)
    base = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)
    down = np.array([[math.cos(pitch), 0, math.sin(pitch)], [0, 1, 0],
                     [-math.sin(pitch), 0, math.cos(pitch)]])
    rot = down @ base
    w = math.sqrt(max(0.0, 1 + rot[0, 0] + rot[1, 1] + rot[2, 2])) / 2
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = 'map', 'cam_optical'
    tf.transform.translation.x, tf.transform.translation.y = 1.0, 2.0
    tf.transform.translation.z = 1.0
    tf.transform.rotation.w = w
    tf.transform.rotation.x = (rot[2, 1] - rot[1, 2]) / (4 * w)
    tf.transform.rotation.y = (rot[0, 2] - rot[2, 0]) / (4 * w)
    tf.transform.rotation.z = (rot[1, 0] - rot[0, 1]) / (4 * w)
    pose = np.eye(4)
    pose[:3, :3], pose[:3, 3] = rot, (1.0, 2.0, 1.0)
    expect = gp.ground_point(gp.CameraModel.from_camera_info(info), pose,
                             24.0, 40.0)
    broadcaster = StaticTransformBroadcaster(helper)
    tf.header.stamp = helper.get_clock().now().to_msg()
    broadcaster.sendTransform(tf)
    try:
        end = time.monotonic() + 4.0
        next_send = 0.0
        while time.monotonic() < end:
            if time.monotonic() >= next_send:
                msg = Image()
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.header.frame_id = 'cam_optical'
                msg.width, msg.height, msg.encoding = 64, 48, 'rgb8'
                msg.step = 64 * 3
                msg.data = bytes(64 * 3 * 48)
                pub.publish(msg)
                info.header = msg.header
                info_pub.publish(info)
                next_send = time.monotonic() + 1 / 30
            ex.spin_once(timeout_sec=0.005)
    finally:
        ex.shutdown()
        node.destroy_node()
        helper.destroy_node()
    return expect, [
        (o.zone_event, o.zone_id) for m in got for o in m.observations
        if o.track_state == TargetObservation.TRACK_TRACKED
        and o.position_valid]


def test_zone_event_entered_then_inside(ros, tmp_path):
    expect, events = _zone_run(tmp_path, '[[-50, -50], [50, -50], [50, 50], [-50, 50]]')
    assert events, 'no valid tracked observation'
    assert events[0] == (TargetObservation.ZONE_ENTERED, 'zz')
    assert all(e == (TargetObservation.ZONE_INSIDE, 'zz')
               for e in events[1:])
    assert len(events) > 3


def test_zone_event_none_outside_zone(ros, tmp_path):
    expect, events = _zone_run(tmp_path, '[[-9, -9], [-8, -9], [-8, -8], [-9, -8]]')
    assert events
    assert all(e == (TargetObservation.ZONE_NONE, '') for e in events)


def _version_node(tmp_path, map_version):
    from rclpy.parameter import Parameter

    from robot_perception.perception_node import PerceptionNode
    zones_file = tmp_path / 'zones_v.yaml'
    zones_file.write_text(
        'map_version: room-1\nzones:\n  - zone_id: zz\n    frame_id: map\n'
        '    points: [[0, 0], [1, 0], [1, 1], [0, 1]]\n', encoding='utf-8')
    params = [
        Parameter('camera_id', value='test_cam'),
        Parameter('image_topic', value=TOPIC),
        Parameter('camera_info_topic', value=''),
        Parameter('output_topic', value='/test_perception/observations_v'),
        Parameter('output_frame_id', value='map'),
        Parameter('zones.file', value=str(zones_file)),
        Parameter('map_version', value=map_version),
    ]
    return PerceptionNode(pipeline=FakePipeline(), parameter_overrides=params)


def test_zone_off_when_map_version_differs(ros, tmp_path):
    node = _version_node(tmp_path, 'room-2')
    try:
        assert node.zone_tracker is None          # 지도 버전이 다르면 끔
    finally:
        node.destroy_node()
    node = _version_node(tmp_path, 'room-1')
    try:
        assert node.zone_tracker is not None
    finally:
        node.destroy_node()
    node = _version_node(tmp_path, '')
    try:
        assert node.zone_tracker is not None      # 비워 두면 검사하지 않음
    finally:
        node.destroy_node()


def test_map_version_change_starts_new_session(ros, tmp_path):
    from rclpy.parameter import Parameter
    node = _version_node(tmp_path, 'room-2')
    try:
        assert node.zone_tracker is None
        res = node.set_parameters([Parameter('map_version', value='room-1')])
        assert res[0].successful
        assert node.zone_tracker is not None      # 맞는 버전으로 바꾸면 켬
        h = node.health                           # 영상이 아직 없어 정상이 아님
        assert h.need_new_session                 # 회복 때 새 세션
        h.status = SOURCE_CAMERA_OK               # 정상 상태에서는 바로
        node.set_parameters([Parameter('calibration_id', value='cal-2')])
        assert h.force_new_session
    finally:
        node.destroy_node()


def test_publish_failure_is_ignored_only_during_shutdown(ros, monkeypatch):
    node = PerceptionNode(parameter_overrides=[
        Parameter('recognition.enabled', value=False)])

    def fail(msg):
        raise RuntimeError('Failed to publish')

    monkeypatch.setattr(node.pub, 'publish', fail)
    try:
        with pytest.raises(RuntimeError):
            node._publish(Obs())            # 실행 중 실패는 그대로 올림
        states = iter([True, False])        # 발행 직전에는 정상, 실패 뒤에는 종료됨
        monkeypatch.setattr(rclpy, 'ok', lambda context=None: next(states))
        node._publish(Obs())
    finally:
        monkeypatch.undo()
        node.destroy_node()


class SlowPipeline(FakePipeline):
    """추론이 발행 주기보다 오래 걸리는 인식기."""

    def __init__(self, seconds, error=None):
        super().__init__()
        self.seconds, self.error = seconds, error

    def process(self, rgb):
        time.sleep(self.seconds)
        if self.error:
            raise self.error
        return super().process(rgb)


def _slow_run(pipeline, seconds, send_for):
    """send_for초 동안 30 Hz로 보내며 seconds초 돌린 뒤 받은 메시지."""
    node = PerceptionNode(pipeline=pipeline, parameter_overrides=[
        Parameter('camera_id', value='test_cam'),
        Parameter('image_topic', value=TOPIC + '_slow'),
        Parameter('output_topic', value=OUT + '_slow'),
        Parameter('publish_rate_hz', value=5.0),
        Parameter('health.max_latency_sec', value=0.2),
        Parameter('health.disconnect_after_sec', value=0.5),
        Parameter('health.min_rate_hz', value=10.0),
    ])
    helper = rclpy.create_node('test_helper_slow')
    pub = helper.create_publisher(Image, TOPIC + '_slow', 10)
    got = []
    helper.create_subscription(Obs, OUT + '_slow', got.append, 10)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    ex.add_node(helper)
    start = time.monotonic()
    next_send = 0.0
    try:
        while time.monotonic() < start + seconds:
            now = time.monotonic()
            if now < start + send_for and now >= next_send:
                msg = Image()
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.header.frame_id = 'cam_optical'
                msg.width, msg.height, msg.encoding = 8, 6, 'rgb8'
                msg.step = 24
                msg.data = bytes(24 * 6)
                pub.publish(msg)
                next_send = now + 1 / 30
            ex.spin_once(timeout_sec=0.005)
    finally:
        ex.shutdown()
        node.destroy_node()
        helper.destroy_node()
    return got


def test_slow_inference_keeps_receiving(ros):
    """0.3초 추론에도 수신이 막히지 않아 STALE 없이 추론 속도만큼 나온다."""
    got = _slow_run(SlowPipeline(0.3), 3.5, 3.5)
    ok = [m for m in got if m.source_status == Obs.SOURCE_CAMERA_OK]
    first = got.index(ok[0])
    assert all(m.source_status == Obs.SOURCE_CAMERA_OK for m in got[first:])
    assert len(ok) >= 9        # 주기마다 건너뛰면(2.5 Hz) 8개 이하


def test_result_is_dropped_after_disconnect(ros):
    """추론 중에 영상이 끊기면 그 결과는 내지 않는다."""
    pipeline = SlowPipeline(1.5)
    got = _slow_run(pipeline, 3.0, 0.8)
    assert pipeline.calls >= 1
    assert got[-1].source_status == Obs.SOURCE_DISCONNECTED
    assert all(m.observations == [] for m in got)


@pytest.mark.parametrize('timing_log', [False, True])
def test_timing_logs(ros, monkeypatch, timing_log):
    """상태 전환 로그의 rx 값, 발행·버림의 frame_timing, 기본 꺼짐."""
    import numpy as np

    params = [Parameter('image_topic', value=TOPIC + '_timing'),
              Parameter('output_topic', value=OUT + '_timing')]
    if timing_log:
        params.append(Parameter('timing_log', value=True))
    node = PerceptionNode(pipeline=FakePipeline(), parameter_overrides=params)
    lines = []

    class Log:
        def info(self, text, **kwargs):
            lines.append(text)
        warning = error = info

    monkeypatch.setattr(node, 'get_logger', Log)

    def submit(seq):
        node._on_frame(Frame(
            'cam', 'cam_optical', node._now(), node._steady(), 8, 6, 'rgb8',
            np.zeros((6, 8, 3), np.uint8), seq))
        if seq == 1:
            node._on_timer()      # 첫 CAMERA_OK, 추론 요청
        else:
            node._submit(node._next_message())
        end = time.monotonic() + 3.0
        while node.done is None and time.monotonic() < end:
            time.sleep(0.005)
        assert node.done is not None

    try:
        submit(1)
        node._on_result()
        submit(2)
        node.health.status = Obs.SOURCE_STALE   # 추론 중에 상태가 나빠진 경우
        node._on_result()
        status = [t for t in lines if t.startswith('source_status')]
        assert ' rx_age=' in status[0] and ' rx_delay=' in status[0]
        timing = [t for t in lines if t.startswith('frame_timing')]
        got = [(t.split(' seq=')[1].split()[0], t.split(' result=')[1].split()[0])
               for t in timing]
        assert got == ([('1', 'published'), ('2', 'dropped_input')]
                       if timing_log else [])
    finally:
        node.destroy_node()


def test_inference_error_reaches_node_thread(ros):
    with pytest.raises(ValueError, match='broken'):
        _slow_run(SlowPipeline(0.0, ValueError('broken')), 2.0, 2.0)


def test_second_sigint_does_not_cut_cleanup(monkeypatch):
    """정리 중에 온 두 번째 Ctrl+C가 추론 스레드 정리를 끊지 않는다."""
    done = []

    class Node:
        def destroy_node(self):
            os.kill(os.getpid(), signal.SIGINT)
            time.sleep(0.05)
            done.append(True)

    def interrupted(node):
        raise KeyboardInterrupt

    monkeypatch.setattr(perception_node, 'PerceptionNode', Node)
    monkeypatch.setattr(rclpy, 'init', lambda **kwargs: None)
    monkeypatch.setattr(rclpy, 'spin', interrupted)
    monkeypatch.setattr(rclpy, 'try_shutdown', lambda: None)
    previous = signal.signal(signal.SIGINT, signal.default_int_handler)
    try:
        perception_node.main()
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, previous)
    assert done == [True]


@pytest.mark.parametrize('running', [False, True])
def test_spin_runtime_error_is_ignored_only_during_shutdown(monkeypatch, running):
    class Node:
        def destroy_node(self):
            pass

    def fail(node):
        raise RuntimeError('take failed')

    monkeypatch.setattr(perception_node, 'PerceptionNode', Node)
    monkeypatch.setattr(rclpy, 'init', lambda **kwargs: None)
    monkeypatch.setattr(rclpy, 'spin', fail)
    monkeypatch.setattr(rclpy, 'ok', lambda **kwargs: running)
    monkeypatch.setattr(rclpy, 'try_shutdown', lambda: None)
    previous = signal.getsignal(signal.SIGINT)
    try:
        if running:
            with pytest.raises(RuntimeError):
                perception_node.main()
        else:
            perception_node.main()
    finally:
        signal.signal(signal.SIGINT, previous)
