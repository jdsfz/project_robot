"""CTM2 ROS 연결부 시험 (telemetry_ros2). 가짜 hub, 이 PC 안 전용 ROS 도메인."""
import os
import time
from types import SimpleNamespace
from unittest.mock import Mock

os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
os.environ['ROS_DOMAIN_ID'] = '89'
os.environ.pop('ROS_STATIC_PEERS', None)

from nav_msgs.msg import OccupancyGrid, Odometry  # noqa: E402, I100
from project_robot_interfaces.msg import RobotStatus, TargetObservationArray  # noqa: E402
import pytest  # noqa: E402
import rclpy  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy  # noqa: E402
from rclpy.serialization import deserialize_message  # noqa: E402
from robot_mission import telemetry_ros2 as ros2  # noqa: E402
from robot_mission import telemetry_server as server  # noqa: E402
from robot_mission import telemetry_wire as wire  # noqa: E402
from sensor_msgs.msg import CompressedImage, Image  # noqa: E402
from std_msgs.msg import Bool, UInt8  # noqa: E402

JPEG = b'\xff\xd8\xff\xe0test\xff\xd9'


class FakeHub:

    def __init__(self, robots, accept=True):
        self.robots, self.version, self.on_estop = robots, 2, None
        self.sent, self.accept = [], accept

    def publish(self, kind, payload, robot=0):
        self.sent.append((kind, robot, bytes(payload)))
        return self.accept


class FakeEncoder:

    def encode(self, image):
        return JPEG


@pytest.fixture(scope='module', autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


class Rig:

    def __init__(self, robots=('r1',), transport='compressed', before=None):
        self.node = rclpy.create_node('relay_under_test')
        self.peer = rclpy.create_node('fake_peer')
        self.node.camera_transport = transport
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.executor.add_node(self.peer)
        if before:
            before(self.peer)
        self.hub = FakeHub(robots)
        self.binding = ros2.install(self.node, self.hub, encoder=FakeEncoder(), rate_hz=100.0)

    def spin_until(self, done, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.02)
            if done():
                return True
        return False

    def spin(self, seconds):
        self.spin_until(lambda: False, seconds)

    def publisher(self, msg_type, topic, qos=10):
        pub = self.peer.create_publisher(msg_type, topic, qos)
        assert self.spin_until(lambda: pub.get_subscription_count() == 1), topic
        return pub

    def estops(self, names):
        got = {name: [] for name in names}
        for name in names:
            self.peer.create_subscription(Bool, name, lambda m, n=name: got[n].append(m.data), 10)
        for pub in self.binding.estop_pubs.values():
            assert self.spin_until(lambda: pub.get_subscription_count() == 1)
        return got

    def kinds(self, kind):
        return [(robot, payload) for k, robot, payload in self.hub.sent if k == kind]

    def close(self):
        self.binding.close()
        self.executor.shutdown()
        self.node.destroy_node()
        self.peer.destroy_node()


@pytest.fixture
def make():
    rigs = []

    def build(**kwargs):
        rigs.append(Rig(**kwargs))
        return rigs[-1]

    yield build
    for rig in rigs:
        rig.close()


def jpeg_msg(data=JPEG, sec=1):
    msg = CompressedImage()
    msg.header.stamp.sec = sec
    msg.format = 'jpeg'
    msg.data = data
    return msg


def test_only_the_two_robot_layouts_are_accepted():
    assert ros2.prefixes(('r1',)) == {'r1': ''}
    assert ros2.prefixes(('r1', 'r2')) == {'r1': '/r1', 'r2': '/r2'}
    for robots in ((), ('r2',), ('r2', 'r1'), ('r1', 'r3')):
        with pytest.raises(ValueError):
            ros2.prefixes(robots)


@pytest.mark.parametrize('transport, camera, msg_type, reliability', [
    ('compressed', '/camera/image_raw/compressed', CompressedImage,
     ReliabilityPolicy.BEST_EFFORT),
    ('raw', '/camera/image_raw', Image, ReliabilityPolicy.RELIABLE),
])
def test_subscriptions_types_and_qos(make, transport, camera, msg_type, reliability):
    rig = make(transport=transport)
    subs = {s.topic_name: s for s in rig.node.subscriptions}
    expected = {
        camera: (msg_type, reliability, 1),
        '/perception/observations': (TargetObservationArray, ReliabilityPolicy.RELIABLE, 10),
        '/odom': (Odometry, ReliabilityPolicy.RELIABLE, 10),
        '/robot/status': (RobotStatus, ReliabilityPolicy.RELIABLE, 10),
        '/safety/stop_reason': (UInt8, ReliabilityPolicy.RELIABLE, 10),
        '/map': (OccupancyGrid, ReliabilityPolicy.RELIABLE, 1),
        '/cctv/image_raw/compressed': (CompressedImage, ReliabilityPolicy.BEST_EFFORT, 1),
        '/perception/cctv/observations': (TargetObservationArray, ReliabilityPolicy.RELIABLE, 10),
    }
    assert set(subs) == set(expected)
    for topic, (kind_type, kind_reliability, depth) in expected.items():
        sub = subs[topic]
        assert (sub.msg_type, sub.qos_profile.reliability, sub.qos_profile.depth) == (
            kind_type, kind_reliability, depth), topic
    assert subs['/map'].qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL
    assert rig.hub.on_estop == rig.binding.on_estop


def test_values_go_out_with_their_kind_and_robot(make):
    rig = make()
    status = RobotStatus()
    status.pose_valid = True
    for msg_type, topic, kind, robot, msg in (
            (TargetObservationArray, '/perception/observations', wire.KIND_OBSERVATIONS, 1,
             TargetObservationArray()),
            (Odometry, '/odom', wire.KIND_ODOM, 1, Odometry()),
            (RobotStatus, '/robot/status', wire.KIND_ROBOT_STATUS, 1, status),
            (UInt8, '/safety/stop_reason', wire.KIND_STOP_REASON, 1, UInt8(data=2)),
            (TargetObservationArray, '/perception/cctv/observations',
             wire.KIND_CCTV_OBSERVATIONS, 0, TargetObservationArray()),
            (CompressedImage, '/camera/image_raw/compressed', wire.KIND_IMAGE, 1, jpeg_msg()),
            (CompressedImage, '/cctv/image_raw/compressed', wire.KIND_CCTV_IMAGE, 0, jpeg_msg())):
        rig.publisher(msg_type, topic).publish(msg)
        assert rig.spin_until(lambda: rig.kinds(kind)), topic
        sent_robot, payload = rig.kinds(kind)[0]
        assert sent_robot == robot, topic
        assert deserialize_message(payload, msg_type) == msg, topic


def test_two_robots_keep_their_own_frames(make):
    rig = make(robots=('r1', 'r2'))
    names = {s.topic_name for s in rig.node.subscriptions}
    assert {'/r1/odom', '/r2/odom', '/r1/camera/image_raw/compressed',
            '/r2/camera/image_raw/compressed', '/r2/perception/observations', '/map'} <= names
    assert '/odom' not in names
    pubs = [rig.publisher(CompressedImage, f'/{rid}/camera/image_raw/compressed')
            for rid in ('r1', 'r2')]
    for pub in pubs:
        pub.publish(jpeg_msg())          # the same stamp on both robots
    assert rig.spin_until(lambda: len(rig.kinds(wire.KIND_IMAGE)) == 2)
    assert sorted(robot for robot, _ in rig.kinds(wire.KIND_IMAGE)) == [1, 2]


def test_a_map_published_before_the_relay_started_arrives(make):
    latched = rclpy.qos.QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    grid = OccupancyGrid()
    grid.info.width = 2
    grid.data = [0, 100]

    def before(peer):
        peer.create_publisher(OccupancyGrid, '/map', latched).publish(grid)

    rig = make(before=before)
    assert rig.spin_until(lambda: rig.kinds(wire.KIND_MAP))
    robot, payload = rig.kinds(wire.KIND_MAP)[0]
    assert robot == 0
    assert deserialize_message(payload, OccupancyGrid) == grid


def test_a_broken_cctv_frame_is_dropped(make):
    rig = make()
    pub = rig.publisher(CompressedImage, '/cctv/image_raw/compressed')
    pub.publish(jpeg_msg(b'not a jpeg'))
    assert rig.spin_until(lambda: rig.binding.rejected == 1)
    rig.spin(0.3)
    assert not rig.kinds(wire.KIND_CCTV_IMAGE)


def test_raw_camera_is_encoded(make):
    rig = make(transport='raw')
    image = Image()
    image.header.stamp.sec = 3
    rig.publisher(Image, '/camera/image_raw').publish(image)
    assert rig.spin_until(lambda: rig.kinds(wire.KIND_IMAGE))
    out = deserialize_message(rig.kinds(wire.KIND_IMAGE)[0][1], CompressedImage)
    assert (out.format, bytes(out.data), out.header) == ('jpeg', JPEG, image.header)


def test_estop_is_published_only_on_request_and_to_the_target(make):
    rig = make(robots=('r1', 'r2'))
    got = rig.estops(['/r1/safety/estop', '/r2/safety/estop', '/safety/estop'])
    rig.spin(0.5)
    assert not any(got.values())                     # nothing on start

    def request(on, target):
        for values in got.values():
            values.clear()
        rig.hub.on_estop(on, target)
        rig.spin(0.3)
        return got['/r1/safety/estop'], got['/r2/safety/estop'], got['/safety/estop']

    assert request(True, '') == ([True], [True], [])
    assert request(False, 'r2') == ([], [False], [])
    assert request(True, 'r1') == ([True], [], [])
    assert request(False, '') == ([False], [False], [])
    assert request(True, 'r3') == ([], [], [])
    rig.spin(1.3)
    assert got['/r1/safety/estop'] == []             # never repeated by the relay


def test_single_robot_estop_has_no_prefix(make):
    rig = make()
    got = rig.estops(['/safety/estop'])['/safety/estop']
    for on, target in ((True, ''), (True, 'r1'), (True, 'r2'), (False, '')):
        rig.hub.on_estop(on, target)
    assert rig.spin_until(lambda: len(got) == 3)
    rig.spin(0.3)
    assert got == [True, True, False]


def test_close_publishes_nothing_and_later_requests_are_ignored(make):
    rig = make()
    got = rig.estops(['/safety/estop'])['/safety/estop']
    late = rig.hub.on_estop
    rig.binding.close()
    rig.binding.close()
    assert rig.hub.on_estop is None
    late(True, '')
    rig.spin(0.3)
    assert got == []
    assert all(not w._thread.is_alive() for w in rig.binding.workers.values())


# ---- 실제 TelemetryHub._estop + 실제 Binding.on_estop. ROS 쪽은 가짜 node 라 토픽을 내지 않는다 ----

ESTOP_COUNTS = ('received', 'delivered', 'rejected', 'undelivered', 'failed', 'late')
CLIENT = SimpleNamespace(addr=('127.0.0.1', 0))     # hub 로그가 읽는 손님 주소만 있는 가짜 손님


class FakePublisher:

    def __init__(self):
        self.fail = None        # 예외를 넣으면 publish 가 그 예외를 낸다
        self.attempts = 0
        self.sent = []

    def publish(self, msg):
        self.attempts += 1
        if self.fail is not None:
            raise self.fail
        self.sent.append(msg.data)


class FakeNode:
    camera_transport = 'compressed'

    def __init__(self):
        self.pubs = {}          # 토픽 → FakePublisher
        self.logger = Mock()

    def create_publisher(self, msg_type, topic, *args, **kwargs):
        assert msg_type is Bool, topic
        self.pubs[topic] = FakePublisher()
        return self.pubs[topic]

    def create_subscription(self, *args, **kwargs):
        return None

    def get_logger(self):
        return self.logger


@pytest.fixture
def relay():
    """실제 CTM2 hub(127.0.0.1 임의 포트, 접속 없음)에 가짜 node 로 Binding 을 잇는 함수."""
    made = []

    def build(robots=('r1',)):
        hub = server.TelemetryHub(port=0, version=2, robots=robots)
        node = FakeNode()
        binding = ros2.install(node, hub, encoder=FakeEncoder(), rate_hz=100.0)
        made.append((hub, binding))
        return hub, node, binding

    yield build
    for hub, binding in made:
        binding.close()
        hub.close()


def tally(**counted):
    return {**dict.fromkeys(ESTOP_COUNTS, 0), **counted}


def counts(hub):
    return {name: hub.estops[name] for name in ESTOP_COUNTS}


@pytest.mark.parametrize('target', ['', 'r1'])
def test_a_failed_estop_publish_is_counted_as_failed_not_delivered(relay, target):
    hub, node, _ = relay()
    pub = node.pubs['/safety/estop']
    pub.fail = RuntimeError('publisher gone')
    hub._estop(CLIENT, True, target)
    assert pub.attempts == 1 and pub.sent == []
    assert counts(hub) == tally(received=1, failed=1)       # 못 냈으면 전달로 세지 않는다
    pub.fail = None
    hub._estop(CLIENT, True, target)                        # 같은 요청을 다시 받으면 다시 낸다
    assert pub.sent == [True]
    assert counts(hub) == tally(received=2, failed=1, delivered=1)


@pytest.mark.parametrize('broken, on', [('r1', True), ('r2', True), ('r1', False)])
def test_a_request_for_all_reaches_the_other_robot_when_one_publish_fails(relay, broken, on):
    hub, node, _ = relay(robots=('r1', 'r2'))
    other = 'r2' if broken == 'r1' else 'r1'
    bad, good = node.pubs[f'/{broken}/safety/estop'], node.pubs[f'/{other}/safety/estop']
    bad.fail = RuntimeError('publisher gone')
    hub._estop(CLIENT, on, '')
    assert bad.attempts == 1 and bad.sent == []
    assert good.sent == [on]                                # 한 로봇이 실패해도 나머지에는 낸다
    assert counts(hub) == tally(received=1, failed=1)       # 하나라도 못 냈으면 전달이 아니다
    hub._estop(CLIENT, on, other)                           # 멀쩡한 로봇만 고른 요청은 전달
    assert good.sent == [on, on] and bad.attempts == 1
    assert counts(hub) == tally(received=2, failed=1, delivered=1)


def test_after_close_the_hub_counts_estop_as_undelivered(relay):
    hub, node, binding = relay(robots=('r1', 'r2'))
    r1, r2 = node.pubs['/r1/safety/estop'], node.pubs['/r2/safety/estop']
    hub._estop(CLIENT, True, 'r1')
    assert r1.sent == [True] and counts(hub) == tally(received=1, delivered=1)
    callback = hub.on_estop
    binding.close()
    # 종료 직전에 읽어 둔 콜백도 발행 성공으로 집계하지 않는다.
    assert callback(True, 'r1') == server.ESTOP_UNDELIVERED
    for on, target in ((True, ''), (False, 'r1')):
        hub._estop(CLIENT, on, target)
    assert counts(hub) == tally(received=3, delivered=1, undelivered=2)
    assert (r1.attempts, r2.attempts) == (1, 0)             # close 뒤에는 켬도 해제도 내지 않는다
