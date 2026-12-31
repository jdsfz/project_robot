"""One Gazebo world ↔ one simulation-only ROS graph, over a private stdio stream.

PC reads Gazebo sensors. Only the peer's safety_monitor supplies velocity.
Neither endpoint publishes any ROS velocity command. No auto-reconnect.
"""
# 센서 전달·기한·정지 처리를 한 곳에 두어 통합 시험과 Sync 01 이 같은 전송 경로를 쓰게 한다.
# Gazebo 통합 진단은 CCTV 를 포함한 INPUT, Sync 01 은 CCTV 를 뺀 SYNC_INPUT 을 쓴다.
import argparse
import base64
from contextlib import contextmanager
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message, serialize_message
from robot_mission.onboard_control import ros_local_only
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, LaserScan
from std_msgs.msg import UInt8
from tf2_msgs.msg import TFMessage
import yaml
import zlib

from sight_io import Lines, write_frame, raw_clock

ROOT = Path(__file__).resolve().parents[2]
INPUT = {'/clock': Clock, '/odom': Odometry, '/tf': TFMessage, '/scan': LaserScan,
         '/ultrasonic': LaserScan, '/camera/image_raw': Image, '/camera/camera_info': CameraInfo,
         '/cctv/image_raw': Image, '/cctv/camera_info': CameraInfo}
SYNC_INPUT = {k: v for k, v in INPUT.items() if not k.startswith('/cctv/')}
SAFE, REASON = '/cmd_vel_safe', '/safety/stop_reason'
# Same wall-time windows as hil_gate.Gate, including both cameras.
FAST, SLOW = .25, .8
# CCTV 를 포함한 Gazebo 통합 진단(sync 아님)에서 PC 가 Pi 응답을 받아 검사를 마쳐야 하는 기한.
# 직전 유효 출력 검사(첫 주기는 시작) 시점부터 잰다. 센서 신선도, Pi 쪽 기한, Gazebo 정지
# 감시는 FAST 그대로다. C 가 시험을 위해 임의로 정한 잠정 값이며 다른 파트와 합의한 값이 아니다.
RESPONSE = .35
ZERO = (0., 0., 0.)
CV = CvBridge()
PREFIX = '/c_gz_input'


def check_env(env, domain):
    if (not ros_local_only(env) or env.get('ROS_DOMAIN_ID') != str(domain)
            or domain in (0, 40)):
        raise ValueError('require explicit simulation domain, LOCALHOST, no DDS overrides; '
                         'do not use the field domain 40 or default domain')


def inputs(topics=INPUT):
    rows = yaml.safe_load((ROOT/'src/raspbot_bringup/config/bridge.yaml').read_text())
    result = []
    for row in rows:
        topic = row['ros_topic_name']
        if topic in topics and row['direction'] == 'GZ_TO_ROS':
            result.append(dict(row, ros_topic_name=PREFIX + topic))
    if sorted(r['ros_topic_name'] for r in result) != sorted(PREFIX + k for k in topics):
        raise ValueError('unexpected Gazebo sensor contract')
    return result


def stamp(msg):
    if isinstance(msg, TFMessage):
        msg = msg.transforms[0]
    t = msg.clock if isinstance(msg, Clock) else msg.header.stamp
    return t.sec * 10**9 + t.nanosec


def encode(msg):
    if isinstance(msg, Image):
        raw = CV.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        jpg = CV.cv2_to_compressed_imgmsg(raw, dst_format='jpg')
        jpg.header = msg.header
        msg = jpg
    return base64.b64encode(serialize_message(msg)).decode('ascii')


def decode(topic, data):
    cls = INPUT[topic]
    msg = deserialize_message(base64.b64decode(data, validate=True),
                              CompressedImage if cls is Image else cls)
    if cls is not Image:
        return {topic: msg}
    bgr = CV.compressed_imgmsg_to_cv2(msg, desired_encoding='bgr8')
    raw = CV.cv2_to_imgmsg(bgr, encoding='bgr8', header=msg.header)
    return {topic: raw, topic + '/compressed': msg}


class Samples:
    def __init__(self, topics=INPUT, clock=None):
        self.clock = clock or (lambda: time.monotonic())
        self.topics = topics
        self.times = {}
        self.stamps = {}
        self.pending = {}

    def add(self, name, msg):
        current = stamp(msg)
        previous = self.stamps.get(name, -1)
        if current < previous:
            raise ValueError('rewound ' + name)
        if current != previous:
            self.times[name] = self.clock()
            self.stamps[name] = current
            self.pending[name] = msg

    def missing(self, now):
        return [k for k in self.topics if now - self.times.get(k, -math.inf) >
                (FAST if k in ('/clock', '/odom') else SLOW)]

    def pack(self):
        batch = {k: encode(m) for k, m in self.pending.items()}
        self.pending.clear()
        return batch


def velocity(reply, seq, limits):
    if (type(reply.get('seq')) is not int or reply['seq'] != seq
            or type(reply.get('reason')) is not int or not 0 <= reply['reason'] <= 255):
        raise ValueError('unexpected response')
    v = reply['safe']
    if (not isinstance(v, list) or len(v) != 3 or
            any(type(x) not in (int, float) or not math.isfinite(x) or abs(x) > bound
                for x, bound in zip(v, limits))):
        raise ValueError('invalid safety output')
    return ZERO if reply['reason'] else tuple(v)


def graph(node, outputs, battery=False):
    readers = sorted(p.node_name for p in node.get_subscriptions_info_by_topic(SAFE))
    allowed = [[node.get_name()]]
    if battery:
        allowed.append(sorted([node.get_name(), 'battery_sim']))
    if 'raspbot_driver' in node.get_node_names() or readers not in allowed:
        raise RuntimeError('driver or other velocity consumer present')
    for k in outputs:
        if node.count_publishers(k) > 1:
            raise RuntimeError('competing sensor ' + k)
    for k in (SAFE, REASON):
        pubs = node.get_publishers_info_by_topic(k)
        if len(pubs) != 1 or pubs[0].node_name != 'safety_monitor':
            raise RuntimeError('expected one safety_monitor for ' + k)


def sync_payload(samples):
    # Losslessly compress serialized sensor data, especially repeated scan values.
    return base64.b64encode(zlib.compress(json.dumps(samples, separators=(',', ':')).encode(),
                                          level=1)).decode('ascii')


def sync_samples(payload):
    decoder = zlib.decompressobj()
    data = decoder.decompress(base64.b64decode(payload, validate=True), 8 << 20)
    if not decoder.eof or decoder.unused_data:
        raise ValueError('invalid or oversized sensor batch')
    return json.loads(data)


def send(pipe, packet, deadline, clock=time.monotonic):
    write_frame(pipe, (json.dumps(packet, allow_nan=False, separators=(',', ':')) +
                       '\n').encode(), deadline, clock)


@contextmanager
def mission_stack(node, args):
    if not args.stack:
        yield None
        return
    end = time.monotonic() + 2
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.05)
    if (node.get_node_names() != [node.get_name()] or node.count_subscribers(SAFE)
            or node.count_subscribers('/cmd_vel')):
        raise RuntimeError('full simulation requires a fresh, empty ROS graph')
    mission, detectors = (Path(x).resolve(strict=True) for x in args.stack)
    launch = Path(__file__).with_name('gazebo_launch.py').resolve()
    command = [sys.executable, str(launch), f'sim_domain:={args.sim_domain}',
               f'mission_file:={mission}', f'recognition_file:={detectors}']
    if args.sim_battery:
        command.append('sim_battery:=true')
    if args.no_d:
        command.append('no_d:=true')
    if args.ctm2_port is not None:
        command.append(f'ctm2_port:={args.ctm2_port}')
    with subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=sys.stderr) as stack:
        try:
            yield stack
        finally:
            if stack.poll() is None:
                stack.send_signal(signal.SIGINT)
                try:
                    stack.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    print(f'waiting for graceful shutdown of trial launcher PID {stack.pid}',
                          file=sys.stderr, flush=True)


def peer(node, args):
    # Keep ROS log messages out of the binary-safe SSH protocol.
    pipe = os.fdopen(os.dup(1), 'wb', buffering=0)
    os.dup2(2, 1)
    with pipe, mission_stack(node, args) as stack:
        exchange(node, pipe, stack, args.sim_battery)


def camera_readers_ready(node):
    """Both B nodes subscribe after model warm-up. Do not start the writer before then."""
    for topic, name in (('/camera/image_raw', 'perception_node'),
                        ('/cctv/image_raw', 'cctv_perception_node')):
        if not any(x.node_name == name for x in node.get_subscriptions_info_by_topic(topic)):
            return False
    return True


def exchange(node, pipe, stack, battery):
    lines = Lines(sys.stdin.buffer)
    outputs = dict(INPUT)
    outputs.update({k + '/compressed': CompressedImage for k in INPUT if INPUT[k] is Image})
    recent = {}

    def record(k, m):
        recent[k] = time.monotonic(), m

    node.create_subscription(Twist, SAFE, lambda m: record(SAFE, m), 1)
    node.create_subscription(UInt8, REASON, lambda m: record(REASON, m), 1)
    start = time.monotonic()
    while (time.monotonic() - start < 2 or len(recent) < 2
           or (stack is not None and not camera_readers_ready(node))):
        if (stack and stack.poll() is not None) or time.monotonic() - start > 20:
            raise RuntimeError('safety or camera readers not ready')
        rclpy.spin_once(node, timeout_sec=.05)
    graph(node, outputs, battery)
    if any(node.count_publishers(k) for k in outputs):
        raise RuntimeError('simulation input already published')
    pubs = {k: node.create_publisher(cls, k, 1) for k, cls in outputs.items()}
    send(pipe, {'ready': 1}, time.monotonic() + FAST)
    seq = 0
    samples = Samples()
    while rclpy.ok():
        if stack and stack.poll() is not None:
            raise RuntimeError('simulation stack exited')
        raw = lines.read(8 << 20, time.monotonic() + (SLOW if seq else 30))
        if not raw:
            return
        arrived = time.monotonic()
        packet = json.loads(raw)
        seq += 1
        if type(packet['seq']) is not int or packet['seq'] != seq:
            raise ValueError('out-of-order input')
        batch = {}
        for k, data in packet['samples'].items():
            messages = decode(k, data)
            samples.add(k, messages[k])
            batch.update(messages)
        samples.pending.clear()
        decoded = time.monotonic()
        graph(node, pubs, battery)
        if samples.missing(time.monotonic()):
            raise RuntimeError('expired simulation inputs')
        # ROS executors need the original clock before observations, even when
        # PC callbacks arrived in reverse order. Never retimestamp images.
        for k in INPUT:
            if k in batch:
                pubs[k].publish(batch[k])
        for k in ('/cctv/image_raw/compressed', '/camera/image_raw/compressed'):
            if k in batch and pubs[k].get_subscription_count():
                pubs[k].publish(batch[k])
        published_at = time.monotonic()
        # Drain depth-1 subscriptions and wait for a NEW safety cycle after this batch.
        for _ in range(2):
            rclpy.spin_once(node, timeout_sec=0.)
        recent.clear()
        deadline = time.monotonic() + FAST
        while len(recent) < 2:
            if time.monotonic() >= deadline:
                raise TimeoutError('missing safety cycle')
            rclpy.spin_once(node, timeout_sec=.01)
        msg = recent[SAFE][1]
        send(pipe, dict(seq=seq, safe=[msg.linear.x, msg.linear.y, msg.angular.z],
                        reason=recent[REASON][1].data, rx_ns=samples.stamps,
                        peer_ms=[round(1000 * dt, 2) for dt in (
                            decoded - arrived, published_at - decoded,
                            time.monotonic() - published_at)]), deadline)


@contextmanager
def sensors(topics=INPUT):
    from ament_index_python.packages import get_package_prefix
    exe = Path(get_package_prefix('ros_gz_bridge'))/'lib/ros_gz_bridge/parameter_bridge'
    with tempfile.TemporaryDirectory() as tmp:
        config = Path(tmp)/'inputs.yaml'
        config.write_text(yaml.safe_dump(inputs(topics)))
        with subprocess.Popen([str(exe), '--ros-args', '-p', 'config_file:=' + str(config),
                               '-r', '__node:=c_gz_sensors']) as bridge:
            try:
                yield bridge
            finally:
                if bridge.poll() is None:
                    bridge.send_signal(signal.SIGINT)


def sync_profile(detour, driver=None):
    if driver not in (None, 'mock', 'lifted'):
        raise ValueError('unknown HIL driver')
    if detour and driver:
        raise ValueError('separate detour and driver trials')
    if detour or driver:
        from sync_plan import TRIAL_LEASE
        return TRIAL_LEASE, {'ready': 'detour-1' if detour else driver+'-1',
                           'lease_ms': round(TRIAL_LEASE*1000)}
    return FAST, {'ready': 'sync-1'}


def pc(node, command, duration, *, sync=False, detour=False, driver=None):
    if (detour or driver) and not sync:
        raise ValueError('simulation profile requires sync')
    lease, expected = sync_profile(detour, driver)
    if driver:
        # PC only, never imported on the Pi. A missing module or failed check stops the trial.
        import sync_resources
        sync_resources.check(sync_resources.snapshot())
    from gz.transport13 import Node
    if not os.getenv('GZ_PARTITION') or os.getenv('GZ_IP') != '127.0.0.1':
        raise ValueError('select the local Gazebo partition explicitly')
    config = yaml.safe_load((ROOT/'src/raspbot_bringup/config/safety.yaml').read_text())
    p = config['safety_monitor']['ros__parameters']
    limits = p['max_linear'], p['max_linear'], p['max_angular']
    gz = Node()
    topics = SYNC_INPUT if sync else INPUT
    if sync:
        from hil_receiver import LIMIT
        limits = tuple(map(min, limits, LIMIT))
    clock = raw_clock if sync else time.monotonic
    samples = Samples(topics, clock)
    for k, cls in topics.items():
        node.create_subscription(cls, PREFIX+k, lambda m, name=k: samples.add(name, m),
                                 1 if cls is Image else qos_profile_sensor_data)
    with sensors(topics) as bridge:
        until = clock() + 30
        while samples.missing(clock()) or not gz.topic_info('/cmd_vel')[1]:
            if bridge.poll() is not None or clock() > until:
                raise RuntimeError('check virtual chassis and sensors: ' +
                                   str(samples.missing(clock())))
            rclpy.spin_once(node, timeout_sec=.05)
        pubs, subs = gz.topic_info('/cmd_vel')
        if pubs or len(subs) != 1:
            raise RuntimeError(f'expected one chassis and no controller: {len(subs)}, {len(pubs)}')
        proc = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        try:
            lines = Lines(proc.stdout, clock)
            until = clock() + 30
            while not lines.pending() and clock() < until:
                rclpy.spin_once(node, timeout_sec=.01)
            hello = lines.read(1024, until)
            if not hello or json.loads(hello) != (expected if sync else {'ready': 1}):
                raise ValueError('peer not ready')
            # 통합 진단: 정지 감시는 lease(FAST), 새 명령 수용은 RESPONSE 까지. Sync 는 기존 그대로.
            with writer(node, sync, lease, None if sync else RESPONSE) as output:
                run(node, samples, proc, lines, limits, duration, output, gz, sync=sync, detour=detour, driver=driver)
        finally:
            proc.stdin.close()
            # EOF lets the peer close only the launch it owns.
            try:
                status = proc.wait(timeout=15)
            except subprocess.TimeoutExpired as exc:
                raise TimeoutError(f'peer shutdown unconfirmed, local PID {proc.pid}') from exc
            finally:
                proc.stdout.close()
            if status and sys.exc_info()[0] is None:
                raise RuntimeError(f'peer exited with status {status}')


@contextmanager
def writer(node, sync=False, lease=FAST, limit=None):
    clock = raw_clock if sync else time.monotonic
    path = Path(__file__).with_name('gazebo_sink.py')
    extra = ['--raw'] if sync else [] if limit is None else [str(limit)]
    with subprocess.Popen([sys.executable, str(path), str(lease)] + extra, start_new_session=True,
                          stdin=subprocess.PIPE, stdout=subprocess.PIPE) as sink:
        try:
            lines = Lines(sink.stdout, clock)
            until = clock() + 8
            while not lines.pending() and clock() < until:
                rclpy.spin_once(node, timeout_sec=.002)
            if lines.read(128, until) != b'ready\n':
                raise RuntimeError('Gazebo writer not ready')
            yield sink.stdin
        finally:
            sink.stdin.close()
            status = sink.wait(timeout=6)
            if status and sys.exc_info()[0] is None:
                raise RuntimeError(f'Gazebo writer exited with status {status}')


def run(node, samples, proc, lines, limits, duration, output, gz, sync=False, detour=False, driver=None):
    lease, _ = sync_profile(sync and detour, driver if sync else None)
    if not sync:
        lease = RESPONSE
    lease_ms = round(lease*1000)
    clock = raw_clock if sync else time.monotonic
    transmit = (lambda pipe, msg, end: send(pipe, msg, end, clock)) if sync else send
    before_start = time.monotonic()
    start = clock()
    if sync:
        print(f'sync clock_basis=CLOCK_MONOTONIC_RAW lease_ms={lease_ms}', file=sys.stderr, flush=True)
    deadline = start + lease
    # 응답 기한만 늘린다. 통합 진단의 시계·odom 대기는 전과 같이 FAST 안에 끝나야 한다.
    stall = deadline if sync else start + FAST
    seq = 0
    while rclpy.ok() and clock() - start < duration:
        while '/clock' not in samples.pending or '/odom' not in samples.pending:
            rclpy.spin_once(node, timeout_sec=.005)
            if clock() >= stall:
                raise TimeoutError('clock/odom stalled')
        if samples.missing(clock()):
            raise RuntimeError('stale ' + str(samples.missing(clock())))
        seq += 1
        sent_ns = samples.stamps.copy()
        before_sent = time.monotonic()
        sent_at = clock()
        batch = samples.pack()
        packet = dict(seq=seq, packed=sync_payload(batch)) if sync else dict(seq=seq, samples=batch)
        transmit(proc.stdin, packet, deadline)
        sent_done = clock()
        while not lines.pending() and clock() < deadline:
            rclpy.spin_once(node, timeout_sec=.002)
        try:
            raw = lines.read(4096 if sync else 1024, deadline)
        except TimeoutError as exc:
            raise TimeoutError(f'Pi response seq={seq} deadline exceeded, '
                               f'pack+write={(sent_done-sent_at)*1000:.1f}ms') from exc
        if not raw:
            raise EOFError('simulation peer disconnected')
        reply = json.loads(raw)
        received = clock()
        before_received = time.monotonic()
        elapsed_ms = round((received - sent_at) * 1000, 2)
        v = velocity(reply, seq, limits)
        if reply.get('rx_ns') != sent_ns:
            raise ValueError('peer sample timestamps differ')
        missing = samples.missing(clock())
        if missing:
            raise RuntimeError(f'stale inputs {missing}')
        if seq == 1 and any(v):
            raise RuntimeError('start at rest')
        writers, readers = gz.topic_info('/cmd_vel')
        if len(writers) != 1 or len(readers) != 1:
            raise RuntimeError('virtual chassis link changed')
        now = clock()
        if now >= deadline:
            raise TimeoutError('late safety response')
        extra = dict(lease_ms=lease_ms, watchdog_ms=round(FAST*1000))
        if sync:
            if reply['sync'].get('a_mode') != driver:
                raise ValueError('driver profile mismatch')
            extra = dict(reply['sync'], lease_ms=lease_ms, clock_basis='CLOCK_MONOTONIC_RAW',
                         elapsed_raw_s=received-start, elapsed_before_s=before_received-before_start,
                         rtt_before_ms=round((before_received-before_sent)*1000, 2))
            if extra['done'] and any(v):
                raise RuntimeError('nonzero terminal velocity')
        transmit(output, [deadline, *v], deadline)
        deadline = now + lease
        stall = deadline if sync else now + FAST
        print(json.dumps(dict(seq=seq, clock_ns=sent_ns['/clock'], safe=v,
                              reason=reply['reason'], rtt_ms=elapsed_ms, rx_ns=reply['rx_ns'],
                              pack_write_ms=round((sent_done - sent_at)*1000, 2),
                              peer_ms=reply.get('peer_ms'),
                              wall_ns=time.time_ns(), **extra)), flush=True)
        if sync and extra['done']:
            if extra['fault']:
                raise RuntimeError(extra['fault'])
            return
    if sync:
        raise TimeoutError('incomplete sync trial')


def interrupted(*_):
    raise SystemExit(1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('side', choices=('pc', 'peer'))
    parser.add_argument('--sim-domain', type=int, required=True)
    parser.add_argument('--seconds', type=float)
    parser.add_argument('--stack', nargs=2, metavar=('GAZEBO_MISSION', 'B_RECOGNITION'))
    parser.add_argument('--sim-battery', action='store_true')
    dashboard = parser.add_mutually_exclusive_group()
    dashboard.add_argument('--ctm2-port', type=int)
    dashboard.add_argument('--no-d', action='store_true', help='no D command or telemetry listeners')
    parser.add_argument('--peer', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    check_env(os.environ, args.sim_domain)
    if args.side == 'pc' and args.stack:
        parser.error('only the peer can start the mission stack')
    if (args.no_d or args.sim_battery or args.ctm2_port is not None) and not args.stack:
        parser.error('battery and telemetry require --stack')
    if args.side == 'pc' and (not args.peer or not args.seconds or
                             not math.isfinite(args.seconds) or args.seconds <= 0):
        parser.error('pc requires --seconds and --peer COMMAND ...')
    signal.signal(signal.SIGHUP, interrupted)
    rclpy.init(args=[])
    node = rclpy.create_node('c_gz_' + args.side)
    try:
        if args.side == 'pc':
            pc(node, args.peer, args.seconds)
        else:
            peer(node, args)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
