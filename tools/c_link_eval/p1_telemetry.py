#!/usr/bin/env python3
"""
Gazebo 전용: CTM1 직접·CTM2 중계 텔레메트리를 실제 ROS 로 확인한다. C 임의, 다른 파트 미합의.

    python3 tools/c_link_eval/p0_stack.py <새 폴더>/live      # 먼저, 다른 터미널
    python3 tools/c_link_eval/p1_telemetry.py --gazebo         # 결과 JSON 은 stdout, 통과면 0

스택과 같은 격리 환경(LOCALHOST, GZ_IP=127.0.0.1, GZ_PARTITION, ROS_DOMAIN_ID)에서 install 을 source 하고
돌린다. telemetry_server 를 CTM1·CTM2 로 하나씩 띄워 loopback 으로 받고 끝나면 그 둘만 끝낸다.

제어는 내지 않는다: 소켓에 아무것도 보내지 않으므로 비상 정지(종류 9)는 시험하지 않는다. 비상 정지 쪽은
정지 사유(종류 5) 수신과, 시험 중 /safety/estop 발행 0건만 본다.
Gazebo 에는 압축 CCTV 토픽이 없어, 발행자가 없으면 이 도구가 /cctv/image_raw 를 JPEG 으로 바꿔
/cctv/image_raw/compressed 에 낸다 (JSON 의 cctv_adapter 로 표시. 실물 카메라 경로 확인이 아니다).
"""
import argparse
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import threading
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src' / 'robot_mission'))

from robot_mission import telemetry_wire as wire  # noqa: E402,I100
from robot_mission.onboard_control import ros_local_only  # noqa: E402

REQUIRED = {1: wire.KINDS, 2: wire.KINDS + wire.SHARED_KINDS}
RAW, COMPRESSED = '/cctv/image_raw', '/cctv/image_raw/compressed'


def isolated(environ):
    return (ros_local_only(environ) and environ.get('GZ_IP') == '127.0.0.1'
            and bool(environ.get('GZ_PARTITION')) and environ.get('ROS_DOMAIN_ID', '0') != '0')


def inspect(kind, msg):
    """Return (problem or '', short facts) of one decoded message."""
    if kind in (wire.KIND_IMAGE, wire.KIND_CCTV_IMAGE):
        data = bytes(msg.data)
        return ('' if data[:2] == b'\xff\xd8' else 'not a JPEG'), {'bytes': len(data)}
    if kind == wire.KIND_MAP:
        width, height = msg.info.width, msg.info.height
        good = width > 0 and height > 0 and len(msg.data) == width * height
        return ('' if good else 'map size mismatch'), {'width': width, 'height': height}
    if kind in (wire.KIND_OBSERVATIONS, wire.KIND_CCTV_OBSERVATIONS):
        cctv = kind == wire.KIND_CCTV_OBSERVATIONS
        good = bool(msg.camera_id) and (not cctv or msg.camera_id.startswith('cctv'))
        return ('' if good else f'camera_id {msg.camera_id!r}'), {
            'camera_id': msg.camera_id, 'count': len(msg.observations)}
    if kind == wire.KIND_STOP_REASON:
        return '', {'value': int(msg.data)}
    return '', {}


def collect(sock, version, decode, seconds, clock=time.monotonic):
    """Read packets until every required kind arrived (and 2 s passed) or time is up."""
    stats = {'counts': {}, 'facts': {}, 'problems': [], 'error': ''}
    start = clock()
    try:
        while clock() - start < seconds:
            if version == 1:
                (kind, payload), robot = wire.recv_packet(sock), 1
            else:
                kind, payload, robot = wire.recv_v2(sock)
            if kind == wire.KIND_HEARTBEAT:
                continue
            name = wire.KIND_NAMES_V2[kind]
            stats['counts'][name] = stats['counts'].get(name, 0) + 1
            expected = wire.ROBOT_SHARED if kind in wire.SHARED_KINDS else 1
            problem, facts = inspect(kind, decode(kind, payload))
            if robot != expected:
                problem = problem or f'robot code {robot}'
            stats['facts'][name] = facts
            if problem and f'{name}: {problem}' not in stats['problems']:
                stats['problems'].append(f'{name}: {problem}')
            if clock() - start >= 2 and not missing(version, stats):
                break
    except (OSError, EOFError, ValueError) as error:
        stats['error'] = f'{type(error).__name__}: {error}'
    return stats


def missing(version, stats):
    return [wire.KIND_NAMES_V2[k] for k in REQUIRED[version]
            if not stats['counts'].get(wire.KIND_NAMES_V2[k])]


def judge(results, estop_messages):
    """Build the report of both links from their stats."""
    links = {}
    for version, stats in results.items():
        lost = missing(version, stats)
        links[f'ctm{version}'] = dict(stats, missing=lost,
                                      passed=not lost and not stats['problems'])
    return {'passed': set(results) == {1, 2} and estop_messages == 0
            and all(v['passed'] for v in links.values()),
            'links': links,
            'estop': {'command_sent': False, 'tested': 'stop_reason receive only',
                      'safety_estop_messages': estop_messages}}


def free_port():
    with socket.socket() as probe:
        probe.bind((wire.BIND_HOST, 0))
        return probe.getsockname()[1]


def connect(port, proc, seconds=20):
    end = time.monotonic() + seconds
    while True:
        if proc.poll() is not None:
            raise RuntimeError(f'telemetry_server exited with {proc.returncode}')
        try:
            sock = socket.create_connection((wire.BIND_HOST, port), timeout=1)
            sock.settimeout(8)
            return sock
        except OSError:
            if time.monotonic() >= end:
                raise RuntimeError(f'telemetry_server not listening on {port}')
            time.sleep(0.2)


def stop(proc):
    """Stop a server this tool started."""
    for sig in (signal.SIGINT, signal.SIGKILL):
        if proc.poll() is None:
            proc.send_signal(sig)
            try:
                proc.wait(5)
            except subprocess.TimeoutExpired:
                pass


def run(seconds):
    """Start both servers against the running stack and return the report."""
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.serialization import deserialize_message
    from robot_mission.telemetry_image import JpegEncoder
    from robot_mission.telemetry_server import compressed_from
    from sensor_msgs.msg import CompressedImage, Image
    from std_msgs.msg import Bool

    def decode(kind, payload):
        return deserialize_message(payload, wire.msg_type(kind))

    rclpy.init(args=[])
    node = rclpy.create_node('p1_telemetry_check')
    procs, socks, results, estops = [], [], {}, []
    try:
        end = time.monotonic() + 3
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        if 'raspbot_driver' in node.get_node_names():
            raise RuntimeError('real motor driver is visible')
        if not node.get_publishers_info_by_topic('/clock'):
            raise RuntimeError('no /clock: the Gazebo stack is not running')
        node.create_subscription(Bool, '/safety/estop', estops.append, 10)
        direct = {}
        def observe(kind, msg):
            problem, facts = inspect(kind, msg)
            if not problem:
                direct[str(kind)] = facts

        # CTM1 does not transport shared data. Verify the ROS subscriptions separately.
        for kind, topic in [(wire.KIND_MAP, '/map'), (wire.KIND_CCTV_IMAGE, COMPRESSED),
                            (wire.KIND_CCTV_OBSERVATIONS, '/perception/cctv/observations')]:
            qos = (QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
                   if kind == wire.KIND_MAP else qos_profile_sensor_data)
            node.create_subscription(wire.msg_type(kind), topic,
                                     lambda m, k=kind: observe(k, m), qos)
        adapter = not node.get_publishers_info_by_topic(COMPRESSED)
        if adapter:
            out = node.create_publisher(CompressedImage, COMPRESSED, qos_profile_sensor_data)
            encoder = JpegEncoder(jpeg_quality=80)
            due = [0.0]

            def relay(msg):
                if time.monotonic() >= due[0]:
                    due[0] = time.monotonic() + 0.2
                    out.publish(compressed_from(msg, encoder.encode(msg)))

            node.create_subscription(Image, RAW, relay, qos_profile_sensor_data)
        threads = []
        for version in (1, 2):
            port = free_port()
            env = dict(os.environ, **{wire.PORT_ENV: str(port), wire.VERSION_ENV: str(version),
                                      wire.ROBOTS_ENV: 'r1'})
            procs.append(subprocess.Popen(
                [sys.executable, '-m', 'robot_mission.telemetry_server', '--ros-args',
                 '-p', 'use_sim_time:=true', '-r', f'__node:=p1_telemetry_ctm{version}'],
                env=env, stdout=sys.stderr, stderr=sys.stderr))
            socks.append(connect(port, procs[-1]))
            threads.append(threading.Thread(
                target=lambda s=socks[-1], v=version: results.update(
                    {v: collect(s, v, decode, seconds)}), daemon=True))
            threads[-1].start()
        while any(t.is_alive() for t in threads):
            rclpy.spin_once(node, timeout_sec=0.05)
        report = dict(judge(results, len(estops)), cctv_adapter=adapter)
        report['direct_ros'] = {topic: direct.get(str(kind)) for kind, topic in (
            (wire.KIND_MAP, '/map'), (wire.KIND_CCTV_IMAGE, COMPRESSED),
            (wire.KIND_CCTV_OBSERVATIONS, '/perception/cctv/observations'))}
        report['passed'] = report['passed'] and all(report['direct_ros'].values())
        return report
    finally:
        for sock in socks:
            sock.close()
        for proc in procs:
            stop(proc)
        node.destroy_node()
        rclpy.try_shutdown()


def main(argv=None):
    parser = argparse.ArgumentParser(description='Check CTM1 and CTM2 telemetry in Gazebo.')
    parser.add_argument('--gazebo', action='store_true', help='required: Gazebo only')
    parser.add_argument('--seconds', type=float, default=30.0, help='receive limit per link')
    args = parser.parse_args(argv)
    if not args.gazebo or not isolated(os.environ):
        parser.error('needs --gazebo and isolated localhost ROS and Gazebo (see the header)')
    try:
        report = run(args.seconds)
    except Exception as error:  # noqa: B902 - always one JSON answer
        report = {'passed': False, 'error': f'{type(error).__name__}: {error}'}
    print(json.dumps(report, ensure_ascii=False))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
