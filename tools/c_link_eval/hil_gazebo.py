"""Classroom HIL rehearsal. Only publish motion in the isolated Gazebo domain."""
import argparse
import json
import os
from pathlib import Path
import select
import shlex
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, OccupancyGrid
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import Bool, UInt8
import yaml

from hil_gate import Gate
from hil_receiver import LEASE
from robot_mission.onboard_control import ros_local_only


def seconds(t):
    return t.sec + t.nanosec * 1e-9


def vector(t):
    return t.linear.x, t.linear.y, t.angular.z


def receiver(host, a_input):
    cfg = yaml.safe_load(Path('src/raspbot_bringup/config/raspbot.yaml').read_text())
    params = cfg['raspbot_driver']['ros__parameters']
    geometry = json.dumps([params[k] for k in ('wheel_radius', 'half_wheelbase', 'half_track')])
    script = Path(__file__).with_name('hil_receiver.py')
    cmd = [sys.executable, '-u', str(script), geometry]
    if host:
        code = script.read_text()
        prefix = ''
        options = ['--pi']
        if a_input:
            code = script.with_name('hil_a.py').read_text() + '\n' + code
            prefix = ('source /opt/ros/jazzy/setup.bash && '
                      'export ROS_DOMAIN_ID=219 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST && '
                      'export RCUTILS_LOGGING_USE_STDOUT=0 && ')
            options.extend(['--a-input', '--' + a_input])
        cmd = ['ssh', '-T', '-oBatchMode=yes', '-oStrictHostKeyChecking=yes',
               '-oUpdateHostKeys=no', '-oConnectTimeout=7', '--', host,
               prefix + shlex.join(['python3', '-u', '-c', code, geometry, *options])]
    return subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)


def save_map(out, m):
    i = m.info
    pixels = bytes(205 if v < 0 else 0 if v >= 65 else 254 if v <= 25 else 205
                   for v in m.data)
    rows = [pixels[j:j+i.width] for j in range(0, len(pixels), i.width)]
    (out/'map.pgm').write_bytes(f'P5\n{i.width} {i.height}\n255\n'.encode() + b''.join(rows[::-1]))
    p = i.origin.position
    (out/'map.yaml').write_text(yaml.safe_dump(dict(
        image='map.pgm', resolution=i.resolution, origin=[p.x, p.y, 0.0],
        negate=0, occupied_thresh=.65, free_thresh=.25, mode='trinary')))


def run(node, args):
    gate = Gate()
    latest = {}
    counts = {}
    out = args.out
    pub = node.create_publisher(Twist, '/cmd_vel', 1)
    estop = node.create_publisher(Bool, '/safety/estop', 1)

    def receive(name, m):
        now = time.monotonic()
        counts[name] = counts.get(name, 0) + 1
        if name == 'safe':
            gate.safe = vector(m)
        if name == 'reason':
            gate.reason = m.data
        if name == 'odom':
            gate.odom = vector(m.twist.twist)
        if name == 'map' and (m.header.frame_id != 'map' or 0 not in m.data or 100 not in m.data):
            return
        if name == 'image' and (m.encoding != 'rgb8' or len(m.data) != m.width*m.height*3
                                or m.header.frame_id != 'cctv_optical_frame'):
            return
        if name == 'info' and not (m.k[0] > 0 and m.k[4] > 0):
            return
        stamp = m.clock if name == 'clock' else getattr(getattr(m, 'header', None), 'stamp', None)
        gate.update(name, now, seconds(stamp) if stamp is not None else None)
        latest[name] = m

    topics = [('clock', Clock, 'clock'), ('odom', Odometry, 'odom'),
              ('safe', Twist, 'cmd_vel_safe'), ('reason', UInt8, 'safety/stop_reason'),
              ('image', Image, 'cctv/image_raw'), ('info', CameraInfo, 'cctv/camera_info'),
              ('map', OccupancyGrid, 'map'), ('scan', LaserScan, 'scan')]
    for key, typ, topic in topics:
        node.create_subscription(typ, '/' + topic, lambda m, k=key: receive(k, m), 1)

    def spin(dt):
        end = time.monotonic() + dt
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=max(0., end-time.monotonic()))

    def isolated():
        return (node.count_publishers('/cmd_vel_safe') == 1
                and node.count_publishers('/cmd_vel') == 1
                and node.count_subscribers('/cmd_vel') == 1
                and node.count_publishers('/odom') == 1
                and 'raspbot_driver' not in node.get_node_names())

    start = time.monotonic()
    while len(gate.seen) < len(topics) or gate.rate == 0 or not isolated():
        if time.monotonic()-start > 40:
            raise RuntimeError((counts, gate.seen.keys(), node.get_node_names()))
        spin(.1)
    print('ready', counts, latest['info'].header.frame_id, flush=True)
    origin = latest['odom'].pose.pose.position.x
    history = []
    with receiver(args.pi, args.a_input) as proc, (out/'trace.jsonl').open('w') as log:
        start = time.monotonic()
        seq = 0
        phase = 'ready'
        since = start
        try:
            while True:
                if not select.select([proc.stdout], [], [], 12 if seq == 0 else 2)[0]:
                    raise TimeoutError('receiver')
                line = proc.stdout.readline()
                if not line:
                    raise RuntimeError('receiver closed')
                reply, wheels, temp = json.loads(line)
                if reply != seq:
                    raise RuntimeError(('sequence', reply, seq))
                spin(.035)
                now = time.monotonic()
                x = latest['odom'].pose.pose.position.x - origin
                if now-start > 35 or not isolated():
                    raise RuntimeError('timeout or graph changed')
                im, info = latest['image'], latest['info']
                if (im.width, im.height, im.header.frame_id) != (info.width, info.height, info.header.frame_id):
                    raise RuntimeError('CCTV mismatch')
                if seq == 0:
                    start = since = now
                if seq and now - last_sent >= LEASE:
                    raise TimeoutError('sender missed deadline')
                last_sent = now
                if seq and gate.stale(now):
                    raise RuntimeError(gate.stale(now))
                if phase == 'ready' and now-since > .6:
                    if any(gate.safe) or max(map(abs, gate.odom)) > .002 or gate.reason:
                        raise RuntimeError('not stationary')
                    phase, since = 'forward', now
                if phase == 'forward' and x >= .24:
                    phase, since = 'stop', now
                if phase == 'stop' and now-since > 1.2:
                    phase, since = 'turn', now
                if phase == 'turn' and now-since > 1.6:
                    phase, since = 'estop', now
                cmd = Twist()
                if phase == 'forward':
                    cmd.linear.x = .06
                if phase in ('turn', 'estop'):
                    cmd.angular.z = .2
                if phase == 'estop':
                    estop.publish(Bool(data=True))
                target = gate.target(now, phase in ('forward', 'turn'))
                if gate.fault and (phase != 'estop' or gate.fault != 'safety_2'):
                    raise RuntimeError(gate.fault)
                pub.publish(cmd)  # keep Gazebo turn demand during estop to test A suppression
                proc.stdin.write((json.dumps([seq, *target])+'\n').encode())
                row = dict(t=round(now-start, 4), phase=phase, x=x, sim=gate.stamps['clock'],
                           odom=gate.odom, safe=gate.safe, reason=gate.reason, target=target,
                           previous_wheels=wheels, temp=temp, fault=gate.fault)
                history.append(row)
                log.write(json.dumps(row)+'\n')
                seq += 1
                if phase == 'estop' and now-since > 2.5:
                    if not select.select([proc.stdout], [], [], 1)[0]:
                        raise TimeoutError('final response')
                    ack, final, _ = json.loads(proc.stdout.readline())
                    if ack != seq or any(final):
                        raise RuntimeError('missing zero acknowledgement')
                    break
        finally:
            pub.publish(Twist())
            if proc.poll() is None:
                try:
                    proc.stdin.write(b'quit\n')
                except BrokenPipeError:
                    pass
                try:
                    proc.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    proc.kill()
    save_map(out, latest['map'])
    (out/'cctv.ppm').write_bytes(f'P6\n{im.width} {im.height}\n255\n'.encode()+bytes(im.data))
    (out/'camera.json').write_text(json.dumps(dict(frame=info.header.frame_id, k=list(info.k))))
    checks = {'forward': any(min(r['previous_wheels']) > 0 for r in history if r['phase']=='forward'),
              'turn': any(r['previous_wheels'][0] < 0 < r['previous_wheels'][2]
                          for r in history if r['phase']=='turn'),
              'estop': gate.fault == 'safety_2', 'receiver': proc.returncode == 0}
    distance = sum(a['target'][0] * (b['t'] - a['t']) for a, b in zip(history, history[1:]))
    checks['distance'] = .24 <= x <= .27 and abs(distance-x) <= .015
    for name in ('stop', 'estop'):
        rows = [r for r in history if r['phase'] == name]
        held = [r for r in rows if r['t'] > rows[0]['t']+.5]
        checks[name+'_held'] = len(held) >= 4 and all(
            not any(r['previous_wheels']) and not any(r['safe']) and not any(r['target'])
            and max(map(abs, r['odom'])) < .002 and r['reason'] == (2 if name == 'estop' else 0)
            for r in held)
    summary = dict(checks=checks, counts=counts, x=x, target_m=distance, frames=[im.width, im.height],
                   map=[latest['map'].info.width, latest['map'].info.height],
                   pi=bool(args.pi), a_input=args.a_input, peak_temp=max((r['temp'] or 0 for r in history)) or None)
    print(summary, flush=True)
    (out/'summary.json').write_text(json.dumps(summary, indent=2))
    if not all(checks.values()):
        raise SystemExit(1)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('out', type=Path)
    parser.add_argument('--pi', help='SSH destination for motorless wheel calculation')
    parser.add_argument('--a-input', choices=['mock', 'lifted'],
                        help='explicitly enable Pi /hil/cmd_vel to separately started A safety monitor')
    args = parser.parse_args()
    if args.a_input and not args.pi:
        parser.error('--a-input requires --pi')
    if not (ros_local_only(os.environ) and os.getenv('ROS_DOMAIN_ID') == '218'
            and os.getenv('GZ_IP') == '127.0.0.1' and os.getenv('GZ_PARTITION', '').startswith('hil_')):
        sys.exit('use hil_stack.sh')
    rclpy.init(args=[])
    try:
        run(rclpy.create_node('c_hil_probe'), args)
    finally:
        rclpy.try_shutdown()
