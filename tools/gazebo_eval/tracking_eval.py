#!/usr/bin/env python3
"""
Gazebo에서 움직이는 작업자의 추적 확인 (B 12-21, T-B-13·S-07·08).

작업자를 정해진 경로로 옮기며(gz set_pose, 걷는 동작 없이 미끄러짐) CCTV와
로봇 카메라의 B 관측을 저장하고, 실제 위치를 영상에 투영해 짝지어 track_id
유지, 검출 끊김, 착용 확정을 센다. 월드 파일은 바꾸지 않는다.

    ros2 launch raspbot_bringup sim.launch.py gz_flags:="-r -s --headless-rendering"
    ros2 launch robot_perception cctv_perception.launch.py     # rfdetr 환경
    ros2 launch robot_perception perception.launch.py          # rfdetr 환경
    python3 tools/gazebo_eval/tracking_eval.py run --out DIR
    python3 tools/gazebo_eval/tracking_eval.py report DIR
"""

import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'tools' / 'gazebo_eval'))
from cctv_eval import HEIGHT, project, world  # noqa: E402

W1, W2, W3, W4 = (w['name'] for w in world.WORKERS)
OUTSIDE = (-8.0, -8.0)            # 벽 밖 (두 카메라에서 안 보임)
ROBOT_AT = (-1.6, 2.9, 0.0)       # 앞쪽 공간에서 +x를 봄
SPEEDS = [0.7, 1.4]               # m/s
# 시나리오: 이름, {작업자: 경유점}. 경유점 None은 그 시간(초) 동안 화면 밖
SCENARIOS = [
    ('front_across', {W1: [(-1.5, 2.9), (3.0, 2.9)]}),
    ('between_desks', {W2: [(-3.8, -0.33), (3.8, -0.33)]}),
    ('aisle_far', {W4: [(1.22, -3.3), (1.22, 3.3)]}),
    ('cross_front', {W1: [(-1.5, 2.6), (3.0, 2.6)],
                     W2: [(3.0, 3.3), (-1.5, 3.3)]}),
    ('cross_desks', {W3: [(-3.0, -1.45), (3.0, -1.45)],
                     W4: [(3.0, -1.75), (-3.0, -1.75)]}),
    ('robot_lateral', {W2: [(1.0, 2.0), (1.0, 3.7), (1.0, 2.0)]}),
    ('robot_cross', {W1: [(0.6, 2.0), (0.6, 3.7)],
                     W2: [(1.5, 3.7), (1.5, 2.0)]}),
    ('robot_depth', {W4: [(3.0, 2.9), (0.0, 2.9), (3.0, 2.9)]}),
]


def position(path, speed, t):
    """경로 위 t초 뒤 (x, y, 진행 방향). 끝나면 마지막 점."""
    for a, b in zip(path, path[1:]):
        d = math.dist(a, b)
        heading = math.atan2(b[1] - a[1], b[0] - a[0])
        if t <= d / speed:
            k = t * speed / d
            return a[0] + k * (b[0] - a[0]), a[1] + k * (b[1] - a[1]), heading
        t -= d / speed
    return path[-1][0], path[-1][1], heading


def duration(paths, speed):
    return max(sum(math.dist(a, b) for a, b in zip(p, p[1:]))
               for p in paths.values()) / speed


def run(args):
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.pose_pb2 import Pose
    from gz.transport13 import Node as GzNode
    import position_eval as pe
    from project_robot_interfaces.msg import TargetObservationArray
    import rclpy
    from rclpy.time import Time
    from robot_perception import ground_projection as gp
    from sensor_msgs.msg import CameraInfo
    import tf2_ros

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('tracking_eval', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=True)])
    records, info = [], {}

    def on_obs(cam, m):
        records.append({
            'cam': cam, 'session': m.session_id, 'status': m.source_status,
            'stamp': m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
            'obs': [{
                'id': o.track_id, 'state': o.track_state,
                'helmet': o.helmet.state, 'confirmed': o.helmet.confirmed_state,
                'box': [o.bbox.x_offset, o.bbox.y_offset,
                        o.bbox.x_offset + o.bbox.width,
                        o.bbox.y_offset + o.bbox.height],
            } for o in m.observations]})

    for cam, topic, info_topic in (
            ('cctv', '/perception/cctv/observations', '/cctv/camera_info'),
            ('robot', '/perception/observations', '/camera/camera_info')):
        node.create_subscription(TargetObservationArray, topic,
                                 lambda m, c=cam: on_obs(c, m), 50)
        node.create_subscription(
            CameraInfo, info_topic,
            lambda m, c=cam: info.__setitem__(c, m), 1)
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, node)
    gz = GzNode()

    def move(name, x, y, yaw):
        req = Pose()
        req.name = name
        req.position.x, req.position.y = x, y
        req.orientation.z, req.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        gz.request(f'/world/{world_name}/set_pose', req, Pose, Boolean, 1000)

    def now():
        return node.get_clock().now().nanoseconds * 1e-9

    def wait(sec):
        while now() == 0.0 or len(info) < 2:   # /clock과 보정 정보를 먼저 받는다
            rclpy.spin_once(node, timeout_sec=0.05)
        end = now() + sec
        while now() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

    def matrix(tf):
        t, q = tf.transform.translation, tf.transform.rotation
        return gp.transform_matrix((t.x, t.y, t.z), (q.x, q.y, q.z, q.w))

    world_name = pe.WORLD
    segments = []
    try:
        pe.set_pose('raspbot', *ROBOT_AT, z=0.01)
        for name in (W1, W2, W3, W4):
            move(name, *OUTSIDE, 0.0)
        wait(8.0)
        rx, ry, ryaw = pe.model_pose('raspbot')
        base = np.eye(4)
        base[:2, :2] = [[math.cos(ryaw), -math.sin(ryaw)],
                        [math.sin(ryaw), math.cos(ryaw)]]
        base[:2, 3] = rx, ry
        transforms = {
            'cctv': matrix(buf.lookup_transform(
                'map', 'cctv_optical_frame', Time())),
            'robot': base @ matrix(buf.lookup_transform(
                'base_link', 'camera_optical_frame', Time()))}
        cameras = {c: [m.width, m.height, m.k[0], m.k[4], m.k[2], m.k[5]]
                   for c, m in info.items()}
        for speed in SPEEDS:
            for scenario, paths in SCENARIOS:
                for name, p in paths.items():
                    x, y, h = position(p, speed, 0.0)
                    move(name, x, y, h + math.pi / 2)
                wait(0.3)
                start = now()
                # 처음 3초는 서 있다가(착용 확정) 걷고, 끝에서 2초 섬
                total = 3.0 + duration(paths, speed) + 2.0
                while now() - start < total:
                    t = max(now() - start - 3.0, 0.0)
                    for name, p in paths.items():
                        x, y, h = position(p, speed, t)
                        move(name, x, y, h + math.pi / 2)
                    rclpy.spin_once(node, timeout_sec=0.03)
                segments.append({'scenario': scenario, 'speed': speed,
                                 'start': start, 'end': now()})
                print(scenario, speed, flush=True)
                for name in paths:
                    move(name, *OUTSIDE, 0.0)
                wait(5.5)
    finally:
        for w in world.WORKERS:
            move(w['name'], w['x'], w['y'], w['yaw'])
        pe.set_pose('raspbot', world.ROBOT['x'], world.ROBOT['y'],
                    world.ROBOT['yaw'], z=0.01)
        (out / 'record.json').write_text(json.dumps({
            'segments': segments, 'records': records,
            'transforms': {k: v.tolist() for k, v in transforms.items()},
            'cameras': cameras}))
        node.destroy_node()
        rclpy.try_shutdown()


def match(boxes, truths):
    """박스 위 가운데와 투영한 머리 위 끝이 가까운 것부터 짝짓는다."""
    pairs = sorted(
        (math.dist(top, ((b[0] + b[2]) / 2, b[1])), name, j)
        for name, top in truths.items() for j, b in enumerate(boxes)
        if b[0] - 15 <= top[0] <= b[2] + 15)
    out = {}
    for d, name, j in pairs:
        if d < 55 and name not in out and j not in out.values():
            out[name] = j
    return out


def report(args):
    data = json.loads((Path(args.dir) / 'record.json').read_text())
    paths_of = dict(SCENARIOS)
    models = {w['name']: w for w in world.WORKERS}
    total = {}
    for seg in data['segments']:
        paths = paths_of[seg['scenario']]
        cams = ['cctv'] + (['robot'] if seg['scenario'].startswith('robot')
                           else [])
        for cam in cams:
            t_mat = np.array(data['transforms'][cam])
            c = data['cameras'][cam]
            rec = [r for r in data['records'] if r['cam'] == cam
                   and seg['start'] + 0.3 <= r['stamp'] <= seg['end']]
            stat = {n: {'view': 0, 'hit': 0, 'ids': [], 'gap': 0.0,
                        'last': None, 'ok': 0, 'wrong': 0, 'unk': 0}
                    for n in paths}
            for r in rec:
                t = r['stamp'] - seg['start'] - 3.0
                truths = {}
                for name, p in paths.items():
                    x, y, _ = position(p, seg['speed'], max(t, 0.0))
                    h = HEIGHT[models[name]['model']]
                    top = project(t_mat, c, (x, y, h))
                    mid = project(t_mat, c, (x, y, h * 0.6))
                    if top and mid and all(
                            5 < u < c[0] - 5 and 0 <= v < c[1]
                            for u, v in (top, mid)):
                        truths[name] = top
                live = [o for o in r['obs'] if o['state'] == 1]
                found = match([o['box'] for o in live], truths)
                # 두 사람이 영상에서 겹치는 순간은 짝을 믿을 수 없어 ID를 안 센다
                tops = list(truths.values())
                overlap = len(tops) == 2 and abs(tops[0][0] - tops[1][0]) < 35 \
                    and abs(tops[0][1] - tops[1][1]) < 60
                for name in truths:
                    s = stat[name]
                    s['view'] += 1
                    if name not in found:
                        continue
                    o = live[found[name]]
                    s['hit'] += 1
                    if s['last'] is not None:
                        s['gap'] = max(s['gap'], r['stamp'] - s['last'])
                    s['last'] = r['stamp']
                    if not overlap and (not s['ids'] or s['ids'][-1] != o['id']):
                        s['ids'].append(o['id'])
                    want = 1 if models[name]['helmet'] else 2
                    key = ('unk' if o['confirmed'] == 0 else
                           'ok' if o['confirmed'] == want else 'wrong')
                    s[key] += 1
                    if key == 'wrong' and args.verbose:
                        print(f"  wrong {seg['speed']} {name[:7]} id={o['id']} "
                              f"t={t:.1f}s confirmed={o['confirmed']} "
                              f"frame={o['helmet']} overlap={overlap} "
                              f"gap_x={abs(tops[0][0] - tops[-1][0]):.0f}px")
            sessions = len({r['session'] for r in rec})
            bad = sum(r['status'] != 1 for r in rec)
            for name, s in stat.items():
                print(f"{seg['speed']} {seg['scenario']:14s} {cam:5s} "
                      f"{name[:7]} seen={s['hit']}/{s['view']} "
                      f"ids={s['ids']} gap={s['gap']:.1f}s "
                      f"confirmed ok/unk/wrong={s['ok']}/{s['unk']}/{s['wrong']}"
                      + (f' sessions={sessions} bad={bad}'
                         if sessions > 1 or bad else ''))
                a = total.setdefault((cam, seg['speed']), [0] * 7)
                for i, v in enumerate((
                        s['view'], s['hit'], max(len(s['ids']) - 1, 0),
                        s['ok'], s['unk'], s['wrong'], 1)):
                    a[i] += v
    for (cam, speed), a in sorted(total.items()):
        print(f'TOTAL {cam} {speed}: view={a[0]} seen={a[1]} id_switch={a[2]} '
              f'ok={a[3]} unk={a[4]} wrong={a[5]} tracks={a[6]}')


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest='cmd', required=True)
    sub.add_parser('run').add_argument('--out', required=True)
    r = sub.add_parser('report')
    r.add_argument('dir')
    r.add_argument('--verbose', action='store_true', help='틀린 확정을 한 줄씩 출력')
    args = ap.parse_args()
    {'run': run, 'report': report}[args.cmd](args)


if __name__ == '__main__':
    main()
