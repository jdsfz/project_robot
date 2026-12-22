#!/usr/bin/env python3
"""
Gazebo에서 작업자가 위험구역을 드나들 때 B의 경계 이벤트 확인 (B 12-22, T-B-08·VIS-08).

작업자 한 명을 경로로 옮기며(gz set_pose, 걷는 동작 없이 미끄러짐) CCTV 관측의
zone_event·zone_id를 저장하고, 실제 위치와 구역 경계의 거리(밖 +, 안 −)를 같이 기록해
이벤트가 경계에서 얼마나 떨어진 때 났는지 본다. 구역은 config/zones_classroom.yaml(B 임시).
B는 위치 허용 오차(CCTV 1.0 m)만큼 경계를 넓혀 "안"으로 보므로 ENTERED는 경계 밖
최대 약 1 m에서 나는 것이 정상이다.

    ros2 launch raspbot_bringup sim.launch.py gz_flags:="-r -s --headless-rendering"
    ros2 launch robot_perception cctv_perception.launch.py \
        zones_file:=src/robot_perception/config/zones_classroom.yaml
    python3 tools/gazebo_eval/zone_eval.py run --out DIR
    python3 tools/gazebo_eval/zone_eval.py report DIR
"""

import argparse
import json
import math
from pathlib import Path
import sys

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'tools' / 'gazebo_eval'))
sys.path.insert(0, str(REPO / 'src' / 'robot_perception'))
from cctv_eval import world  # noqa: E402
from robot_perception import zones as zn  # noqa: E402

ZONES = REPO / 'src' / 'robot_perception' / 'config' / 'zones_classroom.yaml'
WORKER = world.WORKERS[0]['name']          # 안전모 착용 작업자
OUTSIDE = (-8.0, -8.0)
SPEED = 0.7
SCENARIOS = [
    # y=2.1은 기계 설비(y 2.425~)와 기둥(y 2.575~) 앞이라 가리지 않음 (y=2.9는 통과해 버림)
    ('cross_danger', [(0.4, 2.1), (-3.2, 2.1), (0.4, 2.1)]),
    ('cross_pillar', [(1.6, 2.1), (3.7, 2.1), (1.6, 2.1)]),
    ('skim_near', [(-0.8, 1.5), (-3.5, 1.5)]),     # 경계에서 0.375 m 밖
    ('skim_far', [(-0.8, 0.7), (-3.5, 0.7)]),      # 경계에서 1.175 m 밖
]


def position(path, t):
    for a, b in zip(path, path[1:]):
        d = math.dist(a, b)
        if t <= d / SPEED:
            k = t * SPEED / d
            return (a[0] + k * (b[0] - a[0]), a[1] + k * (b[1] - a[1]),
                    math.atan2(b[1] - a[1], b[0] - a[0]))
        t -= d / SPEED
    return path[-1][0], path[-1][1], 0.0


def length(path):
    return sum(math.dist(a, b) for a, b in zip(path, path[1:]))


def signed_distance(zone_list, point):
    """가장 가까운 구역까지 거리 (밖 +, 안 −)와 그 구역 이름."""
    best = (math.inf, '')
    for z in zone_list:
        d = zn.distance_to_boundary(point, z.points)
        d = -d if zn.point_in_polygon(point, z.points) else d
        if abs(d) < abs(best[0]):
            best = (d, z.zone_id)
    return best


def run(args):
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.pose_pb2 import Pose
    from gz.transport13 import Node as GzNode
    import position_eval as pe
    from project_robot_interfaces.msg import TargetObservationArray
    import rclpy

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('zone_eval', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=True)])
    records = []

    def on_obs(m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        for o in m.observations:
            records.append({
                't': t, 'status': m.source_status, 'id': o.track_id,
                'state': o.track_state, 'valid': o.position_valid,
                'x': o.position.x, 'y': o.position.y,
                'event': o.zone_event, 'zone': o.zone_id})

    node.create_subscription(
        TargetObservationArray, '/perception/cctv/observations', on_obs, 50)
    gz = GzNode()

    def move(name, x, y, yaw):
        req = Pose()
        req.name = name
        req.position.x, req.position.y = x, y
        req.orientation.z, req.orientation.w = (math.sin(yaw / 2),
                                                math.cos(yaw / 2))
        gz.request(f'/world/{pe.WORLD}/set_pose', req, Pose, Boolean, 1000)

    def now():
        return node.get_clock().now().nanoseconds * 1e-9

    def wait(sec):
        while now() == 0.0:
            rclpy.spin_once(node, timeout_sec=0.05)
        end = now() + sec
        while now() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

    segments = []
    try:
        for w in world.WORKERS:
            move(w['name'], *OUTSIDE, 0.0)
        wait(6.0)
        for name, path in SCENARIOS:
            x, y, h = position(path, 0.0)
            move(WORKER, x, y, h + math.pi / 2)
            wait(0.3)
            start = now()
            total = 3.0 + length(path) / SPEED + 2.0   # 3초 서 있다 걷고 2초 섬
            while now() - start < total:
                t = max(now() - start - 3.0, 0.0)
                x, y, h = position(path, t)
                move(WORKER, x, y, h + math.pi / 2)
                rclpy.spin_once(node, timeout_sec=0.03)
            segments.append({'scenario': name, 'start': start, 'end': now(),
                             'path': path})
            print(name, flush=True)
            move(WORKER, *OUTSIDE, 0.0)
            wait(5.5)
    finally:
        for w in world.WORKERS:
            move(w['name'], w['x'], w['y'], w['yaw'])
        (out / 'record.json').write_text(json.dumps(
            {'segments': segments, 'records': records}))
        node.destroy_node()
        rclpy.try_shutdown()


def report(args):
    data = json.loads((Path(args.dir) / 'record.json').read_text())
    _, zone_list = zn.load_zones(ZONES)
    names = {0: 'NONE', 1: 'ENTERED', 2: 'INSIDE', 3: 'EXITED'}
    for seg in data['segments']:
        path = [tuple(p) for p in seg['path']]
        rows = [r for r in data['records']
                if seg['start'] - 0.5 <= r['t'] <= seg['end']
                and r['state'] == 1 and r['valid']]
        print(f"\n== {seg['scenario']} (유효 위치 관측 {len(rows)}건)")
        events, last = [], 0
        for r in rows:
            tt = max(r['t'] - seg['start'] - 3.0, 0.0)  # 서 있는 3초 동안은 시작점
            tx, ty, _ = position(path, tt)
            d, zid = signed_distance(zone_list, (tx, ty))
            if r['event'] in (1, 3) or (r['event'] != last):
                events.append((r['t'] - seg['start'], r['id'],
                               names[r['event']], r['zone'], d, zid))
            last = r['event']
        for t, tid, ev, zone, d, zid in events:
            print(f'  t={t:5.2f} s  id{tid}  {ev:8s} {zone or "-":12s} '
                  f'실제 경계거리 {d:+.2f} m ({zid})')
        if not events:
            print('  (이벤트 없음)')
        ids = {r['id'] for r in rows}
        print(f'  track_id {sorted(ids)}')


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest='cmd', required=True)
    r = sub.add_parser('run')
    r.add_argument('--out', required=True)
    r.set_defaults(fn=run)
    p = sub.add_parser('report')
    p.add_argument('dir')
    p.set_defaults(fn=report)
    args = ap.parse_args()
    args.fn(args)


if __name__ == '__main__':
    main()
