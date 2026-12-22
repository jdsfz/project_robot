#!/usr/bin/env python3
"""
Gazebo 가림·저해상도 장면에서 B의 판정 확인 (B 12-22, T-B-02·03·12).

작업자를 시간표대로 옮기며(gz set_pose, 걷는 동작 없이 미끄러짐) 로봇 카메라와 CCTV의 B
관측을 저장하고, 실제 위치를 영상에 투영해 짝지어 판정 상태·사유(`reason`)·확정을 센다.
월드 파일은 바꾸지 않고 끝나면 작업자를 원래 자리로 되돌린다.

장면:
- robot_*: 로봇 카메라(높이 0.11 m) 앞에 작업자 W2(미착용)가 서 있고 뒤에서 W1(착용)이
  지나가거나 선다. 로봇 카메라는 낮아서 사람이 사람을 완전히 가린다.
- cctv_*: CCTV(높이 2.5 m)는 위에서 봐서 머리가 잘 안 가려진다. 앞사람 뒤, 기계 설비 뒤.
- lowres_*: CCTV에서 통로를 따라 멀어지는 5곳(머리 약 10~17 px)에 W1이 선다.

    ros2 launch raspbot_bringup sim.launch.py gz_flags:="-r -s --headless-rendering"
    ros2 launch robot_perception perception.launch.py                # 로봇 카메라
    ros2 run robot_perception perception_node --ros-args \
        -r __node:=cctv_perception_node --params-file \
        src/robot_perception/config/perception_cctv.yaml \
        -p use_sim_time:=true -p recognition.association.min_head_px:=12.0
    python3 tools/gazebo_eval/occlusion_eval.py run --out DIR
    python3 tools/gazebo_eval/occlusion_eval.py report DIR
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
from tracking_eval import match, OUTSIDE, ROBOT_AT  # noqa: E402

W1, W2 = (w['name'] for w in world.WORKERS[:2])   # W1 착용, W2 미착용
W3, W4 = (w['name'] for w in world.WORKERS[2:])
CCTV_POS = (-4.0, -3.65)
HEAD_W = 0.16                                      # 머리 폭 가정 (m), 머리 px 추정용
PX_HEIGHT = {w['name']: w for w in world.WORKERS}
# 시간표: [(초, x, y), ...] 사이는 직선으로 움직이고 마지막 점 이후는 그 자리에 선다
AISLE = [(1.22, y) for y in (-3.3, -1.5, 0.3, 2.1, 3.5)]
RAY = (-1.2, 1.8)                                  # CCTV 시선 위의 뒷사람 자리
_d = math.hypot(RAY[0] - CCTV_POS[0], RAY[1] - CCTV_POS[1])
_u = ((RAY[0] - CCTV_POS[0]) / _d, (RAY[1] - CCTV_POS[1]) / _d)
FRONT = (RAY[0] - 1.0 * _u[0], RAY[1] - 1.0 * _u[1])  # 시선 위 1 m 앞
SCENARIOS = [
    # (이름, 카메라, {작업자: 시간표}, 길이 초)
    ('robot_pass_behind', 'robot', {
        W2: [(0, 0.8, 2.9)],
        W1: [(0, 2.4, 2.2), (3, 2.4, 3.8)]}, 5.0),
    ('robot_hidden_2s', 'robot', {
        W2: [(0, 0.8, 2.9)],
        W1: [(0, 2.4, 2.2), (2, 2.4, 2.9), (4, 2.4, 2.9), (6, 2.4, 3.8)]}, 7.0),
    ('robot_hidden_6s', 'robot', {
        W2: [(0, 0.8, 2.9)],
        W1: [(0, 2.4, 2.2), (2, 2.4, 2.9), (8, 2.4, 2.9), (10, 2.4, 3.8)]}, 11.0),
    ('robot_half_behind', 'robot', {
        W2: [(0, 0.8, 2.9)],
        W1: [(0, 2.4, 3.15)]}, 6.0),
    ('cctv_behind_worker', 'cctv', {
        W2: [(0, FRONT[0], FRONT[1])],
        W1: [(0, RAY[0], RAY[1])]}, 6.0),
    ('cctv_behind_machine', 'cctv', {
        W1: [(0, -2.9, 3.65)]}, 6.0),
    ('lowres_aisle', 'cctv', {
        W1: [t for i, (x, y) in enumerate(AISLE)
             for t in ((i * 6.0, x, y), (i * 6.0 + 5.9, x, y))]}, 6.0 * len(AISLE)),
]


def at(timeline, t):
    """시간표에서 t초의 (x, y)."""
    if t <= timeline[0][0]:
        return timeline[0][1], timeline[0][2]
    for (t0, x0, y0), (t1, x1, y1) in zip(timeline, timeline[1:]):
        if t <= t1:
            k = (t - t0) / (t1 - t0) if t1 > t0 else 1.0
            return x0 + k * (x1 - x0), y0 + k * (y1 - y0)
    return timeline[-1][1], timeline[-1][2]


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
    node = rclpy.create_node('occlusion_eval', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=True)])
    records, info = [], {}

    def on_obs(cam, m):
        records.append({
            'cam': cam, 'session': m.session_id, 'status': m.source_status,
            'stamp': m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
            'obs': [{
                'id': o.track_id, 'state': o.track_state,
                'helmet': o.helmet.state, 'reason': o.helmet.reason,
                'confirmed': o.helmet.confirmed_state,
                'valid': o.position_valid,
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

    def move(name, x, y, yaw=0.0):
        req = Pose()
        req.name = name
        req.position.x, req.position.y = x, y
        req.orientation.z, req.orientation.w = (math.sin(yaw / 2),
                                                math.cos(yaw / 2))
        gz.request(f'/world/{pe.WORLD}/set_pose', req, Pose, Boolean, 1000)

    def now():
        return node.get_clock().now().nanoseconds * 1e-9

    def wait(sec):
        while now() == 0.0 or len(info) < 2:
            rclpy.spin_once(node, timeout_sec=0.05)
        end = now() + sec
        while now() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

    def matrix(tf):
        t, q = tf.transform.translation, tf.transform.rotation
        return gp.transform_matrix((t.x, t.y, t.z), (q.x, q.y, q.z, q.w))

    segments, transforms, cameras = [], {}, {}
    try:
        pe.set_pose('raspbot', *ROBOT_AT, z=0.01)
        for w in world.WORKERS:
            move(w['name'], *OUTSIDE)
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
        for name, cam, actors, length in SCENARIOS:
            for w, tl in actors.items():
                move(w, tl[0][1], tl[0][2])
            wait(0.3)
            start = now()
            total = 3.0 + length + 2.0   # 3초 서 있다가 시간표대로, 끝에서 2초
            while now() - start < total:
                t = max(now() - start - 3.0, 0.0)
                for w, tl in actors.items():
                    move(w, *at(tl, t))
                rclpy.spin_once(node, timeout_sec=0.03)
            segments.append({'scenario': name, 'cam': cam, 'start': start,
                             'end': now()})
            print(name, flush=True)
            for w in actors:
                move(w, *OUTSIDE)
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


def report(args):
    data = json.loads((Path(args.dir) / 'record.json').read_text())
    sc = {n: (cam, actors, length) for n, cam, actors, length in SCENARIOS}
    for seg in data['segments']:
        cam, actors, _ = sc[seg['scenario']]
        t_mat = np.array(data['transforms'][cam])
        c = data['cameras'][cam]
        rec = [r for r in data['records'] if r['cam'] == cam
               and seg['start'] + 0.3 <= r['stamp'] <= seg['end']]
        print(f"\n== {seg['scenario']} ({cam}, 관측 {len(rec)}건)")
        # 프레임별 W1 짝과 상태
        timeline = []
        for r in rec:
            t = r['stamp'] - seg['start'] - 3.0
            truths = {}
            for name, tl in actors.items():
                x, y = at(tl, max(t, 0.0))
                h = HEIGHT[PX_HEIGHT[name]['model']]
                top = project(t_mat, c, (x, y, h))
                mid = project(t_mat, c, (x, y, h * 0.6))
                depth = None
                if top and mid and all(5 < u < c[0] - 5 and 0 <= v < c[1]
                                       for u, v in (top, mid)):
                    truths[name] = top
                    q = t_mat[:3, :3].T @ (np.array([x, y, h]) - t_mat[:3, 3])
                    depth = q[2]
                if name == W1:
                    w1_depth = depth
                    w1_xy = (x, y)
            live = [o for o in r['obs'] if o['state'] == 1]
            found = match([o['box'] for o in live], truths)
            lost = [o for o in r['obs'] if o['state'] == 2]
            row = {'t': t, 'in_view': W1 in truths, 'xy': w1_xy,
                   'depth': w1_depth if W1 in truths else None,
                   'tracked': W1 in found, 'lost_tracks': len(lost)}
            if W1 in found:
                o = live[found[W1]]
                row.update(id=o['id'], helmet=o['helmet'], reason=o['reason'],
                           confirmed=o['confirmed'], valid=o['valid'])
            timeline.append(row)
        view = [x for x in timeline if x['in_view']]
        hit = [x for x in view if x['tracked']]
        ids = []
        for x in hit:
            if not ids or ids[-1] != x['id']:
                ids.append(x['id'])
        reasons = {}
        for x in hit:
            key = ({0: 'UNKNOWN', 1: 'WORN', 2: 'NOT_WORN'}[x['helmet']]
                   + (f":{x['reason']}" if x['reason'] else ''))
            reasons[key] = reasons.get(key, 0) + 1
        wrong = sum(1 for x in hit if x['confirmed'] == 2)   # W1은 착용
        ok = sum(1 for x in hit if x['confirmed'] == 1)
        print(f"  W1 화면 안 {len(view)}프레임 중 짝 {len(hit)}, track_id {ids}")
        print(f'  프레임 판정 {reasons}')
        print(f'  확정 WORN {ok} / UNKNOWN {len(hit) - ok - wrong} / '
              f'NOT_WORN(틀림) {wrong}')
        # 끊긴 구간 (짝이 없는 연속 프레임) 길이
        gaps, run_start = [], None
        for x in view:
            if not x['tracked'] and run_start is None:
                run_start = x['t']
            if x['tracked'] and run_start is not None:
                gaps.append(x['t'] - run_start)
                run_start = None
        if run_start is not None:
            gaps.append(view[-1]['t'] - run_start)
        if gaps:
            print(f'  놓친 구간(초) {[round(g, 1) for g in gaps]}')
        if seg['scenario'].startswith('lowres'):
            by_pos = {}
            for x in view:
                by_pos.setdefault(tuple(round(v, 1) for v in x['xy']),
                                  []).append(x)
            for xy, rows in by_pos.items():
                rows = [x for x in rows if x['depth']]
                if not rows:
                    continue
                depth = sum(x['depth'] for x in rows) / len(rows)
                px = c[2] * HEAD_W / depth
                got = [x for x in rows if x['tracked']]
                kinds = {}
                for x in got:
                    key = ({0: 'UNKNOWN', 1: 'WORN', 2: 'NOT_WORN'}
                           [x['helmet']]
                           + (f":{x['reason']}" if x['reason'] else ''))
                    kinds[key] = kinds.get(key, 0) + 1
                print(f'  자리 {xy} 깊이 {depth:.1f} m 머리 약 {px:.0f} px '
                      f'짝 {len(got)}/{len(rows)} {kinds}')


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest='cmd', required=True)
    sub.add_parser('run').add_argument('--out', required=True)
    sub.add_parser('report').add_argument('dir')
    args = ap.parse_args()
    {'run': run, 'report': report}[args.cmd](args)


if __name__ == '__main__':
    main()
