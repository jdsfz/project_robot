#!/usr/bin/env python3
"""
Gazebo 고정 CCTV의 사람 검출·착용 판정·지면 위치 평가 (B 12-21, DEC-011).

collect: 작업자 4명을 방 안 빈 곳에 무작위로 옮기며 /cctv/image_raw를 저장한다.
detect:  저장한 영상에 B 인식을 돌려 실제 작업자와 짝지은 samples.json을 만든다.
report:  samples.json의 박스로 위치를 계산해 오차를 낸다 (perception_cctv.yaml 값).

    ros2 launch raspbot_bringup sim.launch.py gz_flags:="-r -s --headless-rendering"
    python3 tools/gazebo_eval/cctv_eval.py collect --out DIR --rounds 40 --seed 1
    python3 tools/gazebo_eval/cctv_eval.py detect --out DIR      # rfdetr 환경
    python3 tools/gazebo_eval/cctv_eval.py report DIR [DIR ...]

작업자를 옮길 뿐 월드 파일은 바꾸지 않으며 collect가 끝나면 원래 자리로 되돌린다.
"""

import argparse
import json
import math
from pathlib import Path
import random
import sys
import time

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'simulation' / 'examples' / 'classroom'))
sys.path.insert(0, str(REPO / 'tools' / 'gazebo_eval'))
import make_classroom as world  # noqa: E402

CONFIG = REPO / 'src' / 'robot_perception' / 'config' / 'perception_cctv.yaml'
# 작업자 키 (안전모 포함 대략값, 짝짓기용)
HEIGHT = {'Standing person/3': 1.9, 'Casual female/4': 1.68}


def obstacles():
    """작업자를 놓지 않는 바닥 사각형 (x1, y1, x2, y2)."""
    half_w, half_d = world.ROOM_W / 2, world.ROOM_D / 2
    boxes = []
    for row, widths in enumerate(world.LAYOUT):
        y = world.FIRST_ROW_Y - row * world.ROW_GAP
        for x, w in zip(world.COL_X, widths):
            if w:
                boxes.append((x - w / 2, y - world.RACK_D / 2,
                              x + w / 2, y + world.RACK_D / 2))
    z = world.DANGER_ZONE
    boxes.append((-half_w, half_d - z['d'], -half_w + z['w'], half_d))
    for p in world.PILLAR_ZONES:
        y1, y2 = ((half_d - p['d'], half_d) if p['wall'] == 'front'
                  else (-half_d, -half_d + p['d']))
        boxes.append((half_w - p['w'], y1, half_w, y2))
    return boxes


def free_point(rng, taken, clearance=0.22):
    half_w, half_d = world.ROOM_W / 2 - 0.3, world.ROOM_D / 2 - 0.3
    boxes = obstacles()
    while True:
        x, y = rng.uniform(-half_w, half_w), rng.uniform(-half_d, half_d)
        if any(a - clearance < x < c + clearance
               and b - clearance < y < d + clearance for a, b, c, d in boxes):
            continue
        if all(math.hypot(x - u, y - v) > 0.8 for u, v in taken):
            return x, y


def collect(args):
    import position_eval as pe
    import rclpy
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image
    import tf2_ros
    from robot_perception import ground_projection as gp

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('cctv_eval', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=True)])
    last = {}
    node.create_subscription(Image, '/cctv/image_raw',
                             lambda m: last.__setitem__('image', m), 1)
    node.create_subscription(CameraInfo, '/cctv/camera_info',
                             lambda m: last.__setitem__('info', m), 10)
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, node)

    def fresh(count=4):
        """옮긴 뒤 새로 찍힌 영상이 count장 올 때까지 (밀린 옛 영상은 버림)."""
        time.sleep(0.5)
        last.pop('image', None)
        stamps, end = set(), time.time() + 60
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.2)
            m = last.get('image')
            if m is not None:
                stamps.add((m.header.stamp.sec, m.header.stamp.nanosec))
            if len(stamps) >= count and 'info' in last:
                return last['image']
        raise RuntimeError('no /cctv frames')

    rng = random.Random(args.seed)
    workers = world.WORKERS
    truth = []
    try:
        fresh()
        for i in range(args.rounds):
            poses = {}
            for w in workers:
                x, y = free_point(rng, [p[:2] for p in poses.values()])
                poses[w['name']] = (x, y, rng.uniform(-math.pi, math.pi))
            for name, p in poses.items():
                pe.set_pose(name, *p)
            m = fresh()
            np.save(out / f'{i:03d}.npy', np.frombuffer(m.data, np.uint8)
                    .reshape(m.height, m.width, 3))
            truth.append(poses)
            print('round', i, flush=True)
        tf = buf.lookup_transform('map', m.header.frame_id, Time())
        t, q = tf.transform.translation, tf.transform.rotation
        info = last['info']
        meta = {
            'transform': gp.transform_matrix(
                (t.x, t.y, t.z), (q.x, q.y, q.z, q.w)).tolist(),
            'camera': [info.width, info.height, info.k[0], info.k[4],
                       info.k[2], info.k[5]],
            'seed': args.seed, 'truth': truth}
        (out / 'meta.json').write_text(json.dumps(meta))
    finally:
        for w in workers:
            pe.set_pose(w['name'], w['x'], w['y'], w['yaw'])
        node.destroy_node()
        rclpy.try_shutdown()


def project(t, cam, p):
    """map 점 → 픽셀. 카메라 뒤면 None."""
    q = t[:3, :3].T @ (np.asarray(p) - t[:3, 3])
    if q[2] <= 0.1:
        return None
    return cam[4] + cam[2] * q[0] / q[2], cam[5] + cam[3] * q[1] / q[2]


def detect(args):
    from robot_perception.association import STATE_NAMES
    from robot_perception.ppe_pipeline import PipelineConfig, PpePipeline

    out = Path(args.out)
    meta = json.loads((out / 'meta.json').read_text())
    t, cam = np.array(meta['transform']), meta['camera']
    by_name = {w['name']: w for w in world.WORKERS}
    pipe = PpePipeline(PipelineConfig.from_yaml(
        str(REPO / 'src/robot_perception/config/perception.yaml')))
    samples, extra = [], 0
    for i, poses in enumerate(meta['truth']):
        people = pipe.process(np.load(out / f'{i:03d}.npy').copy())[0].people
        pairs = []
        for name, (x, y, _) in poses.items():
            top = project(t, cam, (x, y, HEIGHT[by_name[name]['model']]))
            for j, p in enumerate(people):
                b = p.person.box
                if top and b[0] - 10 <= top[0] <= b[2] + 10:
                    d = math.dist(top, ((b[0] + b[2]) / 2, b[1]))
                    if d < 45:
                        pairs.append((d, name, j))
        match = {}
        for _, name, j in sorted(pairs):
            if name not in match and j not in match.values():
                match[name] = j
        for name, (x, y, _) in poses.items():
            top = project(t, cam, (x, y, HEIGHT[by_name[name]['model']]))
            s = {'round': i, 'worker': name, 'x': x, 'y': y,
                 'head_in_view': bool(top and 0 <= top[0] < cam[0]
                                      and 0 <= top[1] < cam[1]),
                 'truth': 'WORN' if by_name[name]['helmet'] else 'NOT_WORN',
                 'box': None, 'state': None}
            if name in match:
                p = people[match[name]]
                s['box'] = [float(v) for v in p.person.box]
                s['state'] = STATE_NAMES[p.helmet.state]
            samples.append(s)
        extra += len(people) - len(match)
    (out / 'samples.json').write_text(json.dumps(
        {'transform': meta['transform'], 'camera': cam,
         'extra_boxes': extra, 'samples': samples}))
    print(f'{len(samples)} samples, extra boxes {extra}')


def stats(errors):
    e = sorted(errors)
    if not e:
        return 'n=0'
    return (f'n={len(e)} med={e[len(e) // 2]:.2f} p90={e[int(len(e) * .9)]:.2f}'
            f' max={e[-1]:.2f} >1m={sum(v > 1 for v in e)}')


def report(args):
    import yaml
    from robot_perception import ground_projection as gp

    params = yaml.safe_load(CONFIG.read_text())
    cfg = gp.PositionConfig(
        **params['cctv_perception_node']['ros__parameters']['position'])
    samples, extra = [], 0
    for d in args.dirs:
        data = json.loads((Path(d) / 'samples.json').read_text())
        t, c = np.array(data['transform']), data['camera']
        cam = gp.CameraModel(int(c[0]), int(c[1]), *c[2:6])
        extra += data['extra_boxes']
        for s in data['samples']:
            if s['box'] is not None:
                s['pos'] = gp.estimate(s['box'], cam, t, cfg)
            samples.append(s)
    view = [s for s in samples if s['head_in_view']]
    det = [s for s in samples if s['box'] is not None]
    print(f'samples={len(samples)} head_in_view={len(view)} '
          f'detected={len(det)} extra_boxes={extra}')
    print('helmet correct=%d unknown=%d wrong=%d' % (
        sum(s['state'] == s['truth'] for s in det),
        sum(s['state'] == 'UNKNOWN' for s in det),
        sum(s['state'] not in (s['truth'], 'UNKNOWN') for s in det)))
    valid = [s for s in det if s['pos'].valid]
    print('position valid', stats(
        [math.dist((s['pos'].x, s['pos'].y), (s['x'], s['y']))
         for s in valid]))
    reasons = {}
    for s in det:
        if not s['pos'].valid:
            reasons[s['pos'].reason] = reasons.get(s['pos'].reason, 0) + 1
    print('invalid', reasons)


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest='cmd', required=True)
    c = sub.add_parser('collect')
    c.add_argument('--out', required=True)
    c.add_argument('--rounds', type=int, default=40)
    c.add_argument('--seed', type=int, default=1)
    sub.add_parser('detect').add_argument('--out', required=True)
    sub.add_parser('report').add_argument('dirs', nargs='+')
    args = ap.parse_args()
    {'collect': collect, 'detect': detect, 'report': report}[args.cmd](args)


if __name__ == '__main__':
    main()
