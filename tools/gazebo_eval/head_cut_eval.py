#!/usr/bin/env python3
"""
로봇 카메라 가까이에서 머리가 화면 위로 잘릴 때의 판정 확인 (B 12-22, A·C 요청 P0).

로봇을 고정하고 작업자(W2 미착용, W1 착용)를 로봇 앞 거리 d에 세워 거리마다 B 관측을
모은다. 머리가 잘리는 거리에서 미착용자가 WORN으로 확정되는지 본다.
같은 시험을 `recognition.association.top_edge_px:=-1.0`(위 끝 검사 끔 = 수정 전)과
기본값(수정 후)으로 한 번씩 돌려 견준다.

    ros2 launch raspbot_bringup sim.launch.py gz_flags:="-r -s --headless-rendering"
    ros2 run robot_perception perception_node --ros-args --params-file \
        src/robot_perception/config/perception.yaml -p use_sim_time:=true \
        [-p recognition.association.top_edge_px:=-1.0]
    python3 tools/gazebo_eval/head_cut_eval.py run --out FILE
    python3 tools/gazebo_eval/head_cut_eval.py report FILE...
"""

import argparse
import json
import math
from pathlib import Path
import sys

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'tools' / 'gazebo_eval'))
from cctv_eval import world  # noqa: E402
from tracking_eval import OUTSIDE, ROBOT_AT  # noqa: E402

W1, W2 = (w['name'] for w in world.WORKERS[:2])   # W1 착용, W2 미착용
DISTANCES = [3.0, 2.5, 2.0, 1.6, 1.3, 1.1, 0.9, 0.7]
HOLD = 2.5                                         # 거리마다 서 있는 시간 (초)
STATE = {0: 'UNKNOWN', 1: 'WORN', 2: 'NOT_WORN'}


def run(args):
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.pose_pb2 import Pose
    from gz.transport13 import Node as GzNode
    import position_eval as pe
    from project_robot_interfaces.msg import TargetObservationArray
    import rclpy

    rclpy.init()
    node = rclpy.create_node('head_cut_eval', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=True)])
    records = []

    def on_obs(m):
        records.append({
            'stamp': m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
            'obs': [{'state': o.track_state, 'helmet': o.helmet.state,
                     'reason': o.helmet.reason,
                     'confirmed': o.helmet.confirmed_state,
                     'box': [o.bbox.x_offset, o.bbox.y_offset,
                             o.bbox.x_offset + o.bbox.width,
                             o.bbox.y_offset + o.bbox.height]}
                    for o in m.observations]})

    node.create_subscription(TargetObservationArray,
                             '/perception/observations', on_obs, 50)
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
        while now() == 0.0:
            rclpy.spin_once(node, timeout_sec=0.05)
        end = now() + sec
        while now() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

    segments = []
    try:
        pe.set_pose('raspbot', *ROBOT_AT, z=0.01)
        for w in world.WORKERS:
            move(w['name'], *OUTSIDE)
        wait(8.0)
        for who in (W2, W1):
            for d in DISTANCES:
                move(who, ROBOT_AT[0] + d, ROBOT_AT[1], math.pi)  # 로봇을 봄
                wait(0.5)
                start = now()
                wait(HOLD)
                segments.append({'who': who, 'd': d, 'start': start,
                                 'end': now()})
                print(who, d, flush=True)
            move(who, *OUTSIDE)
            wait(3.0)
    finally:
        for w in world.WORKERS:
            move(w['name'], w['x'], w['y'], w['yaw'])
        pe.set_pose('raspbot', world.ROBOT['x'], world.ROBOT['y'],
                    world.ROBOT['yaw'], z=0.01)
        Path(args.out).write_text(json.dumps(
            {'segments': segments, 'records': records}))
        node.destroy_node()
        rclpy.try_shutdown()


def report(args):
    for path in args.files:
        data = json.loads(Path(path).read_text())
        print(f'\n=== {path}')
        for seg in data['segments']:
            rows = [o for r in data['records']
                    if seg['start'] + 0.3 <= r['stamp'] <= seg['end']
                    for o in r['obs'] if o['state'] == 1]
            kinds = {}
            for o in rows:
                key = STATE[o['helmet']] + (f":{o['reason']}"
                                            if o['reason'] else '')
                kinds[key] = kinds.get(key, 0) + 1
            conf = {}
            for o in rows:
                conf[STATE[o['confirmed']]] = conf.get(
                    STATE[o['confirmed']], 0) + 1
            top = [o['box'][1] for o in rows]
            tops = f'{min(top):.0f}~{max(top):.0f}' if top else '-'
            who = 'W2 미착용' if seg['who'] == W2 else 'W1 착용  '
            print(f"{who} {seg['d']:.1f} m 프레임 {len(rows):2d} 사람 박스 위 y "
                  f'{tops:>8} 판정 {kinds} 확정 {conf}')


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest='cmd', required=True)
    sub.add_parser('run').add_argument('--out', required=True)
    sub.add_parser('report').add_argument('files', nargs='+')
    args = ap.parse_args()
    {'run': run, 'report': report}[args.cmd](args)


if __name__ == '__main__':
    main()
