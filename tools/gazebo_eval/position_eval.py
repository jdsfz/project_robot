#!/usr/bin/env python3
"""
Gazebo 지면 위치 오차 측정 (B 12-16, VIS-05·T-B-05, 상세설계서 7.2절·10장).

교실 월드 앞쪽 빈 공간에 로봇을 세우고, 작업자 한 명씩 정해진 거리·좌우
위치로 옮겨 가며 /perception/observations 의 위치를 Gazebo 실제 위치와
비교한다. 나머지 작업자는 로봇 뒤쪽(시야 밖)으로 치운다. 작업자 모델과
안전모 착용 여부는 simulation/examples/classroom/make_classroom.py 의 WORKERS.

- 로봇·작업자 이동은 gz set_pose 서비스 (월드 파일은 바꾸지 않음. 끝나면
  원래 자리로 되돌림).
- map → odom: A의 위치 추정(Nav2)이 아직 없어, 측정용으로 Gazebo 실제
  로봇 위치(2D)와 /odom 으로 계산해 20 Hz TF로 낸다 (AMCL처럼 동적 TF.
  Python tf2 Buffer는 정적 TF를 다시 보내도 처음 값을 계속 씀). 따라서 이 결과는 로봇
  위치 오차를 뺀 B 영상→지도 변환 오차다.
- 작업자 실제 위치는 모델 기준점(발밑 가운데)이다.

먼저 실행해 둘 것:
  ros2 launch raspbot_bringup sim.launch.py gz_flags:="-r -s"
  ros2 launch robot_perception perception.launch.py

실행:  python3 tools/gazebo_eval/position_eval.py --out ~/ppe_runs/position_1216
"""

import argparse
import csv
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import threading
import time

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from project_robot_interfaces.msg import (
    PpeState, TargetObservation, TargetObservationArray)
import rclpy
from rclpy.executors import SingleThreadedExecutor
from tf2_ros import TransformBroadcaster

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'simulation' / 'examples' / 'classroom'))
import make_classroom as world  # noqa: E402

WORLD = 'classroom'
CAM_X = 0.1151            # base_link → 렌즈 (make_raspbot.CAM_X)

# 로봇 자리: 앞쪽 빈 공간 양 끝에서 서로 마주 봄 (x, y, yaw)
ROBOT_POSES = [(-1.60, 2.90, 0.0), (3.00, 2.90, math.pi)]
DISTANCES = [2.0, 3.0, 4.0, 4.5]          # 카메라에서 작업자까지 (m)
LATERALS = [('L', 0.6), ('C', 0.0), ('R', -0.6)]   # 카메라 기준 왼쪽 +
# 작업자를 둘 수 있는 곳 (위험구역·기둥 구역·랙과 겹치지 않게)
FREE_X, FREE_Y = (-1.70, 3.15), (2.10, 3.70)
# 시야 밖 대기 자리 (뒤쪽 빈 공간)
PARK = [(-3.0, -3.5), (-2.2, -3.5), (2.2, -3.0), (3.0, -3.0)]

STATE = {PpeState.UNKNOWN: 'UNKNOWN', PpeState.WORN: 'WORN',
         PpeState.NOT_WORN: 'NOT_WORN'}


def set_pose(name, x, y, yaw, z=0.0, tries=3):
    req = (f'name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}, '
           f'orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')
    for _ in range(tries):
        out = subprocess.run(
            ['gz', 'service', '-s', f'/world/{WORLD}/set_pose',
             '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
             '--timeout', '3000', '--req', req],
            capture_output=True, text=True, timeout=10).stdout
        if 'true' in out:
            return
    raise RuntimeError(f'set_pose {name} failed: {out!r}')


def model_pose(name):
    """Gazebo 실제 모델 위치 (x, y, yaw)."""
    text = subprocess.run(
        ['gz', 'topic', '-e', '-n', '1', '-t', f'/world/{WORLD}/pose/info'],
        capture_output=True, text=True, timeout=10).stdout
    i = text.index(f'name: "{name}"')
    block = text[i:text.index('}', text.index('orientation', i)) + 1]

    def num(key, part):
        m = re.search(rf'{part}\s*{{[^}}]*?\b{key}: ([-\d.e+]+)', block)
        return float(m.group(1)) if m else 0.0
    qz, qw = num('z', 'orientation'), num('w', 'orientation')
    qx, qy = num('x', 'orientation'), num('y', 'orientation')
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return num('x', 'position'), num('y', 'position'), yaw


class Recorder:

    def __init__(self, node):
        self.node = node
        self.odom = None
        self.obs = []
        self.recording = False
        node.create_subscription(Odometry, '/odom', self._on_odom, 10)
        node.create_subscription(TargetObservationArray,
                                 '/perception/observations', self._on_obs, 10)
        self.tf = TransformBroadcaster(node)
        self.map_odom = None
        node.create_timer(0.05, self._send_map_odom)

    def _on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        self.odom = (p.x, p.y, yaw)

    def _on_obs(self, msg):
        if self.recording:
            self.obs.append(msg)

    def publish_map_odom(self, gt):
        """map → odom = 실제 로봇 위치 ∘ odom 위치의 역 (2D)."""
        ox, oy, oyaw = self.odom
        yaw = gt[2] - oyaw
        c, s = math.cos(yaw), math.sin(yaw)
        tx = gt[0] - (c * ox - s * oy)
        ty = gt[1] - (s * ox + c * oy)
        self.map_odom = (tx, ty, yaw)

    def _send_map_odom(self):
        if self.map_odom is None:
            return
        tx, ty, yaw = self.map_odom
        t = TransformStamped()
        t.header.stamp = self.node.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = 'map', 'odom'
        t.transform.translation.x, t.transform.translation.y = tx, ty
        t.transform.rotation.z = math.sin(yaw / 2)
        t.transform.rotation.w = math.cos(yaw / 2)
        self.tf.sendTransform(t)


def spin_for(ex, seconds):
    """수신·TF 발행은 뒤쪽 스레드가 계속 돌리므로 여기서는 기다리기만 한다."""
    time.sleep(seconds)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=os.path.expanduser(
        '~/ppe_runs/position_1216'))
    ap.add_argument('--settle', type=float, default=4.0,
                    help='옮긴 뒤 기다리는 시간 (추적 확정·이전 트랙 정리)')
    ap.add_argument('--collect', type=float, default=3.0)
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    rclpy.init()
    node = rclpy.create_node('position_eval',
                             parameter_overrides=[rclpy.parameter.Parameter(
                                 'use_sim_time', value=True)])
    rec = Recorder(node)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    # gz 명령(set_pose 등)을 기다리는 동안에도 map → odom TF가 끊기지 않게
    threading.Thread(target=ex.spin, daemon=True).start()
    workers = world.WORKERS
    robot_home = (world.ROBOT['x'], world.ROBOT['y'], world.ROBOT['yaw'])
    rows = []
    trial = 0
    try:
        for (rx, ry, ryaw) in ROBOT_POSES:
            set_pose('raspbot', rx, ry, ryaw, z=0.01)
            for k, w in enumerate(workers):
                set_pose(w['name'], *PARK[k], w['yaw'])
            spin_for(ex, 2.0)
            gt = model_pose('raspbot')
            if rec.odom is None:
                raise RuntimeError('no /odom')
            rec.publish_map_odom(gt)
            spin_for(ex, 1.0)
            cam = (gt[0] + CAM_X * math.cos(gt[2]),
                   gt[1] + CAM_X * math.sin(gt[2]))
            print(f'robot gt=({gt[0]:.3f}, {gt[1]:.3f}, '
                  f'{math.degrees(gt[2]):.1f}°) odom={rec.odom}')
            for d in DISTANCES:
                for side, lat in LATERALS:
                    px = cam[0] + d * math.cos(gt[2]) - lat * math.sin(gt[2])
                    py = cam[1] + d * math.sin(gt[2]) + lat * math.cos(gt[2])
                    if not (FREE_X[0] <= px <= FREE_X[1]
                            and FREE_Y[0] <= py <= FREE_Y[1]):
                        print(f'  skip d={d} {side}: ({px:.2f}, {py:.2f})')
                        continue
                    w = workers[trial % len(workers)]
                    trial += 1
                    set_pose(w['name'], px, py, w['yaw'])
                    spin_for(ex, args.settle)
                    truth = model_pose(w['name'])[:2]
                    rec.obs, rec.recording = [], True
                    spin_for(ex, args.collect)
                    rec.recording = False
                    set_pose(w['name'], *PARK[workers.index(w)], w['yaw'])
                    rows.append(summarize(rec.obs, truth, cam, d, side, w,
                                          (rx, ry, ryaw)))
                    r = rows[-1]
                    print(f'  d={d} {side} {w["name"]}: n={r["n_frames"]} '
                          f'tracked={r["n_tracked"]} valid={r["n_valid"]} '
                          f'err={r["err_mean"]} helmet={r["helmet"]} '
                          f'confirmed={r["confirmed"]}')
    finally:
        # 원래 자리로 되돌림
        try:
            set_pose('raspbot', *robot_home, z=0.01)
            for w in workers:
                set_pose(w['name'], w['x'], w['y'], w['yaw'])
        except Exception as e:   # noqa: B902
            print('restore failed:', e)
        ex.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()

    if rows:
        with open(out / 'position_eval.csv', 'w', newline='') as f:
            wr = csv.DictWriter(f, fieldnames=list(rows[0]))
            wr.writeheader()
            wr.writerows(rows)
        print(f'saved {out / "position_eval.csv"} ({len(rows)} trials)')


def summarize(msgs, truth, cam, d, side, w, robot):
    """한 시험의 관측 묶음 → 표 한 줄."""
    tracked = [o for m in msgs for o in m.observations
               if o.track_state == TargetObservation.TRACK_TRACKED]
    valid = [o for o in tracked if o.position_valid]
    errs = [math.hypot(o.position.x - truth[0], o.position.y - truth[1])
            for o in valid]
    true_d = math.hypot(truth[0] - cam[0], truth[1] - cam[1])
    est_d = [math.hypot(o.position.x - cam[0], o.position.y - cam[1])
             for o in valid]

    def counts(values):
        c = {}
        for v in values:
            c[v] = c.get(v, 0) + 1
        return ' '.join(f'{k}:{n}' for k, n in sorted(c.items()))

    mean = (lambda v: f'{sum(v) / len(v):.3f}' if v else '')
    return {
        'robot': f'({robot[0]:.2f},{robot[1]:.2f},'
                 f'{math.degrees(robot[2]):.0f})',
        'worker': w['name'],
        'helmet_truth': 'WORN' if w['helmet'] else 'NOT_WORN',
        'side': side,
        'distance_set': d,
        'distance_true': f'{true_d:.3f}',
        'truth_x': f'{truth[0]:.3f}', 'truth_y': f'{truth[1]:.3f}',
        'n_frames': len(msgs),
        'n_tracked': len(tracked),
        'n_track_ids': len({o.track_id for o in tracked}),
        'n_valid': len(valid),
        'est_x': mean([o.position.x for o in valid]),
        'est_y': mean([o.position.y for o in valid]),
        'err_mean': mean(errs),
        'err_max': f'{max(errs):.3f}' if errs else '',
        'range_err_mean': mean([e - true_d for e in est_d]),
        'helmet': counts(STATE[o.helmet.state] for o in tracked),
        'confirmed': counts(STATE[o.helmet.confirmed_state] for o in tracked),
        'helmet_reason': counts(o.helmet.reason for o in tracked
                                if o.helmet.reason),
    }


if __name__ == '__main__':
    main()
