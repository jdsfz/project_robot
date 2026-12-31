"""Path length and equivalent wheel turns from a recorded Gazebo pose CSV. Offline, no commands.

Input header: time_s,x_m,y_m,yaw_rad. Pose increments go through the Gazebo model's
mecanum geometry. Turns are derived from the poses, not read from wheel joints or encoders.
"""
# 목표 속도가 아니라 기록된 자세 변화로 바퀴 회전수를 따져 보려고 둔다. 치수는 Gazebo 모델 파일에서 읽는다.
# Gazebo /odom은 바퀴 관절로 계산한 값이라 미끄러지면 실제 이동과 다르다(A 12-21 기록: 약 15% 크게 셈).
# 실물은 치수(raspbot.yaml)와 미끄러짐이 다르고 엔코더를 읽지 않으므로 physical_turns를 비워 둔다.
import argparse
import csv
import json
import math
from pathlib import Path
import re

from hil_receiver import wheels

MODEL = Path(__file__).resolve().parents[2]/'simulation/models/raspbot/model.sdf'
FIELDS = ['time_s', 'x_m', 'y_m', 'yaw_rad']
NAMES = ('fl', 'rl', 'fr', 'rr')   # hil_receiver.wheels 순서


def gazebo_geometry(path=MODEL):
    """(wheel radius, half wheelbase, half track) in metres from the MecanumDrive plugin."""
    # 모델 파일은 gz: 접두어를 선언하지 않아 XML 파서로 읽을 수 없다. 플러그인 구간의 태그만 읽는다.
    text = Path(path).read_text(encoding='utf-8')
    plugins = re.findall(r'<plugin[^>]*"gz::sim::systems::MecanumDrive"[^>]*>(.*?)</plugin>',
                         text, re.DOTALL)
    if len(plugins) != 1:
        raise ValueError(f'expected one MecanumDrive plugin in {path}')
    values = dict(re.findall(r'<(\w+)>([^<]+)</', plugins[0]))
    try:
        radius, base, track = (float(values[k]) for k in
                               ('wheel_radius', 'wheelbase', 'wheel_separation'))
    except KeyError as exc:
        raise ValueError(f'missing {exc} in {path}') from exc
    return radius, base/2, track/2


def iter_poses(path):
    """Yield validated poses one row at a time. Errors surface while iterating."""
    # 긴 기록도 직전 자세 하나만 들고 검사한다. 파일을 끝까지 읽어야 전체가 유효하다고 볼 수 있다.
    previous, count = None, 0
    with open(path, newline='', encoding='utf-8-sig') as stream:
        rows = csv.reader(stream)
        if next(rows, None) != FIELDS:
            raise ValueError('header must be ' + ','.join(FIELDS))
        for row in rows:
            if not row:
                continue
            try:
                pose = tuple(map(float, row))
            except ValueError:
                pose = ()
            if len(pose) != 4 or not all(map(math.isfinite, pose)):
                raise ValueError(f'line {rows.line_num}: need four finite numbers')
            if previous and pose[0] <= previous[0]:
                raise ValueError(f'line {rows.line_num}: time must increase')
            yield pose
            previous = pose
            count += 1
    if count < 2:
        raise ValueError('need at least two poses')


def read_poses(path):
    """All poses as a list, for callers that need them more than once."""
    return list(iter_poses(path))


def body_increment(before, after):
    """Body-frame (forward, left, yaw) motion, assuming a constant twist between samples."""
    # 샘플 사이에 반 바퀴 이상 돌면 방향을 구분할 수 없다. max_yaw_step_rad로 간격이 충분한지 본다.
    dx, dy = after[1]-before[1], after[2]-before[2]
    yaw = math.remainder(after[3]-before[3], math.tau)
    half = yaw/2
    scale = half/math.sin(half) if half else 1.
    c, s = math.cos(before[3]+half), math.sin(before[3]+half)
    return scale*(c*dx + s*dy), scale*(c*dy - s*dx), yaw


def summarize(poses, geometry):
    """Totals over any iterable of poses, read once and not kept."""
    poses = iter(poses)
    first = last = next(poses, None)
    if first is None:
        raise ValueError('no poses')
    samples = 1
    signed, absolute = [0.]*4, [0.]*4
    path = max_yaw = max_dt = 0.
    for after in poses:
        before, last = last, after
        samples += 1
        step = body_increment(before, after)
        path += math.hypot(after[1]-before[1], after[2]-before[2])
        max_yaw = max(max_yaw, abs(step[2]))
        max_dt = max(max_dt, after[0]-before[0])
        # wheels()는 속도에 선형이므로 이동량을 넣으면 바퀴 각도(rad)가 나온다.
        for i, angle in enumerate(wheels(step, geometry)):
            signed[i] += angle/math.tau
            absolute[i] += abs(angle)/math.tau
    return dict(samples=samples, duration_s=last[0]-first[0], max_step_s=max_dt,
                max_yaw_step_rad=max_yaw, path_length_m=path,
                displacement_m=math.hypot(last[1]-first[1], last[2]-first[2]),
                signed_turns=dict(zip(NAMES, signed)), absolute_turns=dict(zip(NAMES, absolute)),
                geometry_m=dict(zip(('wheel_radius', 'half_wheelbase', 'half_track'), geometry)),
                turns_basis='gazebo_geometry_from_pose_increments', physical_turns=None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('poses', type=Path, help='CSV with header ' + ','.join(FIELDS))
    args = parser.parse_args()
    try:
        result = summarize(iter_poses(args.poses), gazebo_geometry())
    except (OSError, ValueError, csv.Error) as exc:
        parser.error(str(exc))
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
