#!/usr/bin/env python3
"""Gazebo 에서 손으로 옮긴 배치를 make_classroom.py 에 저장하고 월드를 다시 만든다.

  1) gz sim classroom.sdf 로 띄우고 마우스로 사람·충전소·안전모 보관함·대기 구역을 옮김
  2) Gazebo 를 켜 둔 채:  python3 simulation/examples/classroom/save_layout.py
     → make_classroom.py 의 x, y, yaw 숫자가 바뀌고 classroom.sdf 가 새로 만들어짐
  3) Gazebo 를 껐다 다시 켜면 옮긴 자리 그대로 나옴

다른 시뮬과 섞이지 않게 GZ_PARTITION 을 썼다면 같은 값으로 실행할 것.
"""
import math
import os
import re
import subprocess
import sys
import time

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "make_classroom.py")
sys.path.insert(0, HERE)
import make_classroom as mc  # noqa: E402

# Gazebo 모델 이름 → make_classroom.py 에서 그 숫자가 적힌 줄을 찾는 글자
TARGETS = {w["name"]: f'name="{w["name"]}"' for w in mc.WORKERS}
TARGETS.update({"charging_station": "CHARGER = dict(", "helmet_station": "HELMET_SHELF = dict(",
                "standby_area": "ROBOT = dict("})   # 대기 구역 = 로봇 시작 위치
POSE_RE = re.compile(r"x=-?[\d.]+, y=-?[\d.]+, yaw=-?[\d.]+")


def live_poses():
    # scene/info 서비스는 처음 불러온 위치를 돌려주므로, 옮긴 뒤 위치가 담기는 pose/info 토픽을 씀
    got = []
    node = Node()
    node.subscribe(Pose_V, "/world/classroom/pose/info", got.append)
    start = time.time()
    while not got and time.time() - start < 10:
        time.sleep(0.1)
    if not got:
        sys.exit("Gazebo(classroom 월드)를 찾지 못했어요. gz sim classroom.sdf 를 켜 두고(▶ 재생) 실행하세요.")
    poses = {}
    for m in got[0].pose:
        if m.name in poses:      # 같은 이름의 링크(link 등)보다 모델이 먼저 나옴
            continue
        p, q = m.position, m.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        poses[m.name] = (p.x, p.y, yaw)
    return poses


def main():
    poses = live_poses()
    lines = open(SRC, encoding="utf-8").read().split("\n")
    for name, marker in TARGETS.items():
        if name not in poses:
            sys.exit(f"Gazebo 에 {name} 이(가) 없어요. 월드를 make_classroom.py 로 다시 만든 뒤 띄우세요.")
        hits = [i for i, line in enumerate(lines) if marker in line and POSE_RE.search(line)]
        assert len(hits) == 1, f"make_classroom.py 에서 {marker} 줄을 하나로 못 찾음: {hits}"
        x, y, yaw = poses[name]
        lines[hits[0]] = POSE_RE.sub(f"x={x:.2f}, y={y:.2f}, yaw={yaw:.3f}", lines[hits[0]])
        print(f"{name:20s} x={x:6.2f} y={y:6.2f} yaw={yaw:6.2f}")
    open(SRC, "w", encoding="utf-8").write("\n".join(lines))
    print("make_classroom.py 에 저장했어요. 월드를 다시 만듭니다.")
    subprocess.run([sys.executable, SRC], check=True)
    print("Gazebo 를 껐다 다시 켜면 이 배치로 나와요.")


if __name__ == "__main__":
    main()
