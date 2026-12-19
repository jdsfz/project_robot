#!/usr/bin/env python3
"""로봇을 앞쪽 공간 시작 자리에 두고, 미착용 작업자 1명만 앞에 세운다 (월드 파일은 바꾸지 않음)."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'gazebo_eval'))
import position_eval as pe  # noqa: E402

W = {w['name']: w for w in pe.world.WORKERS}
pe.set_pose('raspbot', -1.6, 2.9, 0.0, z=0.01)
for i, name in enumerate(('worker1_helmet', 'worker2_no_helmet', 'worker3_helmet')):
    pe.set_pose(name, *pe.PARK[i], W[name]['yaw'])
pe.set_pose('worker4_no_helmet', 2.4, 2.9, W['worker4_no_helmet']['yaw'])
