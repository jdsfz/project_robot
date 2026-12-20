#!/usr/bin/env python3
"""
앞쪽 공간 작업자의 안전모 착용을 바꾼다 (손으로 시연할 때, 도착 뒤 실행).

사용: python3 tools/demo_front/swap.py          # 착용
      python3 tools/demo_front/swap.py off      # 미착용으로 되돌림

새 모델을 같은 자세로 겹쳐 둔 뒤 이전 모델을 치워, B가 대상을 놓치지 않게 한다.
"""
import os
from pathlib import Path
import sys

# run.sh와 같은 Gazebo 파티션이어야 모델이 보인다
os.environ.setdefault('GZ_PARTITION', 'demo_front')
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'gazebo_eval'))
import position_eval as pe  # noqa: E402

SPOT = (2.4, 2.9)


def swap(helmet=True):
    yaw = {w['name']: w['yaw'] for w in pe.world.WORKERS}
    bare, worn = 'worker4_no_helmet', 'worker1_helmet'
    new, old = (worn, bare) if helmet else (bare, worn)
    pe.set_pose(new, *SPOT, yaw[bare])
    pe.set_pose(old, *pe.PARK[3 if old == bare else 0], yaw[bare])


if __name__ == '__main__':
    if sys.argv[1:] not in ([], ['off']):
        sys.exit(__doc__)
    helmet = not sys.argv[1:]
    swap(helmet)
    print('작업자를 안전모 ' + ('착용' if helmet else '미착용') + ' 모델로 바꿈')
