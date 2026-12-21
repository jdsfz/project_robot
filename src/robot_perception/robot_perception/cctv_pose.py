"""CCTV 설치 자세 → map ← 카메라 광학 좌표계 고정 변환의 회전각."""

import math


def optical_rpy(yaw, pitch_down):
    """
    설치 방향(yaw)과 내려다보는 각(pitch_down)을 광학 좌표계 (roll, pitch, yaw)로.

    Gazebo 모델 pose의 pitch·yaw와 같은 값을 받는다(rad). 광학 좌표계는
    z 앞, x 오른쪽, y 아래이고, 돌려주는 각은 Rz(yaw)·Ry(pitch)·Rx(roll) 순서다.
    """
    return -math.pi / 2 - pitch_down, 0.0, yaw - math.pi / 2
