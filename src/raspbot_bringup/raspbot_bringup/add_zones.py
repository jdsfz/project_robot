"""
SLAM 지도에 위험구역을 장애물로 덧칠한다 (A-OBS-04).

위험구역 둘레의 '보이지 않는 막'은 라이다에 안 보여 SLAM 지도에 안 남는다.
월드 파일에서 이름이 fence 인 충돌 상자를 찾아 지도 그림에 검게 칠한다.
지도 좌표 = 월드 좌표여야 맞게 칠해진다 (slam.yaml 의 odom_frame = slam_odom).

사용: ros2 run raspbot_bringup add_zones <월드.sdf> <지도.yaml>
"""
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
import yaml


def pose(el):
    """<pose> x y z r p yaw → (x, y, yaw). 없으면 0."""
    p = el.find('pose')
    v = [float(t) for t in p.text.split()] if p is not None else [0.0] * 6
    return v[0], v[1], v[5]


def compose(a, b):
    """부모 자세 a 위에 자식 자세 b 를 올린다 (z축 회전만)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]


def fences(world_file):
    """위험구역 막 목록: (x, y, yaw, 가로, 세로)."""
    text = Path(world_file).read_text().replace('gz:', 'gz_')  # gz: 속성은 XML 파서가 거부함
    for model in ET.fromstring(text).find('world').findall('model'):
        for link in model.findall('link'):
            lp = compose(pose(model), pose(link))
            for col in link.findall('collision'):
                if col.get('name') == 'fence':
                    x, y, yaw = compose(lp, pose(col))
                    sx, sy, _ = map(float, col.find('geometry/box/size').text.split())
                    yield x, y, yaw, sx, sy


def paint(img, origin, res, zones):
    """img: 위쪽 줄부터인 PGM 배열. 칸 가운데가 막 안이면 0(장애물)."""
    h, w = img.shape
    X, Y = np.meshgrid(origin[0] + (np.arange(w) + 0.5) * res,
                       origin[1] + (h - np.arange(h) - 0.5) * res)
    for x, y, yaw, sx, sy in zones:
        c, s = math.cos(-yaw), math.sin(-yaw)
        lx, ly = c * (X - x) - s * (Y - y), s * (X - x) + c * (Y - y)
        img[(abs(lx) <= sx / 2) & (abs(ly) <= sy / 2)] = 0
    return img


def main():
    world_file, map_yaml = sys.argv[1], Path(sys.argv[2])
    meta = yaml.safe_load(map_yaml.read_text())
    pgm = map_yaml.parent / meta['image']
    head = pgm.read_bytes().split(b'\n', 3)        # P5 / 가로 세로 / 255 / 데이터
    w, h = map(int, head[1].split())
    img = np.frombuffer(head[3], np.uint8).reshape(h, w).copy()
    zones = list(fences(world_file))
    paint(img, meta['origin'], meta['resolution'], zones)
    pgm.write_bytes(b'\n'.join(head[:3]) + b'\n' + img.tobytes())
    print(f'위험구역 {len(zones)}곳 → {pgm}')


if __name__ == '__main__':
    main()
