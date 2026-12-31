"""
로봇 모형 그림을 CAD 형상 파일에서 뽑는다 (개발용 도구, 설치되지 않는다).

쓰는 법 (패키지 폴더에서):  python3 tools/render_robot_figure.py
읽는 것: simulation/models/raspbot/meshes/{chassis, 바퀴 4개}.glb 와 model.sdf의 바퀴 자리 (읽기만 한다).
쓰는 것: web/robot_figure.png (투명 배경, 평행 투영, 앞-오른쪽-위에서 본 모습) 와
        web/robot_figure.json (형상 지문. 시험 test_robot_figure.py가 지금 형상과 견준다).
같은 입력이면 같은 그림이 나온다(난수·시각을 쓰지 않는다). 삼각형을 하나씩 그리므로 몇 초에서 수십 초 걸린다.
화면·서버·빌드·시험은 이 파일을 import하지 않는다.
"""
import argparse
import json
import math
from pathlib import Path
import struct
import sys

import cv2
import numpy as np

PACKAGE_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_DIR))

from robot_console import robot_figure  # noqa: E402, I100, I202  (경로를 넣은 뒤에 import)

# 보는 방향: 로봇 앞(+x)·오른쪽(-y)·위(+z)에서 로봇을 본다. 빛은 위 앞쪽에서 온다.
VIEW = (1.0, -0.85, 0.75)
LIGHT = (0.35, -0.45, 0.82)
WIDTH_PX = 144          # 그림 폭. 카드에서 쓰는 크기(52 px 안팎)의 2배 남짓
PAD_PX = 2
SUPERSAMPLE = 4         # 이 배수로 크게 그린 뒤 평균해 줄인다 (가장자리 계단 줄이기)
COMPONENT = {5120: 'i1', 5121: 'u1', 5122: 'i2', 5123: 'u2', 5125: 'u4', 5126: 'f4'}
WIDTH_OF = {'SCALAR': 1, 'VEC3': 3}


def rotation(roll, pitch, yaw):
    """SDF pose의 roll·pitch·yaw(고정축 x→y→z)에 해당하는 회전 행렬을 준다."""
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def placed(points, pose_text):
    """점들(n, 3)을 「x y z roll pitch yaw」 pose만큼 옮긴다."""
    x, y, z, roll, pitch, yaw = (float(v) for v in pose_text.split())
    return points @ rotation(roll, pitch, yaw).T + np.array([x, y, z])


def load_glb(path):
    """GLB 파일 하나에서 삼각형 꼭짓점(n, 3, 3)과 삼각형마다의 색(n, 3)을 읽는다."""
    blob = Path(path).read_bytes()
    json_len = struct.unpack('<I', blob[12:16])[0]
    doc = json.loads(blob[20:20 + json_len])
    binary = blob[20 + json_len + 8:]

    def accessor(index):
        a = doc['accessors'][index]
        view = doc['bufferViews'][a['bufferView']]
        width = WIDTH_OF[a['type']]
        offset = view.get('byteOffset', 0) + a.get('byteOffset', 0)
        return np.frombuffer(binary, dtype='<' + COMPONENT[a['componentType']],
                             count=a['count'] * width, offset=offset).reshape(a['count'], width)

    points, colors = [], []
    for prim in doc['meshes'][0]['primitives']:
        pos = accessor(prim['attributes']['POSITION']).astype(np.float64)
        index = accessor(prim['indices']).reshape(-1, 3).astype(np.int64)
        color = doc['materials'][prim['material']]['pbrMetallicRoughness']['baseColorFactor'][:3]
        points.append(pos[index])
        colors.append(np.tile(np.array(color, dtype=np.float64), (len(index), 1)))
    return np.concatenate(points), np.concatenate(colors)


def load_model(model_dir, poses):
    """차체와 바퀴 4개를 모형 좌표로 모은다. 바퀴는 model.sdf의 link pose와 visual pose를 차례로 적용한다."""
    meshes = Path(model_dir) / 'meshes'
    tris, cols = load_glb(meshes / f'{robot_figure.CHASSIS}.glb')
    parts, colors = [tris], [cols]
    for name in robot_figure.WHEELS:
        tris, cols = load_glb(meshes / f'{name}.glb')
        flat = placed(placed(tris.reshape(-1, 3), poses[name]['visual']), poses[name]['link'])
        parts.append(flat.reshape(-1, 3, 3))
        colors.append(cols)
    return np.concatenate(parts), np.concatenate(colors)


def render(tris, colors):
    """삼각형을 평행 투영으로 그려 (높이, 폭, 4) uint8 BGRA 그림을 준다 (깊이 버퍼, 면마다 한 색)."""
    view = np.array(VIEW) / np.linalg.norm(VIEW)
    right = np.cross(-view, [0.0, 0.0, 1.0])
    right /= np.linalg.norm(right)
    up = np.cross(view, right)
    # 화면 x, 화면 y(위 +), 깊이(가까울수록 큼)
    proj = np.stack([tris @ right, tris @ up, tris @ view], axis=-1)
    lo, hi = proj[..., :2].min((0, 1)), proj[..., :2].max((0, 1))
    pad = PAD_PX * SUPERSAMPLE
    scale = (WIDTH_PX - 2 * PAD_PX) * SUPERSAMPLE / (hi[0] - lo[0])
    width = WIDTH_PX * SUPERSAMPLE
    rows = int(math.ceil((hi[1] - lo[1]) * scale / SUPERSAMPLE)) + 2 * PAD_PX
    height = rows * SUPERSAMPLE
    sx = (proj[..., 0] - lo[0]) * scale + pad
    sy = height - ((proj[..., 1] - lo[1]) * scale + pad)
    normal = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    length = np.linalg.norm(normal, axis=1)
    solid = length > 1e-14
    normal[solid] /= length[solid][:, None]
    light = np.array(LIGHT) / np.linalg.norm(LIGHT)
    facing = np.sign(normal @ view)
    facing[facing == 0] = 1
    shade = 0.42 + 0.58 * np.clip((normal * facing[:, None]) @ light, 0, 1)
    rgb = np.clip(colors * shade[:, None], 0, 1)
    depth = np.full((height, width), -1e9)
    image = np.zeros((height, width, 4))
    for i in np.nonzero(solid)[0]:
        x, y, z = sx[i], sy[i], proj[i, :, 2]
        x0, x1 = max(int(math.floor(x.min())), 0), min(int(math.ceil(x.max())), width - 1)
        y0, y1 = max(int(math.floor(y.min())), 0), min(int(math.ceil(y.max())), height - 1)
        if x1 < x0 or y1 < y0:
            continue
        det = (y[1] - y[2]) * (x[0] - x[2]) + (x[2] - x[1]) * (y[0] - y[2])
        if abs(det) < 1e-9:
            continue
        gx, gy = np.meshgrid(np.arange(x0, x1 + 1) + 0.5, np.arange(y0, y1 + 1) + 0.5)
        a = ((y[1] - y[2]) * (gx - x[2]) + (x[2] - x[1]) * (gy - y[2])) / det
        b = ((y[2] - y[0]) * (gx - x[2]) + (x[0] - x[2]) * (gy - y[2])) / det
        c = 1 - a - b
        zz = a * z[0] + b * z[1] + c * z[2]
        sub = depth[y0:y1 + 1, x0:x1 + 1]
        hit = (a >= -1e-6) & (b >= -1e-6) & (c >= -1e-6) & (zz > sub)
        if hit.any():
            sub[hit] = zz[hit]
            image[y0:y1 + 1, x0:x1 + 1][hit] = (rgb[i][2], rgb[i][1], rgb[i][0], 1.0)
    # 색에 불투명도를 곱한 채로 평균해 줄인 뒤 다시 나눈다 (가장자리가 검게 번지지 않게)
    image[..., :3] *= image[..., 3:]
    small = image.reshape(rows, SUPERSAMPLE, WIDTH_PX, SUPERSAMPLE, 4).mean(axis=(1, 3))
    alpha = small[..., 3:]
    small[..., :3] = np.divide(
        small[..., :3], alpha, out=np.zeros_like(small[..., :3]), where=alpha > 0)
    return np.round(small * 255).astype(np.uint8)


def main(argv=None):
    """그림과 기록을 쓴다. 형상 파일이 없으면 오류로 끝낸다."""
    parser = argparse.ArgumentParser(description='로봇 모형 그림을 CAD 형상 파일에서 뽑는다')
    parser.add_argument('--model-dir',
                        default=str(robot_figure.model_dir_of(PACKAGE_DIR.parents[1])),
                        help='로봇 모형 폴더 (기본: 저장소의 simulation/models/raspbot)')
    parser.add_argument('--out-dir', default=str(PACKAGE_DIR / 'web'), help='그림과 기록을 쓸 폴더')
    args = parser.parse_args(argv)
    source = robot_figure.fingerprint(args.model_dir)
    tris, colors = load_model(args.model_dir, source['wheel_poses'])
    print(f'삼각형 {len(tris)}개를 그립니다 (몇 초에서 수십 초 걸립니다)', flush=True)
    image = render(tris, colors)
    out_dir = Path(args.out_dir)
    figure_path = out_dir / robot_figure.FIGURE_NAME
    ok, png = cv2.imencode('.png', image, [cv2.IMWRITE_PNG_COMPRESSION, 9])
    if not ok:
        raise RuntimeError('PNG로 바꾸지 못했습니다')
    figure_path.write_bytes(png.tobytes())
    record = {
        'source': source,
        'figure': {'file': robot_figure.FIGURE_NAME, 'sha256': robot_figure.sha256_of(figure_path),
                   'width': int(image.shape[1]), 'height': int(image.shape[0])},
        'render': {'view': list(VIEW), 'light': list(LIGHT), 'supersample': SUPERSAMPLE},
        'regenerate': robot_figure.REGENERATE,
    }
    record_path = out_dir / robot_figure.RECORD_NAME
    record_path.write_text(json.dumps(record, ensure_ascii=False, indent=2, sort_keys=True) + '\n',
                           encoding='utf-8')
    print(f'{figure_path} {image.shape[1]}x{image.shape[0]} px, {len(png)} 바이트')
    print(f'{record_path} 지문 {source["digest"][:16]}…')


if __name__ == '__main__':
    main()
