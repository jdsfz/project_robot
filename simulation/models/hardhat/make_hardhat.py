#!/usr/bin/env python3
"""공사용 안전모 메시(hardhat.obj) 생성기. Fuel 에 쓸 만한 안전모가 없어 직접 만든다.

실행: python3 simulation/models/hardhat/make_hardhat.py
원점 = 머리에 닿는 챙 안쪽 가운데, +x = 앞(앞챙 방향), z 위. 색은 월드 SDF 의 material 로 준다.
"""
import os

import numpy as np

L, W, H = 0.135, 0.110, 0.125   # 껍데기 반길이(앞뒤), 반폭(좌우), 높이 (m). 실물 약 27 x 22 x 13 cm
RIDGE = 0.008                   # 가운데 돌출선 높이
PEAK, RIM = 0.045, 0.012        # 앞챙 길이, 옆·뒤 테 폭
N_AROUND, N_UP = 64, 16


def shell(el, ph):
    c = np.cos(el)
    x, y = L * c * np.cos(ph), W * c * np.sin(ph)
    z = H * np.sin(el) ** 0.8 + RIDGE * np.exp(-(y / 0.012) ** 2) * np.sin(el)
    return np.stack([x, y, z], -1)


def build():
    ph = np.linspace(0, 2 * np.pi, N_AROUND, endpoint=False)
    el = np.linspace(0, np.pi / 2, N_UP)[:-1]
    verts = [shell(e, ph) for e in el]                    # 껍데기 고리들 (아래→위)
    # 챙: 껍데기 밑동에서 바깥으로, 앞쪽은 길게 살짝 처지게
    out = RIM + PEAK * np.clip(np.cos(ph), 0, None) ** 3
    base = shell(0.0, ph)
    rad = np.stack([np.cos(ph) / L, np.sin(ph) / W, 0 * ph], -1)
    rad /= np.linalg.norm(rad, axis=1, keepdims=True)
    brim = base + rad * out[:, None] - np.array([0, 0, 1.0]) * (0.25 * out)[:, None]
    rings = [brim] + verts                                # 챙 끝 → 밑동 → … → 꼭대기 아래
    v = np.concatenate(rings + [np.array([[0, 0, H + RIDGE]])])
    n, R = N_AROUND, len(rings)
    faces = []
    for r in range(R - 1):
        for i in range(n):
            a, b = r * n + i, r * n + (i + 1) % n
            faces += [(a, b, b + n), (a, b + n, a + n)]
    top = len(v) - 1
    faces += [((R - 1) * n + i, (R - 1) * n + (i + 1) % n, top) for i in range(n)]
    f = np.array(faces)
    # 꼭짓점 법선 = 맞닿은 면 법선 평균 (부드럽게 보이게). 안쪽도 보이도록 뒷면을 따로 붙임
    fn = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])
    vn = np.zeros_like(v)
    for k in range(3):
        np.add.at(vn, f[:, k], fn)
    vn /= np.linalg.norm(vn, axis=1, keepdims=True)
    m = len(v)
    lines = [f"v {x:.5f} {y:.5f} {z:.5f}" for x, y, z in np.concatenate([v, v])]
    lines += [f"vn {x:.4f} {y:.4f} {z:.4f}" for x, y, z in np.concatenate([vn, -vn])]
    lines += [f"f {a + 1}//{a + 1} {b + 1}//{b + 1} {c + 1}//{c + 1}" for a, b, c in f]
    lines += [f"f {a + 1 + m}//{a + 1 + m} {c + 1 + m}//{c + 1 + m} {b + 1 + m}//{b + 1 + m}" for a, b, c in f]
    out_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "hardhat.obj")
    with open(out_path, "w") as fh:
        fh.write("# make_hardhat.py 로 자동 생성\n" + "\n".join(lines) + "\n")
    return out_path, v


if __name__ == "__main__":
    path, v = build()
    size = v.max(0) - v.min(0)
    assert 0.25 < size[0] < 0.35 and 0.2 < size[1] < 0.28 and 0.1 < size[2] < 0.16, size
    print(f"만들었어요: {path}  크기 {size.round(3)} m")
