"""
학습 파이프라인 점검용 합성 데이터셋을 만든다 (실제 학습용 아님).

사람(세로 막대) 위에 머리(원) 또는 안전모(반원)를 그린 이미지와
person·head·helmet 박스를 COCO JSON(Roboflow 형식)으로 저장합니다.
공개 데이터셋을 받기 전에 RF-DETR 학습이 GPU에서 끝까지 도는지만 확인합니다.

    ~/venvs/ppe-train/bin/python tools/ppe_training/make_smoke_dataset.py \\
        --dst ~/datasets/ppe_smoke
"""

import argparse
import json
from pathlib import Path
import random

from PIL import Image, ImageDraw

CLASSES = ['person', 'head', 'helmet']
SIZE = (480, 640)       # H, W (Gazebo 카메라와 같음)


def draw_image(rng):
    h, w = SIZE
    g = rng.randint(60, 200)
    img = Image.new('RGB', (w, h), (g, g, g))
    d = ImageDraw.Draw(img)
    boxes = []
    for _ in range(rng.randint(1, 3)):
        ph = rng.randint(140, 300)
        pw = ph // 3
        x = rng.randint(0, w - pw - 1)
        y = rng.randint(0, h - ph - 1)
        color = tuple(rng.randint(0, 255) for _ in range(3))
        head = pw // 2
        hx, hy = x + pw // 2, y + head // 2 + 2
        r = head // 2
        d.rectangle([x, y + head, x + pw, y + ph], fill=color)
        d.ellipse([hx - r, hy - r, hx + r, hy + r], fill=(220, 180, 150))
        boxes.append(('person', [x, y, pw, ph]))
        hb = [hx - head // 2, hy - head // 2, head, head]
        if rng.random() < 0.5:
            d.pieslice([hx - r - 3, hy - r, hx + r + 3, hy + r],
                       180, 360, fill=(255, 220, 0))
            boxes.append(('helmet', hb))
        else:
            boxes.append(('head', hb))
    return img, boxes


def make_split(dst, n, rng):
    dst.mkdir(parents=True, exist_ok=True)
    images, anns = [], []
    for i in range(n):
        img, boxes = draw_image(rng)
        name = f'{i:05d}.jpg'
        img.save(dst / name, quality=90)
        images.append({'id': i + 1, 'file_name': name,
                       'height': SIZE[0], 'width': SIZE[1]})
        for cls, b in boxes:
            anns.append({'id': len(anns) + 1, 'image_id': i + 1,
                         'category_id': CLASSES.index(cls) + 1,
                         'bbox': [float(v) for v in b],
                         'area': float(b[2] * b[3]), 'iscrowd': 0})
    cats = [{'id': i + 1, 'name': c, 'supercategory': 'ppe'}
            for i, c in enumerate(CLASSES)]
    with open(dst / '_annotations.coco.json', 'w') as f:
        json.dump({'images': images, 'annotations': anns,
                   'categories': cats}, f)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dst', type=Path, required=True)
    ap.add_argument('--train', type=int, default=64)
    ap.add_argument('--valid', type=int, default=16)
    args = ap.parse_args()
    rng = random.Random(0)
    root = args.dst.expanduser()
    make_split(root / 'train', args.train, rng)
    make_split(root / 'valid', args.valid, rng)
    make_split(root / 'test', args.valid, rng)
    print(f'smoke dataset written to {root}')


if __name__ == '__main__':
    main()
