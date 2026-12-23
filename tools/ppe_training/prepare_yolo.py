"""
B 라벨 COCO 자료(prepare_dataset.py 결과)를 YOLO 형식으로 바꾼다.

이미지는 심볼릭 링크로 걸고, 같은 폴더에 이미지별 .txt 라벨과 data.yaml을
만듭니다. 원본 COCO 자료는 바꾸지 않습니다.

사용 예
    python3 tools/ppe_training/prepare_yolo.py \
        --src ~/datasets/ppe_b_v1 --dst ~/datasets/ppe_b_v1_yolo
"""

import argparse
import json
from pathlib import Path

ANN = '_annotations.coco.json'
SPLITS = ('train', 'valid', 'test')


def convert_split(src_dir, dst_dir):
    with open(src_dir / ANN, encoding='utf-8') as f:
        coco = json.load(f)
    cats = sorted(coco['categories'], key=lambda c: c['id'])
    index = {c['id']: i for i, c in enumerate(cats)}
    rows = {img['id']: [] for img in coco['images']}
    for a in coco['annotations']:
        rows[a['image_id']].append(a)

    dst_dir.mkdir(parents=True, exist_ok=True)
    boxes = 0
    for img in coco['images']:
        link = dst_dir / img['file_name']
        if not link.exists():
            link.symlink_to((src_dir / img['file_name']).resolve())
        w_img, h_img = img['width'], img['height']
        lines = []
        for a in rows[img['id']]:
            x, y, w, h = a['bbox']
            x0, y0 = max(x, 0.0), max(y, 0.0)
            x1, y1 = min(x + w, w_img), min(y + h, h_img)
            if x1 <= x0 or y1 <= y0:
                continue
            lines.append(
                f"{index[a['category_id']]} {(x0 + x1) / 2 / w_img:.6f} "
                f"{(y0 + y1) / 2 / h_img:.6f} {(x1 - x0) / w_img:.6f} "
                f"{(y1 - y0) / h_img:.6f}")
        link.with_suffix('.txt').write_text(''.join(s + '\n' for s in lines))
        boxes += len(lines)
    return [c['name'] for c in cats], len(coco['images']), boxes


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('--src', type=Path, required=True)
    ap.add_argument('--dst', type=Path, required=True)
    args = ap.parse_args()
    src, dst = args.src.expanduser(), args.dst.expanduser().resolve()

    names = None
    for split in SPLITS:
        split_names, images, boxes = convert_split(src / split, dst / split)
        if names not in (None, split_names):
            raise SystemExit(f'class list differs in {split}: {split_names}')
        names = split_names
        print(f'{split}: images={images} boxes={boxes}')

    lines = [f'path: {dst}', 'train: train', 'val: valid', 'test: test',
             'names:'] + [f'  {i}: {n}' for i, n in enumerate(names)]
    (dst / 'data.yaml').write_text('\n'.join(lines) + '\n')
    print(f'wrote {dst / "data.yaml"}')


if __name__ == '__main__':
    main()
