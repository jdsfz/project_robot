"""
머리 크기별 안전모 판정 한계 (B 12-22, T-B-02·low_resolution 기준 초안).

공개 자료 test 이미지를 단계별로 줄여 원래 크기의 회색 화면 가운데에 붙이면 "같은 화면에서
사람이 더 멀리 있는" 장면이 된다(카메라 해상도·압축 차이는 없음). 정답 머리 박스(min(가로, 세로)
px)별로 B 파이프라인(사람 검출 + 머리·안전모 검출 + 연결)이 그 머리를

- 검출했는지 (정답 머리와 IoU 0.5 이상인 머리 검출이 있음),
- 사람에 붙여 판정했는지 (UNKNOWN 아님), 그 판정이 정답 라벨(head/helmet)과 맞는지

를 센다. 결과는 `min_head_px`(perception.yaml, 머리 min(가로, 세로)가 이보다 작으면
`low_resolution`)를 정하는 참고값이다. 실물 카메라·압축 품질은 반영하지 않는다.

    V=~/venvs/ppe-train/bin/python
    $V tools/ppe_training/scale_eval.py --out ~/ppe_runs/scale_1222
"""

import argparse
import csv
import json
from pathlib import Path
import random
import sys

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src' / 'robot_perception'))

from robot_perception.association import UNKNOWN  # noqa: E402
from robot_perception.ppe_pipeline import (  # noqa: E402
    PipelineConfig, PpePipeline)

SCALES = [1.0, 0.7, 0.5, 0.35, 0.25, 0.18, 0.12]
BINS = [0, 6, 8, 10, 12, 16, 20, 24, 32, 48, 64, 1e9]


def iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = ((a[2] - a[0]) * (a[3] - a[1])
             + (b[2] - b[0]) * (b[3] - b[1]) - inter)
    return inter / union if union > 0 else 0.0


def shrink(bgr, s):
    """s배로 줄여 원래 크기 회색 화면 가운데에 붙인다. (영상, x 이동, y 이동)."""
    h, w = bgr.shape[:2]
    if s == 1.0:
        return bgr, 0, 0
    sw, sh = max(1, round(w * s)), max(1, round(h * s))
    small = cv2.resize(bgr, (sw, sh), interpolation=cv2.INTER_AREA)
    canvas = np.full_like(bgr, 114)
    ox, oy = (w - sw) // 2, (h - sh) // 2
    canvas[oy:oy + sh, ox:ox + sw] = small
    return canvas, ox, oy


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--images', default='~/datasets/ppe_b_v1/test')
    ap.add_argument('--gt',
                    default='~/datasets/ppe_b_v1/test/_annotations.coco.json')
    ap.add_argument('--config', type=Path, default=ROOT
                    / 'src/robot_perception/config/perception.yaml')
    ap.add_argument('--n', type=int, default=300, help='이미지 수')
    ap.add_argument('--seed', type=int, default=1222)
    ap.add_argument('--out', type=Path, required=True)
    args = ap.parse_args()

    d = json.loads(Path(args.gt).expanduser().read_text())
    cats = {c['id']: c['name'] for c in d['categories']}
    by_img = {}
    for a in d['annotations']:
        x, y, w, h = a['bbox']
        by_img.setdefault(a['image_id'], []).append(
            (cats[a['category_id']], (x, y, x + w, y + h)))
    imgs = [i for i in d['images'] if i['id'] in by_img]
    random.Random(args.seed).shuffle(imgs)
    imgs = imgs[:args.n]

    pipe = PpePipeline(PipelineConfig.from_yaml(args.config))
    folder = Path(args.images).expanduser()
    rows, extra = [], []
    for k, info in enumerate(imgs):
        bgr = cv2.imread(str(folder / info['file_name']))
        if bgr is None:
            continue
        h, w = bgr.shape[:2]
        for s in SCALES:
            canvas, ox, oy = shrink(bgr, s)
            sx = (round(w * s) / w) if s != 1.0 else 1.0
            sy = (round(h * s) / h) if s != 1.0 else 1.0
            result, _ = pipe.process(cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB))
            all_heads = ([p.head for p in result.people if p.head]
                         + list(result.unassigned_heads))
            # 판정에 쓴 머리(사람에 붙은 머리) 중 정답 머리와 안 맞는 것 (가짜 판정)
            gts = [(box[0] * sx + ox, box[1] * sy + oy,
                    box[2] * sx + ox, box[3] * sy + oy)
                   for _, box in by_img[info['id']]]
            for p in result.people:
                if p.head and p.helmet.state != UNKNOWN:
                    extra.append({
                        'size_px': round(min(p.head.width, p.head.height), 1),
                        'matched': any(iou(g, p.head.box) >= 0.5
                                       for g in gts)})
            for label, box in by_img[info['id']]:
                g = (box[0] * sx + ox, box[1] * sy + oy,
                     box[2] * sx + ox, box[3] * sy + oy)
                size = min(g[2] - g[0], g[3] - g[1])
                found = max((iou(g, hd.box) for hd in all_heads), default=0.0)
                judged, correct = False, False
                for p in result.people:
                    if p.head and iou(g, p.head.box) >= 0.5:
                        judged = p.helmet.state != UNKNOWN
                        correct = judged and p.head.label == label
                rows.append({
                    'image': info['file_name'], 'scale': s,
                    'size_px': round(size, 1), 'gt': label,
                    'detected': found >= 0.5, 'judged': judged,
                    'correct': correct})
        if (k + 1) % 50 == 0:
            print(f'{k + 1}/{len(imgs)}', flush=True)

    out = args.out.expanduser()
    out.mkdir(parents=True, exist_ok=True)
    with open(out / 'heads.csv', 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    lines = [f'이미지 {len(imgs)}장 × 축소 {SCALES}, 정답 머리 {len(rows)}건 '
             '(이미지당 정답 머리 모두, 크기는 축소 뒤 min(가로, 세로) px)', '',
             '| 머리 크기 (px) | 정답 머리 | 검출 | 판정(UNKNOWN 아님) | '
             '판정 중 정답 | 판정 정답률 | 전체 대비 정답 |',
             '|---|---|---|---|---|---|---|']
    for lo, hi in zip(BINS, BINS[1:]):
        sel = [r for r in rows if lo <= r['size_px'] < hi]
        if not sel:
            continue
        n = len(sel)
        det = sum(r['detected'] for r in sel)
        jud = sum(r['judged'] for r in sel)
        cor = sum(r['correct'] for r in sel)
        name = f'{lo:g}~{hi:g}' if hi < 1e8 else f'{lo:g}+'
        acc = f'{cor / jud:.1%}' if jud else '-'
        lines.append(f'| {name} | {n} | {det / n:.1%} | {jud / n:.1%} | '
                     f'{cor} | {acc} | {cor / n:.1%} |')
    lines += ['', '판정에 쓴 머리(UNKNOWN 아님)의 크기별 개수와 정답 머리 없음(가짜 판정):', '',
              '| 판정한 머리 크기 (px) | 판정 수 | 정답 머리 없음 | 비율 |',
              '|---|---|---|---|']
    for lo, hi in zip(BINS, BINS[1:]):
        sel = [r for r in extra if lo <= r['size_px'] < hi]
        if not sel:
            continue
        bad = sum(not r['matched'] for r in sel)
        name = f'{lo:g}~{hi:g}' if hi < 1e8 else f'{lo:g}+'
        lines.append(f'| {name} | {len(sel)} | {bad} | {bad / len(sel):.1%} |')
    (out / 'summary.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')
    print('\n'.join(lines))
    print(f'결과: {out}')


if __name__ == '__main__':
    main()
