"""
안전모 모델 입력 640과 416×320의 머리 크기별 비교 (B 12-29, OPEN-08 참고값).

공개 자료 test 이미지를 로봇 카메라와 같은 640×480 화면에 맞춰 넣고, 단계별로 줄여(더 먼 사람)
Pi에 넣은 것과 같은 NCNN 모델 두 개로 검출한다. 사람 검출과 연결은 쓰지 않고 머리·안전모
모델만 본다. 검출과 정답은 신뢰도 높은 순서로 IoU 0.5 이상 1:1로 짝짓고, 클래스까지 같아야
맞음이다. 크기는 640×480 화면에서의 정답 min(가로, 세로) px이다.

    V=~/venvs/yolo/bin/python
    $V tools/ppe_training/size_compare.py --out ~/ppe_runs/size_1229
"""

import argparse
import csv
import json
from pathlib import Path

import cv2
import numpy as np
from scale_eval import iou, shrink
from ultralytics import YOLO

CANVAS = (640, 480)
SCALES = [1.0, 0.7, 0.5, 0.35, 0.25]
BINS = [0, 8, 12, 16, 24, 32, 48, 64, 1e9]
CONFS = [0.5, 0.3]
CLASSES = ['head', 'helmet']


def fit(bgr):
    """비율을 유지해 640×480 회색 화면 가운데에 맞춘다. (영상, 배율, x 이동, y 이동)."""
    h, w = bgr.shape[:2]
    cw, ch = CANVAS
    r = min(cw / w, ch / h)
    nw, nh = round(w * r), round(h * r)
    canvas = np.full((ch, cw, 3), 114, dtype=np.uint8)
    ox, oy = (cw - nw) // 2, (ch - nh) // 2
    canvas[oy:oy + nh, ox:ox + nw] = cv2.resize(bgr, (nw, nh))
    return canvas, r, ox, oy


def bin_name(size):
    for lo, hi in zip(BINS, BINS[1:]):
        if lo <= size < hi:
            return f'{lo:g}~{hi:g}' if hi < 1e8 else f'{lo:g}+'
    raise ValueError(size)


def size_of(box):
    return min(box[2] - box[0], box[3] - box[1])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--images', default='~/datasets/ppe_b_v1/test')
    ap.add_argument('--model640',
                    default='~/ppe_runs/acc_1224/yolo11n_640_ncnn_model')
    ap.add_argument('--model416',
                    default='~/ppe_runs/acc_1224/yolo11n_416x320_ncnn_model')
    ap.add_argument('--n', type=int, default=0, help='이미지 수, 0이면 전부')
    ap.add_argument('--out', type=Path, required=True)
    args = ap.parse_args()

    folder = Path(args.images).expanduser()
    d = json.loads((folder / '_annotations.coco.json').read_text())
    cats = {c['id']: c['name'] for c in d['categories']}
    by_img = {}
    for a in d['annotations']:
        x, y, w, h = a['bbox']
        if cats[a['category_id']] in CLASSES:
            by_img.setdefault(a['image_id'], []).append(
                (cats[a['category_id']], (x, y, x + w, y + h)))
    imgs = [i for i in d['images'] if i['id'] in by_img]
    if args.n:
        imgs = imgs[:args.n]

    models = {
        '640': (YOLO(str(Path(args.model640).expanduser()), task='detect'),
                (640, 640)),
        '416x320': (YOLO(str(Path(args.model416).expanduser()), task='detect'),
                    (320, 416)),
    }
    # (모델, 신뢰도, 클래스, 크기 구간) -> 개수
    gt_n, hit, pred_n, pred_ok = {}, {}, {}, {}

    def add(table, key):
        table[key] = table.get(key, 0) + 1

    for k, info in enumerate(imgs):
        bgr = cv2.imread(str(folder / info['file_name']))
        if bgr is None:
            raise SystemExit(f'이미지를 읽지 못함: {info["file_name"]}')
        base, r, bx, by = fit(bgr)
        for s in SCALES:
            canvas, _, _ = shrink(base, s)
            sx = (round(CANVAS[0] * s) / CANVAS[0])
            sy = (round(CANVAS[1] * s) / CANVAS[1])
            ox = (CANVAS[0] - round(CANVAS[0] * s)) // 2
            oy = (CANVAS[1] - round(CANVAS[1] * s)) // 2
            gts = [(c, ((b[0] * r + bx) * sx + ox, (b[1] * r + by) * sy + oy,
                        (b[2] * r + bx) * sx + ox, (b[3] * r + by) * sy + oy))
                   for c, b in by_img[info['id']]]
            for c, g in gts:
                add(gt_n, (c, bin_name(size_of(g))))
            for name, (model, imgsz) in models.items():
                boxes = model.predict(canvas, imgsz=imgsz, conf=min(CONFS),
                                      device='cpu', verbose=False)[0].boxes
                preds = sorted(zip(boxes.conf.tolist(), boxes.cls.tolist(),
                                   boxes.xyxy.tolist()), reverse=True)
                for conf in CONFS:
                    used = set()
                    for score, cls, box in preds:
                        if score < conf:
                            continue
                        cname = model.names[int(cls)]
                        best, best_iou = None, 0.5
                        for i, (c, g) in enumerate(gts):
                            v = iou(g, box)
                            if i not in used and c == cname and v >= best_iou:
                                best, best_iou = i, v
                        pkey = (name, conf, cname, bin_name(size_of(box)))
                        add(pred_n, pkey)
                        if best is not None:
                            used.add(best)
                            add(pred_ok, pkey)
                            add(hit, (name, conf, cname,
                                      bin_name(size_of(gts[best][1]))))
        if (k + 1) % 100 == 0:
            print(f'{k + 1}/{len(imgs)}', flush=True)

    out = args.out.expanduser()
    out.mkdir(parents=True, exist_ok=True)
    names = [bin_name(lo) for lo in BINS[:-1]]
    rows = []
    for m in models:
        for conf in CONFS:
            for c in CLASSES:
                for b in names:
                    rows.append({
                        'model': m, 'conf': conf, 'class': c, 'size_px': b,
                        'gt': gt_n.get((c, b), 0),
                        'hit': hit.get((m, conf, c, b), 0),
                        'pred': pred_n.get((m, conf, c, b), 0),
                        'pred_ok': pred_ok.get((m, conf, c, b), 0)})
    with open(out / 'counts.csv', 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    def total(m, conf, c, key, bins=names):
        return sum(r[key] for r in rows
                   if r['model'] == m and r['conf'] == conf
                   and r['class'] == c and r['size_px'] in bins)

    def pct(a, b):
        return f'{a / b:.1%}' if b else '-'

    lines = [f'이미지 {len(imgs)}장 × 축소 {SCALES}, 640×480 화면']
    for c in CLASSES:
        lines += ['', f'### {c} 재현율 (크기는 정답 px)', '',
                  '| 크기 px | 정답 수 | '
                  + ' | '.join(f'{m} @{v}' for v in CONFS for m in models)
                  + ' |',
                  '|---' * (2 + len(CONFS) * len(models)) + '|']
        for b in names + ['전체']:
            bins = names if b == '전체' else [b]
            n = total('640', CONFS[0], c, 'gt', bins)
            vals = [pct(total(m, v, c, 'hit', bins), n)
                    for v in CONFS for m in models]
            lines.append(f'| {b} | {n} | ' + ' | '.join(vals) + ' |')
    lines += ['', '### 정밀도 (전체 크기)', '',
              '| 모델 | 신뢰도 | head | helmet |', '|---|---|---|---|']
    for m in models:
        for v in CONFS:
            lines.append(f'| {m} | {v} | ' + ' | '.join(
                pct(total(m, v, c, 'pred_ok'), total(m, v, c, 'pred'))
                for c in CLASSES) + ' |')
    (out / 'summary.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')
    print('\n'.join(lines))
    print(f'결과: {out}')


if __name__ == '__main__':
    main()
