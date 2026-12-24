"""
학습한 RF-DETR 모델을 COCO 형식 데이터셋 한 split으로 평가한다.

클래스별 COCO AP와, 지정한 신뢰도 기준에서의 클래스별 정밀도·재현율
(IoU 0.5, 같은 클래스끼리 높은 점수부터 짝짓기)을 출력합니다.
`--predictions`에 COCO 결과 json을 주면 추론하지 않고 그 예측을 같은 방법으로
채점합니다(YOLO 비교: predict_yolo.py).
공개 자료 점수는 참고용이며 T-B-02·09 지표는 직접 촬영 평가 세트로만 냅니다.

    ~/venvs/ppe-train/bin/python tools/ppe_training/evaluate.py \\
        --weights ~/ppe_runs/rfdetr_s_v1/checkpoint_best_ema.pth \\
        --data ~/datasets/ppe_b_v1 --split test
"""

import argparse
import contextlib
import io
import json
from pathlib import Path

import numpy as np

ANN = '_annotations.coco.json'


def iou(a, b):
    """a: (4,) xyxy, b: (N, 4) xyxy → (N,)."""
    x1 = np.maximum(a[0], b[:, 0])
    y1 = np.maximum(a[1], b[:, 1])
    x2 = np.minimum(a[2], b[:, 2])
    y2 = np.minimum(a[3], b[:, 3])
    inter = np.clip(x2 - x1, 0, None) * np.clip(y2 - y1, 0, None)
    area = lambda r: (r[..., 2] - r[..., 0]) * (r[..., 3] - r[..., 1])
    return inter / (area(a) + area(b) - inter + 1e-9)


def match_counts(gts, preds, thr):
    """gts: {img: [(cls, xyxy)]}, preds: {img: [(cls, score, xyxy)]}."""
    tp, fp, fn = {}, {}, {}
    for img in gts.keys() | preds.keys():
        for c in {g[0] for g in gts.get(img, [])} | {
                p[0] for p in preds.get(img, [])}:
            g = np.array([b for k, b in gts.get(img, []) if k == c]
                         ).reshape(-1, 4)
            p = sorted([(s, b) for k, s, b in preds.get(img, [])
                        if k == c and s >= thr], key=lambda x: -x[0])
            used = np.zeros(len(g), bool)
            for _, b in p:
                if len(g):
                    o = iou(np.array(b), g)
                    o[used] = 0
                    j = int(o.argmax())
                    if o[j] >= 0.5:
                        used[j] = True
                        tp[c] = tp.get(c, 0) + 1
                        continue
                fp[c] = fp.get(c, 0) + 1
            fn[c] = fn.get(c, 0) + int((~used).sum())
    return tp, fp, fn


def predict_rfdetr(args, gt, cats, split):
    import rfdetr
    from PIL import Image

    model = getattr(rfdetr, args.model)(
        pretrain_weights=str(args.weights.expanduser()))
    names = list(model.class_names)   # 예측 class_id → 이름
    name_to_cat = {n: i for i, n in cats.items()}
    print(f'model classes: {names}, dataset classes: {cats}')

    dets = []
    img_ids = gt.getImgIds()
    for k in range(0, len(img_ids), args.batch):
        infos = gt.loadImgs(img_ids[k:k + args.batch])
        imgs = [Image.open(split / i['file_name']).convert('RGB')
                for i in infos]
        out = model.predict(imgs, threshold=0.01)
        out = out if isinstance(out, list) else [out]
        for info, d in zip(infos, out):
            for (x1, y1, x2, y2), c, s in zip(d.xyxy, d.class_id,
                                               d.confidence):
                name = names[int(c)] if int(c) < len(names) else None
                if name not in name_to_cat:
                    continue
                dets.append({'image_id': info['id'],
                             'category_id': name_to_cat[name],
                             'bbox': [float(x1), float(y1),
                                      float(x2 - x1), float(y2 - y1)],
                             'score': float(s)})
    return dets


def main():
    ap = argparse.ArgumentParser()
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument('--weights', type=Path)
    src.add_argument('--predictions', type=Path, help='채점할 COCO 결과 json')
    ap.add_argument('--data', type=Path, required=True)
    ap.add_argument('--split', default='test')
    ap.add_argument('--model', default='RFDETRSmall')
    ap.add_argument('--thresholds', default='0.3,0.5,0.7')
    ap.add_argument('--batch', type=int, default=8)
    ap.add_argument('--out', type=Path, help='예측 결과 COCO json 저장 경로')
    args = ap.parse_args()

    from pycocotools.coco import COCO
    from pycocotools.cocoeval import COCOeval

    split = args.data.expanduser() / args.split
    with contextlib.redirect_stdout(io.StringIO()):
        gt = COCO(str(split / ANN))
    cats = {c['id']: c['name'] for c in gt.loadCats(gt.getCatIds())}
    img_ids = gt.getImgIds()

    if args.predictions:
        dets = json.loads(args.predictions.expanduser().read_text())
    else:
        dets = predict_rfdetr(args, gt, cats, split)
    if args.out:
        args.out.expanduser().write_text(json.dumps(dets))

    print(f'\n== {args.split}: images={len(img_ids)} '
          f'gt boxes={len(gt.getAnnIds())} predictions={len(dets)}')
    dt = gt.loadRes(dets) if dets else None
    for cid, cname in [(None, 'all')] + list(cats.items()):
        e = COCOeval(gt, dt, 'bbox')
        if cid is not None:
            e.params.catIds = [cid]
        with contextlib.redirect_stdout(io.StringIO()):
            e.evaluate()
            e.accumulate()
            e.summarize()
        s = e.stats
        print(f'{cname:>7}: AP50-95 {s[0]:.3f}  AP50 {s[1]:.3f}  '
              f'AP_small {s[3]:.3f}  AP_medium {s[4]:.3f}  '
              f'AP_large {s[5]:.3f}')

    gts, preds = {}, {}
    for a in gt.loadAnns(gt.getAnnIds()):
        x, y, w, h = a['bbox']
        gts.setdefault(a['image_id'], []).append(
            (a['category_id'], [x, y, x + w, y + h]))
    for d in dets:
        x, y, w, h = d['bbox']
        preds.setdefault(d['image_id'], []).append(
            (d['category_id'], d['score'], [x, y, x + w, y + h]))
    print('\n신뢰도 기준별 (IoU 0.5)')
    for thr in (float(t) for t in args.thresholds.split(',')):
        tp, fp, fn = match_counts(gts, preds, thr)
        row = []
        for cid, cname in cats.items():
            t, f, n = tp.get(cid, 0), fp.get(cid, 0), fn.get(cid, 0)
            p = t / (t + f) if t + f else 0.0
            r = t / (t + n) if t + n else 0.0
            row.append(f'{cname} P {p:.3f} R {r:.3f} (놓침 {n})')
        print(f'  thr {thr:.2f}: ' + ' | '.join(row))


if __name__ == '__main__':
    main()
