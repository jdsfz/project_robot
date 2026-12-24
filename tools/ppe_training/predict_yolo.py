"""
YOLO 모델(.pt 또는 NCNN 폴더)의 예측을 COCO 결과 json으로 저장한다.

채점은 RF-DETR과 같은 방법이 되도록 evaluate.py --predictions로 합니다.
YOLO 가상환경에서 실행합니다(README 10절).

    ~/venvs/yolo/bin/python tools/ppe_training/predict_yolo.py \\
        --weights ~/ppe_runs/acc/yolo11n_416x320_ncnn_model --size 416x320 \\
        --data ~/datasets/ppe_b_v1 --split test --out pred.json
"""

import argparse
import json
from pathlib import Path

ANN = '_annotations.coco.json'


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('--weights', type=Path, required=True)
    ap.add_argument('--data', type=Path, required=True)
    ap.add_argument('--split', default='test')
    ap.add_argument('--size', default='640', help='정사각형 크기 또는 가로x세로')
    ap.add_argument('--out', type=Path, required=True)
    args = ap.parse_args()

    from ultralytics import YOLO

    split = args.data.expanduser() / args.split
    coco = json.loads((split / ANN).read_text(encoding='utf-8'))
    name_to_cat = {c['name']: c['id'] for c in coco['categories']}
    w, _, h = args.size.partition('x')
    imgsz = [int(h), int(w)] if h else int(w)   # ultralytics는 (세로, 가로)

    model = YOLO(str(args.weights.expanduser()), task='detect')
    dets = []
    for img in coco['images']:
        r = model.predict(str(split / img['file_name']), imgsz=imgsz,
                          conf=0.01, device='cpu', verbose=False)[0]
        for (x1, y1, x2, y2), c, s in zip(r.boxes.xyxy.tolist(),
                                           r.boxes.cls.tolist(),
                                           r.boxes.conf.tolist()):
            dets.append({'image_id': img['id'],
                         'category_id': name_to_cat[r.names[int(c)]],
                         'bbox': [x1, y1, x2 - x1, y2 - y1], 'score': s})
    args.out.expanduser().write_text(json.dumps(dets))
    print(f'images={len(coco["images"])} predictions={len(dets)}')


if __name__ == '__main__':
    main()
