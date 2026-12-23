"""
Pi에서 안전모 모델 한 개의 장당 추론 시간을 잰다 (CPU).

사용 예
    python pi_bench.py --kind yolo --weights yolo11n.pt --images images
    python pi_bench.py --kind rfdetr --weights rfdetr_s_v1.pth --images images
"""

import argparse
from pathlib import Path
import statistics
import time

from PIL import Image


def load(kind, weights):
    if kind == 'yolo':
        from ultralytics import YOLO
        model = YOLO(weights, task='detect')
        return lambda im: len(model.predict(
            im, imgsz=640, conf=0.5, device='cpu', verbose=False)[0].boxes)
    from rfdetr import RFDETRSmall
    model = RFDETRSmall(pretrain_weights=weights, device='cpu')
    return lambda im: len(model.predict(im, threshold=0.5))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('--kind', choices=('yolo', 'rfdetr'), required=True)
    ap.add_argument('--weights', required=True)
    ap.add_argument('--images', type=Path, required=True)
    args = ap.parse_args()
    args.weights = str(Path(args.weights).resolve())   # rfdetr는 이름만 주면 캐시를 찾음

    images = [Image.open(p).convert('RGB')
              for p in sorted(args.images.glob('*.jpg'))]
    if not images:
        raise SystemExit(f'no jpg in {args.images}')
    predict = load(args.kind, args.weights)
    for im in images[:2]:   # 첫 호출 준비 시간은 빼기
        predict(im)

    ms, boxes = [], 0
    for im in images:
        t = time.perf_counter()
        boxes += predict(im)
        ms.append((time.perf_counter() - t) * 1000)
    ms.sort()
    median = statistics.median(ms)
    print(f'{args.kind} {args.weights}: images={len(ms)} boxes={boxes}')
    print(f'median={median:.0f} ms  p90={ms[int(len(ms) * 0.9)]:.0f} ms  '
          f'max={ms[-1]:.0f} ms  fps={1000 / median:.2f}')


if __name__ == '__main__':
    main()
