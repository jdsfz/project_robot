"""
RF-DETR로 person·head·helmet 검출 모델을 학습한다 (상세설계서 6.4절 후보 1).

    ~/venvs/ppe-train/bin/python tools/ppe_training/train.py \\
        --data ~/datasets/ppe_b_v1 --out ~/ppe_runs/rfdetr_s_v1 --epochs 30

--smoke는 짧게(1 epoch) 돌려 학습이 끝까지 도는지만 봅니다.
학습 결과(가중치)는 git에 넣지 않습니다.
"""

import argparse
from pathlib import Path
import time

MODELS = {'small': 'RFDETRSmall', 'medium': 'RFDETRMedium',
          'nano': 'RFDETRNano'}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--data', type=Path, required=True)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--model', choices=sorted(MODELS), default='small')
    ap.add_argument('--epochs', type=int, default=30)
    ap.add_argument('--batch-size', type=int, default=4)
    ap.add_argument('--grad-accum', type=int, default=4)
    ap.add_argument('--smoke', action='store_true')
    args = ap.parse_args()

    import rfdetr
    import torch
    if not torch.cuda.is_available():
        raise SystemExit('CUDA not available: check ~/venvs/ppe-train')

    model = getattr(rfdetr, MODELS[args.model])()
    epochs = 1 if args.smoke else args.epochs
    t0 = time.time()
    model.train(
        dataset_dir=str(args.data.expanduser()),
        output_dir=str(args.out.expanduser()),
        epochs=epochs,
        batch_size=args.batch_size,
        grad_accum_steps=args.grad_accum,
        device='cuda',
        notes={'data': str(args.data), 'model': args.model,
               'classes': ['person', 'head', 'helmet']},
    )
    print(f'done: {epochs} epoch(s) in {time.time() - t0:.0f}s '
          f'-> {args.out}')


if __name__ == '__main__':
    main()
