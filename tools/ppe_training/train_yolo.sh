#!/usr/bin/env bash
# YOLO nano 안전모 모델(head·helmet) 학습 후 test 평가. 준비: README "7. YOLO11n 비교 학습"
# 사용: tools/ppe_training/train_yolo.sh [실행 이름] [가중치]   (기본 yolo11n_v1 yolo11n.pt)
set -euo pipefail

NAME=${1:-yolo11n_v1}
MODEL=${2:-yolo11n.pt}
YOLO=$HOME/venvs/yolo/bin/yolo
DATA=$HOME/datasets/ppe_b_v1_yolo/data.yaml
RUNS=$HOME/ppe_runs
WEIGHTS=$RUNS/yolo_weights

if [ -e "$RUNS/$NAME" ]; then
    echo "이미 있습니다: $RUNS/$NAME (다른 실행 이름을 주세요)" >&2
    exit 1
fi

# Ultralytics가 내려받는 파일이 저장소에 생기지 않게 가중치 폴더에서 실행
cd "$WEIGHTS"
"$YOLO" detect train model="$MODEL" data="$DATA" \
    epochs=30 imgsz=640 batch=16 seed=0 project="$RUNS" name="$NAME"
"$YOLO" detect val model="$RUNS/$NAME/weights/best.pt" data="$DATA" \
    split=test project="$RUNS" name="${NAME}_test"
