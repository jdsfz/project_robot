#!/bin/bash
# Pi 카메라 실시간 사람·안전모 인식 (PC 에서 실행, 끄기: Ctrl+C 한 번)
# 필요: B 학습 환경 ~/venvs/ppe-train, 모델 ~/ppe_runs/rfdetr_s_v1 (git 밖)
PI=${PI:-robot-pi@192.168.200.130}
PY=${PY:-$HOME/venvs/ppe-train/bin/python}
HERE=$(cd "$(dirname "$0")" && pwd)
if pgrep -f pi_live_view/live_ppe.py >/dev/null; then
  echo "이미 켜져 있음. 브라우저에서 http://localhost:8090 을 보세요 (다시 켜려면 그 창에서 Ctrl+C 먼저)"; exit 1
fi
echo "Pi 비밀번호를 입력하세요"
ssh "$PI" "v4l2-ctl -d /dev/video0 --set-fmt-video=width=640,height=480,pixelformat=MJPG --stream-mmap --stream-to=/dev/stdout 2>/dev/null" \
  | "$PY" "$HERE/live_ppe.py" 2> >(grep -v -E "rf-detr|^\s*$|terminate called" >&2)
