#!/usr/bin/env bash
# 교실 월드 배치 편집기: Gazebo 를 띄우고, 마우스로 옮긴 뒤 이 터미널에서 Enter 를 치면 저장.
#   실행: simulation/examples/classroom/edit_layout.sh
#   옮길 수 있는 것: 작업자(사람+안전모), 충전소, 안전모 보관함, 대기 구역(= 로봇 시작 위치)
#   저장하면 make_classroom.py 의 숫자가 바뀌고 classroom.sdf 가 다시 만들어짐 (save_layout.py)
set -e
cd "$(dirname "$0")"
command -v gz >/dev/null || source /opt/ros/jazzy/setup.bash

# 같은 PC 의 다른 시뮬과 섞이지 않게 이 실행만의 통신 구역을 씀
export GZ_PARTITION="layout_${USER}_$$"

python3 make_classroom.py >/dev/null           # 지금 make_classroom.py 대로 월드를 새로 만들고 시작
setsid gz sim -r classroom.sdf >/dev/null 2>&1 &
GZ_PGID=$!
trap 'kill -- -$GZ_PGID 2>/dev/null; wait $GZ_PGID 2>/dev/null || true' EXIT   # 이 스크립트가 띄운 Gazebo 만 끄고 다 꺼질 때까지 기다림

echo "Gazebo 를 띄웠어요. 창에서 물체를 마우스로 옮기세요 (위쪽 '이동' 도구 → 끌기, 회전은 '회전' 도구)."
while true; do
  read -rp "Enter = 지금 배치 저장, q = 끝내기 > " ans
  [ "$ans" = q ] && break
  python3 save_layout.py && echo "저장 완료. 계속 옮기고 다시 Enter 를 쳐도 돼요."
done
echo "Gazebo 를 끕니다. 저장한 배치는 다음 실행(sim.launch.py 포함)부터 나와요."
