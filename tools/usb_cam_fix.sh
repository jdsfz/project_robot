#!/usr/bin/env bash
# ros-jazzy-usb-cam 0.8.1의 촬영 시각 오류를 고친 판을 ~/usb_cam_ws에 빌드한다 (12-28, B).
# utils.hpp가 tv_usec를 1000으로 나눠 stamp가 노드를 켠 순간의 소수 초만큼 과거가 됨.
# 시스템 패키지는 그대로 둔다. 빌드 뒤에는 /opt/ros 다음, project_robot 앞에 source:
#   source ~/usb_cam_ws/install/setup.bash
set -eo pipefail
WS="${1:-$HOME/usb_cam_ws}"
F="$WS/src/usb_cam/include/usb_cam/utils.hpp"
mkdir -p "$WS/src"
[ -d "$WS/src/usb_cam" ] ||
  git clone -q --depth 1 --branch 0.8.1 https://github.com/ros-drivers/usb_cam.git "$WS/src/usb_cam"
sed -i 's|epoch_time\.tv_usec / 1000\.0;|epoch_time.tv_usec;|' "$F"
grep -q 'epoch_time.tv_sec \* 1000000 + epoch_time.tv_usec;' "$F" ||
  { echo "고칠 줄을 찾지 못함: $F" >&2; exit 1; }
source /opt/ros/jazzy/setup.bash
cd "$WS"
MAKEFLAGS=-j2 colcon build --packages-select usb_cam \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
echo "완료. source $WS/install/setup.bash"
