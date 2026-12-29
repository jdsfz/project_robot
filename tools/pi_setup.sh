#!/usr/bin/env bash
# 새 SD카드의 로봇 Pi 5 (Ubuntu 24.04 arm64) 설치. Pi 에서 일반 계정으로 실행 (sudo 는 안에서 씀).
#
#   sudo apt install -y git && git clone <저장소 주소> ~/project_robot
#   cd ~/project_robot && bash tools/pi_setup.sh [옵션]
#
#   --domain-id N     ~/.bashrc 에 ROS_DOMAIN_ID=N 을 넣음
#   --no-auto-update  자동 업데이트(apt-daily) 끔. 시연 중 전송이 느려지는 것을 막음
#   --no-powersave    Wi-Fi 절전 끔 (NetworkManager 설정, 재부팅 뒤 적용)
#   --no-yolo         Pi 인식용 YOLO 환경(~/venvs/yolo)을 만들지 않음
#   --dry-run         바꾸지 않고 실행할 명령만 보여 줌
#
# usb_cam 촬영 시각 수정판(tools/usb_cam_fix.sh)은 항상 빌드함. 인식 모델(NCNN)은 git 밖이라
# ~/ppe_runs/pi/ 에 따로 복사해야 함. 여러 번 실행해도 됨. 모터·서보·카메라는 움직이거나 켜지 않음.
# OS 굽기, Wi-Fi(5 GHz), SSH 는 먼저 해 두어야 함.
set -euo pipefail

ROS_APT_VER=1.3.0
ROS_APT_SHA=f31d84adf5054c7d60ded0e82c0f776a77ea33af53d08f40b9ad7c94cca55296
# Pi 인식용 YOLO 환경 (12-28 로봇 Pi 5 에서 동작한 판으로 고정). Ultralytics 는 AGPL-3.0
YOLO_VENV=$HOME/venvs/yolo
YOLO_TORCH=(torch==2.16.0 torchvision==0.29.2)
YOLO_PKGS=(ultralytics==8.4.264 ncnn==1.0.20261020 numpy==1.26.4 opencv-python==4.10.0.84)
YOLO_MODELS=(person_416x320_ncnn_model helmet_640_ncnn_model)  # config/perception_pi.yaml

# Raspbot_Lib: 제3자 사본 (MIT). 12-22 에 실물에서 쓴 커밋으로 고정
LIB_URL=https://github.com/nbourre/raspbotv2-lib
LIB_COMMIT=6c78061e7fa770ee26602f90fcfde3b19e344ed3
LIB_DEST=/usr/local/lib/python3.12/dist-packages/Raspbot_Lib

PACKAGES=(
  ros-jazzy-ros-base ros-dev-tools
  # 카메라와 압축 영상 토픽
  ros-jazzy-usb-cam ros-jazzy-image-transport-plugins ros-jazzy-tf2-ros
  # nav.launch.py 를 Pi 에서 돌릴 때. nav2_bringup 은 Gazebo 묶음을 끌어와서 노드만 받음
  ros-jazzy-nav2-map-server ros-jazzy-nav2-planner ros-jazzy-nav2-controller
  ros-jazzy-nav2-behaviors ros-jazzy-nav2-velocity-smoother ros-jazzy-nav2-bt-navigator
  ros-jazzy-nav2-lifecycle-manager ros-jazzy-nav2-navfn-planner
  ros-jazzy-nav2-regulated-pure-pursuit-controller ros-jazzy-nav2-costmap-2d
  python3-numpy python3-smbus i2c-tools v4l-utils iw git curl
  # usb_cam 수정판 빌드, YOLO 가상환경
  libavcodec-dev libavutil-dev libswscale-dev ffmpeg python3-venv
)

DRY=0 DOMAIN_ID='' NO_UPDATE=0 NO_POWERSAVE=0 YOLO=1
while (($#)); do
  case $1 in
    --domain-id) DOMAIN_ID=${2:?--domain-id 뒤에 숫자}; shift ;;
    --no-auto-update) NO_UPDATE=1 ;;
    --no-powersave) NO_POWERSAVE=1 ;;
    --no-yolo) YOLO=0 ;;
    --dry-run) DRY=1 ;;
    -h|--help) sed -n '2,16p' "$0"; exit 0 ;;
    *) echo "모르는 옵션: $1" >&2; exit 2 ;;
  esac
  shift
done

step() { printf '\n== %s\n' "$*"; }
die() { echo "중단: $*" >&2; exit 1; }
run() { if ((DRY)); then echo "+ $*"; else "$@"; fi; }
APT=(sudo env DEBIAN_FRONTEND=noninteractive apt-get -o DPkg::Lock::Timeout=600 -y)
# SD카드 오류 줄 수. 12-23 손상 때 'EXT4-fs error' 와 mmc0 'Tuning failed' 가 남음
card_errors() { sudo dmesg | grep -ciE 'ext4-fs error|mmc[0-9].*(tuning failed|i/o error)|i/o error.*mmcblk' || true; }

[[ -z $DOMAIN_ID ]] || [[ $DOMAIN_ID =~ ^[0-9]{1,3}$ && $DOMAIN_ID -le 101 ]] ||
  die "--domain-id 는 0~101"

WS=$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)
[[ -d $WS/src/raspbot_bringup && -f $WS/simulation/models/raspbot/make_raspbot.py ]] ||
  die "저장소 전체가 필요함 (clone 한 폴더에서 tools/pi_setup.sh 실행). 지금: $WS"

step '장비 확인'
if ((DRY)); then
  echo '(dry-run: 장비·SD카드 확인 건너뜀)'
else
  ((EUID != 0)) || die 'sudo 없이 일반 계정으로 실행'
  # shellcheck source=/dev/null
  . /etc/os-release
  [[ $ID == ubuntu && $VERSION_ID == 24.04 ]] || die "Ubuntu 24.04 가 아님: $PRETTY_NAME"
  [[ $(uname -m) == aarch64 ]] || die "arm64(Pi)가 아님: $(uname -m). PC 에서는 --dry-run 만"
  sudo -v
  n=$(card_errors)
  ((n == 0)) || die "SD카드 오류 ${n}줄 (sudo dmesg | grep -iE 'ext4|mmc'). 카드를 바꾼 뒤 다시"
  df -h /
fi

step 'ROS 2 apt 저장소'
if dpkg -s ros2-apt-source >/dev/null 2>&1 && ((!DRY)); then
  echo '이미 있음'
else
  run "${APT[@]}" update
  run "${APT[@]}" install curl software-properties-common
  run sudo add-apt-repository -y universe
  tmp=$(mktemp -d)
  trap 'rm -rf "$tmp"' EXIT
  deb=$tmp/ros2-apt-source.deb
  run curl -fsSL -o "$deb" \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/$ROS_APT_VER/ros2-apt-source_$ROS_APT_VER.noble_all.deb"
  ((DRY)) || echo "$ROS_APT_SHA  $deb" | sha256sum -c -
  run chmod 755 "$tmp"   # apt 의 _apt 계정이 읽을 수 있게
  run "${APT[@]}" install "$deb"
fi

step '패키지 설치 (시간이 걸림)'
run "${APT[@]}" update
# ROS 설치 전에 기본 패키지를 최신으로 (새 noble 이미지의 systemd 판 충돌 예방)
run "${APT[@]}" upgrade
run "${APT[@]}" install "${PACKAGES[@]}"

step 'Raspbot_Lib'
if ((!DRY)) && python3 -c 'from Raspbot_Lib import Raspbot' 2>/dev/null; then
  echo "이미 있음: $(python3 -c 'import Raspbot_Lib; print(Raspbot_Lib.__file__)')"
else
  lib=$(mktemp -d)
  run git clone -q "$LIB_URL" "$lib/repo"
  run git -C "$lib/repo" checkout -q "$LIB_COMMIT"
  run sudo install -d "$LIB_DEST"
  run sudo install -m 644 "$lib/repo/lib/Raspbot_Lib/__init__.py" \
    "$lib/repo/lib/Raspbot_Lib/Raspbot_Lib.py" "$LIB_DEST/"
  rm -rf "$lib"
fi

step '장치 권한 (다음 로그인부터)'
run sudo usermod -aG i2c,video,dialout "$(id -un)"

step 'usb_cam 촬영 시각 수정판 (~/usb_cam_ws)'
# apt 의 usb_cam 0.8.1 은 stamp 가 0~1초 과거 → B 인식이 STALE (12-28)
run bash "$WS/tools/usb_cam_fix.sh"

if ((YOLO)); then
  step "YOLO 환경 ($YOLO_VENV, 내려받기가 큼)"
  if ((!DRY)) && "$YOLO_VENV/bin/python" -c 'import torch, ultralytics, ncnn' 2>/dev/null; then
    echo '이미 있음'
  else
    [[ -x $YOLO_VENV/bin/pip ]] || run python3 -m venv "$YOLO_VENV"
    run "$YOLO_VENV/bin/pip" install -q "${YOLO_TORCH[@]}" \
      --index-url https://download.pytorch.org/whl/cpu
    run "$YOLO_VENV/bin/pip" install -q "${YOLO_PKGS[@]}"
  fi
fi

step '작업공간 빌드'
if ((DRY)); then
  echo "+ colcon build --packages-up-to raspbot_bringup robot_perception  ($WS)"
else
  set +u
  # shellcheck source=/dev/null
  source /opt/ros/jazzy/setup.bash
  set -u
  (cd "$WS" && colcon build --packages-up-to raspbot_bringup robot_perception)
fi

step '~/.bashrc'
add_line() {
  if ((DRY)); then echo "+ ~/.bashrc: $1"
  elif ! grep -qxF "$1" ~/.bashrc; then echo "$1" >> ~/.bashrc
  fi
}
add_line 'source /opt/ros/jazzy/setup.bash'
# 수정판 usb_cam 은 /opt/ros 뒤에 source 해야 적용됨
add_line '[ -f ~/usb_cam_ws/install/setup.bash ] && source ~/usb_cam_ws/install/setup.bash  # usb_cam 촬영 시각 수정판 (12-28)'
add_line "source \"$WS/install/setup.bash\""
if [[ -n $DOMAIN_ID ]]; then
  ((DRY)) || sed -i '/^export ROS_DOMAIN_ID=/d' ~/.bashrc
  add_line "export ROS_DOMAIN_ID=$DOMAIN_ID"
fi

if ((NO_UPDATE)); then
  step '자동 업데이트 끄기'
  run sudo systemctl disable --now apt-daily.timer apt-daily-upgrade.timer
  # 되돌리기: sudo systemctl enable --now apt-daily.timer apt-daily-upgrade.timer
  run sudo systemctl mask unattended-upgrades.service
fi

if ((NO_POWERSAVE)); then
  step 'Wi-Fi 절전 끄기'
  conf=/etc/NetworkManager/conf.d/zz-raspbot-powersave.conf
  if ((DRY)); then echo "+ $conf: wifi.powersave = 2"
  elif command -v nmcli >/dev/null; then
    printf '[connection]\nwifi.powersave = 2\n' | sudo tee "$conf" >/dev/null
  else
    echo 'NetworkManager 가 없음 (서버 이미지). 손으로: sudo iw dev wlan0 set power_save off'
  fi
fi

step '확인'
if ((DRY)); then echo '(dry-run: 확인 건너뜀)'; exit 0; fi
fail=0
check() {  # 이름, 명령
  if eval "$2" >/dev/null 2>&1; then echo "  통과  $1"; else echo "  실패  $1"; fail=1; fi
}
check 'Raspbot_Lib import' 'python3 -c "from Raspbot_Lib import Raspbot"'
check '빌드 결과 (real.launch.py)' "test -e '$WS/install/raspbot_bringup/share/raspbot_bringup/launch/real.launch.py'"
check '카메라 /dev/video0' 'test -e /dev/video0'
check '모터 보드 I2C 0x2b (i2c-1)' 'grep -qw 2b <<<"$(sudo i2cdetect -y 1)"'
check 'SD카드 오류 0줄' '[[ $(card_errors) == 0 ]]'
check 'usb_cam 수정판' "test -e ~/usb_cam_ws/install/usb_cam && grep -q 'tv_usec;' ~/usb_cam_ws/src/usb_cam/include/usb_cam/utils.hpp"
((YOLO)) && check 'YOLO import' "'$YOLO_VENV/bin/python' -c 'import torch, ultralytics, ncnn'"
if ((YOLO)); then
  for m in "${YOLO_MODELS[@]}"; do
    [[ -d $HOME/ppe_runs/pi/$m ]] || echo "  없음  ~/ppe_runs/pi/$m  (git 밖. 다른 PC 에서 복사)"
  done
fi

echo
if ((fail)); then
  echo '실패 항목 확인. /dev/i2c-1 이 없으면 /boot/firmware/config.txt 에 dtparam=i2c_arm=on'
fi
echo '다음: sudo reboot → 다시 접속 → sudo dmesg | grep -ci "ext4-fs error" 가 0 인지'
echo '      → ros2 launch raspbot_bringup real.launch.py mock:=true (모터 없이) → mock 없이'
if ((YOLO)); then
  echo '인식: export PYTHONPATH=$PYTHONPATH:~/venvs/yolo/lib/python3.12/site-packages'
  echo '      C=$(ros2 pkg prefix --share robot_perception)/config'
  echo '      ros2 run robot_perception perception_node --ros-args --params-file $C/perception.yaml \'
  echo '        --params-file $C/perception_real.yaml --params-file $C/perception_pi.yaml -p use_sim_time:=false'
fi
exit "$fail"
