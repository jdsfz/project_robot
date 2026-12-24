#!/bin/bash
# 로봇 Pi 5 한 번에 설치 (A). 새 SD 카드에 Ubuntu 24.04 를 굽고 Wi-Fi·SSH 를 연 뒤, Pi 에서 실행.
#
#   curl -fsSLO https://raw.githubusercontent.com/jdsfz/project_robot/main/tools/pi_setup/pi_setup.sh
#   bash pi_setup.sh            # sudo 비밀번호를 한 번 물음
#
# 하는 일 (다시 실행해도 됨, 이미 된 단계는 건너뜀):
#   1 ROS 2 Jazzy 저장소 등록   2 ROS·Nav2·usb_cam·도구 설치   3 Raspbot_Lib(제3자 사본, 커밋·sha256 고정)
#   4 i2c·video 그룹             5 Wi-Fi 절전 끔                 6 저장소 받기·빌드·.venv   7 ~/.bashrc   8 점검
# 선택: PI_NO_AUTO_UPDATE=1 이면 자동 업데이트(apt-daily, unattended-upgrades)를 끔 (시연 중 apt 가 도는 것 방지)
# 하지 않는 일: 전체 apt upgrade, 호스트명·ROS_DOMAIN_ID 변경, 비밀번호·Wi-Fi 설정 변경
set -euo pipefail

REPO_URL=${REPO_URL:-https://github.com/jdsfz/project_robot.git}
WS=${WS:-$HOME/project_robot}
LIB_COMMIT=6c78061e7fa770ee26602f90fcfde3b19e344ed3   # nbourre/raspbotv2-lib (12-22·12-23 설치와 같음)
LIB_URL=https://raw.githubusercontent.com/nbourre/raspbotv2-lib/$LIB_COMMIT/lib/Raspbot_Lib
LIB_DIR=/usr/local/lib/python3.12/dist-packages/Raspbot_Lib
declare -A LIB_SHA=(
  [Raspbot_Lib.py]=c135950d1ae178dfc7f28e859140a203e2e16de912af0c9c6b1e09b2822ce7d2
  [__init__.py]=f23784e2b3e23bbbbf28708a6d1ba2d072a1bee4e10020b4dd3b83b140a1aafc
)
APT_PKGS=(ros-jazzy-ros-base ros-dev-tools ros-jazzy-navigation2 ros-jazzy-usb-cam
          ros-jazzy-image-transport-plugins ros-jazzy-teleop-twist-keyboard
          python3-numpy python3-smbus python3.12-venv i2c-tools v4l-utils iw git curl)

step() { echo; echo "=== $*"; }
die() { echo "멈춤: $*" >&2; exit 1; }

# 0. 확인
[ "$(id -u)" -ne 0 ] || die "root 말고 로봇 계정으로 실행하세요 (sudo 는 스크립트가 필요할 때만 씀)"
. /etc/os-release
[ "${VERSION_CODENAME:-}" = noble ] || die "Ubuntu 24.04(noble)가 아님: ${PRETTY_NAME:-?}"
[ "$(uname -m)" = aarch64 ] || echo "경고: aarch64 가 아님($(uname -m)). Pi 가 맞는지 확인"
sudo -v

step "1 ROS 2 저장소"
if [ -f /etc/apt/sources.list.d/ros2.sources ] || [ -f /etc/apt/sources.list.d/ros2.list ]; then
  echo "이미 등록됨"
else
  sudo apt-get update
  sudo apt-get install -y software-properties-common curl
  sudo add-apt-repository -y universe
  ver=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
        | grep -F '"tag_name"' | awk -F'"' '{print $4}')
  [ -n "$ver" ] || die "ros-apt-source 버전을 못 읽음 (인터넷 확인)"
  curl -fsSL -o /tmp/ros2-apt-source.deb \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/$ver/ros2-apt-source_${ver}.noble_all.deb"
  sudo dpkg -i /tmp/ros2-apt-source.deb
fi

step "2 패키지 설치 (전체 upgrade 안 함)"
sudo apt-get update
sudo apt-get install -y "${APT_PKGS[@]}"

step "3 Raspbot_Lib ($LIB_COMMIT)"
sudo mkdir -p "$LIB_DIR"
for f in "${!LIB_SHA[@]}"; do
  if [ -f "$LIB_DIR/$f" ] && echo "${LIB_SHA[$f]}  $LIB_DIR/$f" | sha256sum -c --status; then
    echo "$f 이미 맞음"; continue
  fi
  curl -fsSL -o "/tmp/$f" "$LIB_URL/$f"
  echo "${LIB_SHA[$f]}  /tmp/$f" | sha256sum -c --status || die "$f sha256 불일치 (받은 파일이 고정한 커밋과 다름)"
  sudo install -m 644 "/tmp/$f" "$LIB_DIR/$f"
  echo "$f 설치"
done

step "4 그룹 (i2c: 모터 보드, video: 카메라·vcgencmd)"
for g in i2c video; do
  if id -nG "$USER" | tr ' ' '\n' | grep -qx "$g"; then echo "$g 이미 있음"
  else sudo usermod -aG "$g" "$USER"; echo "$g 추가 (다시 로그인해야 적용)"; fi
done

step "5 Wi-Fi 절전 끔 (NetworkManager wifi.powersave=2, B 협업요청 A-2.5 #2)"
conf=/etc/NetworkManager/conf.d/99-wifi-powersave-off.conf
if [ -f "$conf" ]; then echo "이미 있음"
else
  printf '[connection]\nwifi.powersave = 2\n' | sudo tee "$conf" >/dev/null
  echo "설정 씀. 다음 재부팅부터 확실히 적용 (지금 연결은 끊지 않음)"
fi

if [ "${PI_NO_AUTO_UPDATE:-0}" = 1 ]; then
  step "5-1 자동 업데이트 끔 (선택)"
  sudo systemctl disable --now apt-daily.timer apt-daily-upgrade.timer unattended-upgrades.service 2>/dev/null || true
  echo "되돌리기: sudo systemctl enable --now apt-daily.timer apt-daily-upgrade.timer unattended-upgrades.service"
fi

step "6 저장소·빌드·.venv ($WS)"
if [ -d "$WS/.git" ]; then git -C "$WS" pull --ff-only
else git clone "$REPO_URL" "$WS"; fi
set +u; source /opt/ros/jazzy/setup.bash; set -u
(cd "$WS" && colcon build --packages-select project_robot_interfaces raspbot_bringup)
[ -x "$WS/.venv/bin/python" ] || python3 -m venv --system-site-packages "$WS/.venv"

step "7 ~/.bashrc"
mark='# project_robot (pi_setup.sh)'
if grep -qF "$mark" ~/.bashrc; then echo "이미 있음"
else
  printf '\n%s\nsource /opt/ros/jazzy/setup.bash\n[ -f %s/install/setup.bash ] && source %s/install/setup.bash\n' \
    "$mark" "$WS" "$WS" >> ~/.bashrc
  echo "추가 (ROS_DOMAIN_ID 는 팀이 정한 값을 따로 넣으세요)"
fi

step "8 점검"
ok=1
check() { if eval "$2" >/dev/null 2>&1; then echo "OK   $1"; else echo "실패 $1"; ok=0; fi; }
set +u; source "$WS/install/setup.bash"; set -u
check "ROS Jazzy"            "[ -f /opt/ros/jazzy/setup.bash ]"
check "raspbot_bringup 빌드" "ros2 pkg prefix raspbot_bringup"
check "Nav2·usb_cam"         "ros2 pkg prefix nav2_bt_navigator && ros2 pkg prefix usb_cam"
check "Raspbot_Lib import"   "$WS/.venv/bin/python -c 'import Raspbot_Lib, rclpy'"
check "모터 보드 0x2b"       "sudo i2cdetect -y 1 | grep -qw 2b"
check "카메라 /dev/video0"   "[ -e /dev/video0 ]"
echo "Wi-Fi 절전: $(iw dev 2>/dev/null | awk '/Interface/{print $2; exit}' | xargs -r -I{} iw dev {} get power_save 2>/dev/null || echo 확인 못함)"
echo
if [ $ok = 1 ]; then echo "끝. 다시 로그인(또는 재부팅)한 뒤: ros2 launch raspbot_bringup real.launch.py"
else echo "실패한 줄이 있습니다. 위 출력을 확인하세요."; exit 1; fi
