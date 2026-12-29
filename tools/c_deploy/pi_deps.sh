#!/usr/bin/env bash
# C 임무에 필요한 apt 패키지만 준비 (Ubuntu 24.04 arm64, ROS 2 Jazzy). C 제안, A·B 미합의.
#
# 기존 설치(tools/pi_setup.sh 또는 tools/pi_setup/pi_setup.sh)를 먼저 끝낸 뒤 일반 계정에서 실행.
#
#   bash tools/c_deploy/pi_deps.sh [--device-only] [--install]
#
#   (옵션 없음)     실행할 명령만 보여 주고 아무것도 바꾸지 않음
#   --install       실제로 apt-get update 와 install 을 실행 (sudo)
#   --device-only   조회 응답기(tools/c_deploy/device.py)만 쓰는 장비용 최소 목록
#   -h, --help      이 도움말
#
# 빌드(tools/c_deploy/release.py), 저장소 받기, 설정 변경, 서비스 등록, 노드 실행은 하지 않음.
set -euo pipefail

# 조회 응답기: rclpy 와 devices.json 이 지켜보는 메시지 형식, psutil
DEVICE_PACKAGES=(
  ros-jazzy-ros-base
  ros-jazzy-rclpy ros-jazzy-ament-index-python ros-jazzy-rosidl-runtime-py
  ros-jazzy-action-msgs ros-jazzy-geometry-msgs ros-jazzy-nav-msgs ros-jazzy-sensor-msgs
  ros-jazzy-std-msgs ros-jazzy-tf2-msgs
  python3-psutil
)
# colcon 으로 project_robot_interfaces · robot_perception · robot_mission 을 빌드하고 쓸 때
BUILD_PACKAGES=(
  ros-dev-tools build-essential cmake python3-setuptools
  ros-jazzy-ament-cmake ros-jazzy-rosidl-default-generators ros-jazzy-rosidl-default-runtime
  ros-jazzy-builtin-interfaces ros-jazzy-launch ros-jazzy-launch-ros ros-jazzy-nav2-msgs
  ros-jazzy-rcl-interfaces ros-jazzy-rosgraph-msgs ros-jazzy-std-srvs ros-jazzy-tf2-ros
  python3-numpy python3-opencv python3-yaml
)

usage() { sed -n '2,13p' "$0"; }
die() { echo "중단: $*" >&2; exit 1; }

INSTALL=0 DEVICE_ONLY=0
while (($#)); do
  case $1 in
    --install) INSTALL=1 ;;
    --device-only) DEVICE_ONLY=1 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "모르는 옵션: $1" >&2; usage >&2; exit 2 ;;
  esac
  shift
done

PACKAGES=("${DEVICE_PACKAGES[@]}")
((DEVICE_ONLY)) || PACKAGES+=("${BUILD_PACKAGES[@]}")

APT=(apt-get -o DPkg::Lock::Timeout=600)
# 목록의 이미 설치된 패키지는 올리지 않고, 제거가 필요하면 멈춤
KEEP=(--no-upgrade --no-remove)
if ((!INSTALL)); then
  echo '(dry-run: 아무것도 바꾸지 않음. 설치하려면 --install)'
  echo "+ sudo ${APT[*]} update"
  echo "+ sudo ${APT[*]} install -y ${KEEP[*]} ${PACKAGES[*]}"
  exit 0
fi

((EUID != 0)) || die 'sudo 없이 일반 계정으로 실행'
# shellcheck source=/dev/null
. /etc/os-release
[[ ${ID:-} == ubuntu && ${VERSION_ID:-} == 24.04 ]] || die "Ubuntu 24.04 가 아님: ${PRETTY_NAME:-?}"
[[ $(uname -m) == aarch64 ]] || die "arm64(Pi)가 아님: $(uname -m)"
[[ -f /opt/ros/jazzy/setup.bash ]] || die 'ROS 2 Jazzy 가 없음. 기존 설치 스크립트를 먼저 끝낼 것'

sudo "${APT[@]}" update
sudo "${APT[@]}" install -y "${KEEP[@]}" "${PACKAGES[@]}"
echo '패키지 준비 끝. 빌드와 실행은 하지 않음 (tools/c_deploy/README.md)'
