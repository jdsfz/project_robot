#!/usr/bin/env bash
# 격리 시뮬 통합 확인 (Gazebo 전용, 실물 없음). 저장소의 build/·install/ 은 건드리지 않는다.
#   bash test/C/iso_sim.sh build                사본을 만들고 빌드 (소스를 바꿨으면 다시)
#                                               ISO_REF=HEAD 를 주면 커밋된 소스로, 없으면 작업 트리로
#   bash test/C/iso_sim.sh real-b               실제 B 인식 + C 시연 왕복 (tools/demo_front/run.sh auto swap) + 관측 증거 검사
#   bash test/C/iso_sim.sh tc15 [probe 인자]    T-C-15: 이동 중 C 강제 종료 → A 독립 정지 (tc15_probe.py --help)
#   bash test/C/iso_sim.sh slow [demo|strict]  느린 시뮬에서 관측 수신 한도 2 s(시연)와 1 s 비교 (slow_probe.py). 없으면 둘 다
# 환경 변수: ISO_WORK(~/ppe_runs/iso_sim) ISO_DOMAIN(102) OUT(결과 폴더, 새 폴더여야 함)
#   B_ENTRYPOINT·GZ_FLAGS·C_DEMO_CAMERA_HZ·D_CCTV·ZONES_FILE 은 real-b 에서 run.sh 로 넘긴다 (검사는 run.sh).
#   상대 경로 ZONES_FILE 은 사본(ws) 기준: ZONES_FILE=src/robot_perception/config/zones_classroom.yaml (기록만, 출동에 안 쓰임)
# 기본 102: 단위 시험이 85~100(성능 모니터 시험 93)을 쓰므로 피한다. 102 이상은 UDP 포트가 리눅스 임시 포트 범위(32768~)와
#   겹쳐 드물게 포트를 못 잡을 수 있다. 그때는 ISO_DOMAIN 을 바꾼다.
# 도메인·파티션·포트는 C 가 시험용으로 고른 값 (다른 파트 미합의). 한 번에 하나만 돌린다: Gazebo 두 개면 시간 측정이 틀어진다.
set -eo pipefail
SRC=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
WORK=${ISO_WORK:-$HOME/ppe_runs/iso_sim}; WS=$WORK/ws
MODE=${1:-}; shift || true
case $MODE in build|real-b|tc15|slow) ;; *) sed -n '2,13p' "${BASH_SOURCE[0]}"; exit 2;; esac
if [ "$MODE" = slow ]; then
  case "$#:${1:-}" in 0:|1:demo|1:strict) ;; *) echo "slow 인자는 demo 또는 strict" >&2; exit 2;; esac
fi
mkdir -p "$WORK"; WORK=$(cd "$WORK" && pwd); WS=$WORK/ws
# 빌드도 잠근다: 도는 시험의 사본을 지우고 다시 만들면 안 된다
exec 8>"$WORK/lock"; flock -n 8 || { echo "다른 iso_sim.sh 가 실행 중: $WORK" >&2; exit 2; }

# 부르는 셸의 ROS 환경(다른 작업 공간의 AMENT_PREFIX_PATH 등)을 끊고 시작한다
clean=(env -i HOME="$HOME" USER="${USER:-}" LANG="${LANG:-C.UTF-8}" DISPLAY="${DISPLAY:-}"
       XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-}" PATH=/usr/local/bin:/usr/bin:/bin:/usr/lib/wsl/lib
       ROS_DOMAIN_ID="${ISO_DOMAIN:-102}" GZ_PARTITION="iso_sim_${ISO_DOMAIN:-102}"
       ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST FASTDDS_BUILTIN_TRANSPORTS=UDPv4
       PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1 TC15_ISOLATED="$WS"
       D_HTTP_PORT=18180 D_TCP_PORT=18165 C_TELEMETRY_PORT=18166)

if [ "$MODE" = build ]; then
  # 이 스크립트가 만든 사본만 새로 만든다 (sim.launch.py 가 install 옆 simulation/ 을 쓰므로 저장소 전체를 복사)
  [ ! -e "$WS" ] || [ -f "$WS/.iso_sim" ] || { echo "iso_sim 사본이 아님, 지우지 않음: $WS" >&2; exit 2; }
  rm -rf "$WS"; mkdir -p "$WS"; touch "$WS/.iso_sim"
  if [ -n "${ISO_REF:-}" ]; then      # 커밋된 소스 + 지금의 test/C (이 시험 도구)
    git -C "$SRC" archive "$ISO_REF" | tar -x -C "$WS"
    cp "$SRC"/test/C/*.py "$SRC"/test/C/*.sh "$WS/test/C/"
    # probe 가 쓰는 Nav2 준비 확인 도구가 그 커밋에 없거나 옛것이면 작업 트리 것을 쓴다 (읽기만 하는 도구)
    ready=tools/demo_front/nav_ready.py; note=
    if ! grep -qs -- --nav-only "$WS/$ready"; then cp "$SRC/$ready" "$WS/$ready"; note=" + 작업 트리 $ready"; fi
    echo "ref=$ISO_REF $(git -C "$SRC" rev-parse "$ISO_REF") + 작업 트리 test/C$note" > "$WORK/source.txt"
  else                                # 작업 트리 그대로 (커밋 안 한 변경 포함)
    (cd "$SRC" && git ls-files -co --exclude-standard -z) \
      | rsync -a --from0 --ignore-missing-args --files-from=- "$SRC/" "$WS/"
    { echo "worktree $(git -C "$SRC" rev-parse HEAD)"; git -C "$SRC" status --short
      (cd "$WS" && find src tools test/C -type f | sort | xargs -d '\n' sha256sum | sha256sum); } \
      > "$WORK/source.txt"
  fi
  cd "$WS"
  "${clean[@]}" bash -c 'source /opt/ros/jazzy/setup.bash && colcon build --packages-select \
    project_robot_interfaces raspbot_bringup robot_perception robot_mission robot_console' 8>&-
  exit
fi

[ -f "$WS/install/setup.bash" ] || { echo "먼저: bash test/C/iso_sim.sh build" >&2; exit 2; }
OUT=$(realpath -m "${OUT:-$WORK/$MODE-$(date +%m%d_%H%M%S)}")
[ ! -e "$OUT" ] || { echo "OUT 이 이미 있음: $OUT" >&2; exit 2; }
cd "$WS"
# 실패하거나 끊겨도 어떤 소스였는지 남긴다 (run.sh 는 빈 OUT 만 받으므로 끝날 때 복사)
trap 'mkdir -p "$OUT" && cp "$WORK/source.txt" "$OUT/" || true' EXIT
trap 'exit 130' INT TERM
if [ "$MODE" = real-b ]; then
  "${clean[@]}" OUT="$OUT" BAG=1 GZ_FLAGS="${GZ_FLAGS:--r -s --headless-rendering}" \
    B_ENTRYPOINT="${B_ENTRYPOINT:-}" C_DEMO_CAMERA_HZ="${C_DEMO_CAMERA_HZ:-}" \
    D_CCTV="${D_CCTV:-0}" ZONES_FILE="${ZONES_FILE:-}" \
    bash tools/demo_front/run.sh auto swap 8>&-
  grep -h 'source_status' "$OUT/perception.log" || true
  "${clean[@]}" bash -c 'source /opt/ros/jazzy/setup.bash; source install/setup.bash
    python3 test/C/check_real_b.py "$1"' _ "$OUT"
elif [ "$MODE" = slow ]; then
  worst=0
  for arm in ${1:-demo strict}; do
    mkdir -p "$OUT/$arm"; rc=0
    # 한 번에 최대 240 s. 넘기면 SIGTERM(스스로 정리) → 20 s 뒤 SIGKILL, 판정 불가(2)
    "${clean[@]}" bash -c 'source /opt/ros/jazzy/setup.bash; source install/setup.bash
      guard() { python3 tools/demo_front/guard.py --domain "$ROS_DOMAIN_ID" --partition "$GZ_PARTITION"; }
      guard || exit 2
      timeout -k 20 240 python3 test/C/slow_probe.py "$1" --out "$2"; rc=$?
      guard || { echo "정리 뒤 남은 프로세스 있음" >&2; rc=2; }
      exit $rc' _ "$arm" "$OUT/$arm" 8>&- || rc=$?
    [ $rc -le 2 ] || rc=2
    echo "slow $arm: 종료 코드 $rc"
    # 2(불성립)가 하나라도 있으면 비교 전체가 불성립
    [ $rc -le $worst ] || worst=$rc
  done
  echo "결과: $OUT"
  exit $worst
else
  mkdir -p "$OUT"
  "${clean[@]}" bash -c 'source /opt/ros/jazzy/setup.bash; source install/setup.bash
    python3 tools/demo_front/guard.py --domain "$ROS_DOMAIN_ID" --partition "$GZ_PARTITION" || exit 2
    out=$1; shift
    python3 test/C/tc15_probe.py --out "$out" "$@"; rc=$?
    python3 tools/demo_front/guard.py --domain "$ROS_DOMAIN_ID" --partition "$GZ_PARTITION" \
      || { echo "정리 뒤 남은 프로세스 있음" >&2; rc=2; }
    exit $rc' _ "$OUT" "$@" 8>&-
fi
echo "결과: $OUT"
