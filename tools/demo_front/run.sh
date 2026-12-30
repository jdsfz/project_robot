#!/usr/bin/env bash
# 앞쪽 공간 시연 구성 실행 (README.md 참고).
#   사용: [BAG=1] [DRY_RUN=1] bash tools/demo_front/run.sh [auto [swap]]
# 설정 파일은 고치지 않는다(사본·sed 없음). C = src/robot_mission/config/mission.gazebo_demo.yaml,
# B = 설치된 robot_perception/config/perception.yaml 그대로, D = 설치된 console.yaml + 포트 인자.
# 환경 변수 (기본값):
#   ROS_DOMAIN_ID(49) GZ_PARTITION(demo_front) FASTDDS_BUILTIN_TRANSPORTS(DEFAULT) GZ_FLAGS(-r)
#   D_HTTP_PORT(8080) D_TCP_PORT(8765)  — 둘 다 127.0.0.1. D 관제는 C 임무 TCP에 붙는다(모의 아님)
#   D_CONSOLE(1: D 관제 띄움, 0: 안 띄움 — auto는 D 연결 확인이 필요하므로 1만 허용)
#   C_TELEMETRY_PORT(18766) — D_CONSOLE=1이면 D는 C 텔레메트리 경로로만 A·B 입력을 받는다:
#     C telemetry_server(127.0.0.1:포트) → D 어댑터 telemetry_console(camera_transport:=compressed).
#     D의 A·B 직접 구독으로 되돌아가는 경로(fallback)는 없다. 연결이 확인되지 않으면 '준비됨' 없이 끝낸다.
#   PPE_VENV(~/venvs/ppe-train) — B 프로세스의 PYTHONPATH에만 붙임
#   B_ENTRYPOINT(비움) — B를 launch 대신 이 파이썬 파일로 실행(예: raw 구독 RELIABLE 어댑터). 매개변수는 같음
#   MISSION_CMD(비움) — C를 launch 대신 이 명령으로 실행(공백으로 나눈 단어, 셸 해석 없음)
#   C_DEMO_CAMERA_HZ(비움) — 비우면 A 원본 월드 그대로(기본). 20만 허용: C 시연용 카메라 입력 프로필
#     (C 실험, A 미합의). camera_world.py가 원본 classroom.sdf에서 $OUT/camera.sdf를 만들고 A sim.launch.py의
#     기존 world 인자로 넘긴다. A 원본 파일·물리·TF·B·안전 설정은 바꾸지 않는다. 다른 값은 거부.
#   D_CCTV(0) — 1이면 D가 고정 CCTV /cctv/image_raw(raw)를 직접 구독한다 (화면 표시용, D_CONSOLE=1 필요).
#     로봇 카메라 등 다른 입력은 그대로 C 텔레메트리로만 받는다. C 임무는 CCTV를 쓰지 않는다
#   ZONES_FILE(비움) — 위험구역 YAML. 주면 B에 zones_file로 넘기고 zone_watch.py가 이벤트를 기록만 한다
#     (진단 전용, C 판단에 안 쓰임). 예: src/robot_perception/config/zones_classroom.yaml (B 임시 값, A 확인 전)
#   LOCKER(0) — 1이면 출동할 때 안전모 보관함에 먼저 들르고, 운영자가 적재를 확인해야 인계점으로 간다
#     (C 임의, 다른 파트 미합의, README.md '보관함 들르기'). 확인은 사람이 하므로 auto와 함께 쓸 수 없다
#     인계점도 이때만 (-0.40, 2.9)로 바뀐다 (C 실험값, 미합의). YAML은 그대로다
#   NAV_WAIT(60, 1~60) — Nav2를 띄운 뒤 모든 노드가 active가 될 때까지의 시한(초). 실패하면 Nav2만 끝내고
#     1회 다시 띄운다(시한도 새로 셈). 두 번째도 실패하거나 이미 승인된 임무가 있으면 출동 없이 끝낸다
#   AUTO_TIMEOUT(420) D_LINK_WAIT(90) SIM_WAIT(12) STACK_WAIT(25) OUT(~/ppe_runs/demo_front/<시각>)
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
HERE=$ROOT/tools/demo_front
cd "$ROOT" || exit 1
DRY=${DRY_RUN:-0}

die() { echo "run.sh: $*" >&2; exit 1; }

# ---- 입력 값 (모두 fail closed) ----
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-49} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=${GZ_PARTITION:-demo_front} PYTHONUNBUFFERED=1
export FASTDDS_BUILTIN_TRANSPORTS=${FASTDDS_BUILTIN_TRANSPORTS:-DEFAULT}
unset ROS_LOCALHOST_ONLY
D_HTTP_PORT=${D_HTTP_PORT:-8080}
D_TCP_PORT=${D_TCP_PORT:-8765}
D_CONSOLE=${D_CONSOLE:-1}
C_TELEMETRY_PORT=${C_TELEMETRY_PORT:-18766}
AUTO_TIMEOUT=${AUTO_TIMEOUT:-420}
NAV_WAIT=${NAV_WAIT:-60}
for v in ROS_DOMAIN_ID D_HTTP_PORT D_TCP_PORT C_TELEMETRY_PORT AUTO_TIMEOUT NAV_WAIT; do
  [[ ${!v} =~ ^[0-9]+$ ]] || die "$v=${!v} 는 숫자가 아님"
done
[[ $NAV_WAIT =~ ^([1-9]|[1-5][0-9]|60)$ ]] || die "NAV_WAIT=$NAV_WAIT 는 1~60 밖"
STACK_WAIT=${STACK_WAIT:-25}
[[ $STACK_WAIT =~ ^[0-9]{1,4}(\.[0-9]{1,3})?$ ]] || die "STACK_WAIT=$STACK_WAIT 는 0 이상의 초가 아님 (예: 25, 2.5)"
[ "$D_HTTP_PORT" != "$D_TCP_PORT" ] || die "D_HTTP_PORT와 D_TCP_PORT가 같음"
[ "$C_TELEMETRY_PORT" -ge 1 ] && [ "$C_TELEMETRY_PORT" -le 65535 ] \
  || die "C_TELEMETRY_PORT=$C_TELEMETRY_PORT 는 1~65535 밖"
[ "$C_TELEMETRY_PORT" != "$D_HTTP_PORT" ] && [ "$C_TELEMETRY_PORT" != "$D_TCP_PORT" ] \
  || die "C_TELEMETRY_PORT가 D_HTTP_PORT·D_TCP_PORT와 같음"
[[ $D_CONSOLE =~ ^[01]$ ]] || die "D_CONSOLE은 0 또는 1"
[ "$1" != auto ] || [ "$D_CONSOLE" = 1 ] || die "auto는 D 관제 연결 확인이 필요함 (D_CONSOLE=1)"
D_CCTV=${D_CCTV:-0}
[[ $D_CCTV =~ ^[01]$ ]] || die "D_CCTV은 0 또는 1"
[ "$D_CCTV" = 0 ] || [ "$D_CONSOLE" = 1 ] || die "D_CCTV=1은 D 관제가 필요함 (D_CONSOLE=1)"
LOCKER=${LOCKER:-0}
[[ $LOCKER =~ ^[01]$ ]] || die "LOCKER은 0 또는 1"
[ "$LOCKER" = 0 ] || [ "$1" != auto ] || die "LOCKER=1은 운영자가 적재를 확인해야 하므로 auto와 함께 쓸 수 없음"
CCTV_TOPIC=/cctv/image_raw                                # A 교실 월드·bridge.yaml의 고정 CCTV
CAM_HZ=${C_DEMO_CAMERA_HZ:-}
case "$CAM_HZ" in
  '') CAM_PROFILE=original ;;
  20) CAM_PROFILE=c_demo_camera_20hz
      [ -f "$HERE/camera_world.py" ] || die "C_DEMO_CAMERA_HZ=20 인데 $HERE/camera_world.py 없음" ;;
  *) die "C_DEMO_CAMERA_HZ=$CAM_HZ 는 허용 안 됨 (비우거나 20만)" ;;
esac
case "$1" in ''|auto) ;; *) die "알 수 없는 인자 '$1' (auto [swap]만)";; esac
for a in "${@:2}"; do [ "$a" = swap ] || die "알 수 없는 auto 인자 '$a' (swap만)"; done

C_YAML=$ROOT/src/robot_mission/config/mission.gazebo_demo.yaml   # 유일한 C 설정 (사본 없음)
[ -f "$C_YAML" ] || die "없음: $C_YAML"
MCMD=()
if [ -n "${MISSION_CMD:-}" ]; then
  case "$MISSION_CMD" in
    *[\;\|\&\$\`\<\>\(\)\{\}\\\'\"\*\?\[]*) die "MISSION_CMD에 셸 문자 — 단어만 허용";;
  esac
  read -r -a MCMD <<< "$MISSION_CMD"
  command -v "${MCMD[0]}" >/dev/null || die "MISSION_CMD 실행 파일 없음: ${MCMD[0]}"
fi
if [ -n "${B_ENTRYPOINT:-}" ]; then
  [ -f "$B_ENTRYPOINT" ] || die "B_ENTRYPOINT 파일 없음: $B_ENTRYPOINT"
  [[ $B_ENTRYPOINT == *.py ]] || die "B_ENTRYPOINT는 .py 파일"
fi
# ROS 인자 값은 YAML로 읽힌다. 읽은 값이 글자 그대로가 아닌 경로(': ', ' #', 줄바꿈 등)는 거부
plain_path() {
  python3 -c 'import sys, yaml
p = sys.argv[1]
try: ok = p.startswith("/") and p.isprintable() and yaml.safe_load(p) == p
except yaml.YAMLError: ok = False
sys.exit(0 if ok else 1)' "$1"
}
ZONES=
if [ -n "${ZONES_FILE:-}" ]; then
  [ -f "$ZONES_FILE" ] || die "ZONES_FILE 파일 없음: $ZONES_FILE"
  ZONES=$(realpath -- "$ZONES_FILE") || die "ZONES_FILE 경로 실패: $ZONES_FILE"
  plain_path "$ZONES" || die "ZONES_FILE 경로에 ROS 인자로 넘길 수 없는 글자: $ZONES"
fi

set +u
source /opt/ros/jazzy/setup.bash
source install/setup.bash || die "먼저 colcon build"
B_YAML=$ROOT/install/robot_perception/share/robot_perception/config/perception.yaml
D_YAML=$ROOT/install/robot_console/share/robot_console/config/console.yaml
[ -f "$B_YAML" ] || die "없음: $B_YAML"
[ -f "$D_YAML" ] || [ "$D_CONSOLE" = 0 ] || die "없음: $D_YAML"
VENV_SITE=${PPE_VENV:-$HOME/venvs/ppe-train}/lib/python3.12/site-packages
[ -d "$VENV_SITE/rfdetr" ] || [ "$DRY" = 1 ] || die "B 인식 환경 없음: $VENV_SITE/rfdetr (PPE_VENV)"
B_PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}$VENV_SITE"
# 구역 파일은 설치된 B가 쓰는 검사로 미리 읽어 본다 (B launch는 모르는 인자를 조용히 넘길 수 있음)
if [ -n "$ZONES" ]; then
  python3 -c 'import sys
from robot_perception.zones import load_zones
print("위험구역:", [z.zone_id for z in load_zones(sys.argv[1])[1]] or sys.exit("구역이 비어 있음"))' "$ZONES" \
    || die "ZONES_FILE을 설치된 B가 읽을 수 없음: $ZONES (B 설치본이 오래됐으면 colcon build)"
fi
# C 텔레메트리 모듈이 설치본에 있는지 (import 없이 찾기만). 없으면 D를 띄울 수 없다(직접 구독 대안 없음).
# telemetry_image(그리기 없는 JPEG)까지 본다: 오래된 설치본의 라벨 그리던 서버가 실행되지 않게.
TM_MODULES=ok
if [ "$D_CONSOLE" = 1 ]; then
  python3 -c 'import importlib.util as u, sys
sys.exit(0 if all(u.find_spec(m) for m in ("robot_mission.telemetry_server",
                                            "robot_mission.telemetry_console",
                                            "robot_mission.telemetry_image")) else 1)' \
    || TM_MODULES=missing
  [ "$TM_MODULES" = ok ] || [ "$DRY" = 1 ] \
    || die "설치본에 robot_mission.telemetry_server·telemetry_console·telemetry_image 없음 — 먼저 colcon build"
fi

# 설치된 C가 지금 소스와 같은지 (오래된 설치본으로 시험하는 실수 방지). 다르면 알리고 기록만 한다
C_BUILD=same
C_PKG=$(python3 -c 'import importlib.util as u; print(u.find_spec("robot_mission").submodule_search_locations[0])' 2>/dev/null)
[ -n "$C_PKG" ] && diff -rq -x __pycache__ "$ROOT/src/robot_mission/robot_mission" "$C_PKG" >/dev/null 2>&1 \
  || { C_BUILD=differs; echo "run.sh: 경고: 설치된 robot_mission이 소스와 다름 — colcon build --packages-select robot_mission" >&2; }

# ---- 이미 도는 세션 보호: 같은 도메인·파티션·포트가 있으면 시작 안 함, 같은 도메인 잠금 ----
GUARD_PORTS=(--port "$D_HTTP_PORT" --port "$D_TCP_PORT")
[ "$D_CONSOLE" = 1 ] && GUARD_PORTS+=(--port "$C_TELEMETRY_PORT")
python3 "$HERE/guard.py" --domain "$ROS_DOMAIN_ID" --partition "$GZ_PARTITION" \
  "${GUARD_PORTS[@]}" || die "다른 세션과 겹침 (위 목록)"
LOCK=${XDG_RUNTIME_DIR:-/tmp}/demo_front.$(id -u).$ROS_DOMAIN_ID.lock
exec 9>"$LOCK" || die "잠금 파일 실패: $LOCK"
flock -n 9 || die "ROS_DOMAIN_ID=$ROS_DOMAIN_ID 로 다른 run.sh가 실행 중 ($LOCK)"

OUT=${OUT:-$HOME/ppe_runs/demo_front/$(date +%m%d_%H%M%S)}
# 이전 실행 로그를 덮어쓰지 않는다: 이미 있고 비어 있지 않으면(숨김 파일 포함) 거부
if [ -e "$OUT" ] || [ -L "$OUT" ]; then
  [ -d "$OUT" ] && [ ! -L "$OUT" ] || die "OUT이 폴더가 아님: $OUT"
  first=$(find "$OUT" -mindepth 1 -maxdepth 1 -print -quit 2>&1) || die "OUT을 읽을 수 없음: $OUT"
  [ -z "$first" ] || die "OUT이 비어 있지 않음 (다른 실행 로그 보호): $OUT"
fi
mkdir -p "$OUT" || die "로그 폴더 실패: $OUT"
[ -w "$OUT" ] || die "OUT에 쓸 수 없음: $OUT"
OUT=$(cd "$OUT" && pwd) || die "OUT 절대 경로 실패"
plain_path "$OUT" || die "OUT 경로에 ROS 인자로 넘길 수 없는 글자: $OUT"
# 실행마다 새 DB (사용자 결정 12-22, D #90): C db_path와 D mission_db_path에 같은 절대 경로를 넘긴다
MISSION_DB=$OUT/mission.db
echo "로그: $OUT"

# ---- 실행 인자 기록 (실제로 쓰는 값) ----
SIM_ARGS=(raspbot_bringup sim.launch.py gz_flags:="${GZ_FLAGS:--r}")
SRC_WORLD=$ROOT/simulation/examples/classroom/classroom.sdf      # A sim.launch.py 기본 world와 같은 원본
CAM_WORLD=
if [ "$CAM_PROFILE" != original ]; then
  # C 실험, A 미합의: 원본은 읽기만 하고, 새 월드는 OUT 안에만 만든다. 절대 경로로 넘긴다.
  [ -f "$SRC_WORLD" ] || die "없음: $SRC_WORLD"
  CAM_WORLD=$(cd "$OUT" && pwd)/camera.sdf
  python3 "$HERE/camera_world.py" "$SRC_WORLD" "$CAM_WORLD" > "$OUT/camera_world.log" 2>&1 \
    || die "camera_world.py 실패 ($OUT/camera_world.log)"
  [ -s "$CAM_WORLD" ] || die "camera_world.py가 월드를 만들지 않음: $CAM_WORLD"
  SIM_ARGS+=(world:="$CAM_WORLD")
fi
NAV_ARGS=(raspbot_bringup nav.launch.py start_x:=-1.6 start_y:=2.9 start_yaw:=0.0 mission_watchdog:=true)
B_ROS=(--params-file "$B_YAML" -p use_sim_time:=true -p input_type:=image
       -p image_topic:=/camera/image_raw -p recognition.enabled:=true)
if [ -n "${B_ENTRYPOINT:-}" ]; then
  B_CMD=(python3 -u -B "$B_ENTRYPOINT" --ros-args "${B_ROS[@]}")
  B_MODE="real entrypoint=$B_ENTRYPOINT"
else
  B_CMD=(ros2 launch robot_perception perception.launch.py source:=real recognition:=true
         use_sim_time:=true params_file:="$B_YAML")
  B_MODE="real launch(perception.launch.py source:=real)"
fi
if [ -n "$ZONES" ]; then      # 비우면 B 인자는 전과 똑같다
  if [ -n "${B_ENTRYPOINT:-}" ]; then B_CMD+=(-p zones.file:="$ZONES"); else B_CMD+=(zones_file:="$ZONES"); fi
fi
C_PARAMS=(-p env:=gazebo -p use_sim_time:=true -p db_path:="$MISSION_DB"
          -p d_tcp_enable:=true -p d_tcp_host:=127.0.0.1 -p d_tcp_port:="$D_TCP_PORT")
if [ "$LOCKER" = 1 ]; then      # C launch에는 이 인자가 없어 노드를 직접 띄운다 (같은 YAML·인자)
  [ ${#MCMD[@]} -gt 0 ] || MCMD=(ros2 run robot_mission mission_node)
  # 인계점 x 0.2에서는 작업자 머리가 화면 위로 잘려 B가 착용으로 판정했다(원인은 추정). C 실험값, 미합의
  C_PARAMS+=(-p sim_locker_enabled:=true -p 'point_handover:=[-0.40,2.9,0.0]')
fi
if [ ${#MCMD[@]} -gt 0 ]; then
  C_CMD=("${MCMD[@]}" --ros-args --params-file "$C_YAML" "${C_PARAMS[@]}")
else
  C_CMD=(ros2 launch robot_mission mission.launch.py env:=gazebo params_file:="$C_YAML"
         use_fake_b:=false db_path:="$MISSION_DB" d_tcp_enable:=true d_tcp_port:="$D_TCP_PORT")
fi
# D = C 텔레메트리 경로 (TELEMETRY.md): C telemetry_server가 A·B 입력 5개를 구독하고 영상은 JPEG(최대
# 15 fps)으로, D 어댑터 telemetry_console(D ConsoleNode 상속)이 그것만 받는다. 비상 정지는 D가 A에 직접.
T_CMD=(python3 -u -B -m robot_mission.telemetry_server --ros-args -p use_sim_time:=true)
D_CMD=(python3 -u -B -m robot_mission.telemetry_console --ros-args --params-file "$D_YAML"
       -p http_host:=127.0.0.1 -p http_port:="$D_HTTP_PORT" -p mission_link:=tcp
       -p mission_tcp_host:=127.0.0.1 -p mission_tcp_port:="$D_TCP_PORT" -p use_sim_time:=true
       -p camera_transport:=compressed -p mission_db_path:="$MISSION_DB")
if [ "$D_CCTV" = 1 ]; then D_CMD+=(-p cctv_topic:="$CCTV_TOPIC" -p cctv_transport:=raw); fi
{
  echo "root=$ROOT"; echo "commit=$(git -C "$ROOT" rev-parse --short HEAD 2>/dev/null)"
  echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID GZ_PARTITION=$GZ_PARTITION FASTDDS_BUILTIN_TRANSPORTS=$FASTDDS_BUILTIN_TRANSPORTS"
  if [ "$CAM_PROFILE" = original ]; then
    echo "camera_profile=original world=A sim.launch.py 기본 (world 인자 안 넘김)"
  else
    echo "camera_profile=$CAM_PROFILE C_DEMO_CAMERA_HZ=$CAM_HZ (C 실험, A 미합의) src_world=$SRC_WORLD sha256=$(sha256sum "$SRC_WORLD" | cut -c1-16) world=$CAM_WORLD sha256=$(sha256sum "$CAM_WORLD" | cut -c1-16) run_sh_changes=world_only (물리·TF·B·안전 인자 그대로)"
  fi
  echo "c_yaml=$C_YAML sha256=$(sha256sum "$C_YAML" | cut -c1-16)"
  echo "c_install_vs_src=$C_BUILD c_pkg=$C_PKG $(grep -oE '^ *sim_frame_(receipt_)?timeout_ns: *[0-9]+' "$C_YAML" | tr -s ' \n' ' ')"
  echo "nav_ready: 모든 Nav2 노드 active, 시한 ${NAV_WAIT}s (Nav2 시작부터, 단조 시계), 실패하면 승인 전에만 Nav2 재시작 1회"
  echo "b_yaml=$B_YAML sha256=$(sha256sum "$B_YAML" | cut -c1-16) (src sha256=$(sha256sum src/robot_perception/config/perception.yaml | cut -c1-16))"
  echo "b_mode=$B_MODE use_fake_b=false b_pythonpath_extra=$VENV_SITE (B only)"
  echo "d_console=$D_CONSOLE d_http=127.0.0.1:$D_HTTP_PORT c_tcp=127.0.0.1:$D_TCP_PORT mission_link=tcp"
  [ "$LOCKER" = 0 ] || echo "locker=1 sim_locker_enabled=true point_handover=[-0.40,2.9,0.0] (used_mission.yaml 값 대신 씀. C 실험값, 다른 파트 미합의)"
  echo "mission_db=$MISSION_DB (실행마다 새 파일, C db_path = D mission_db_path)"
  echo "zones_file=${ZONES:-없음}$([ -z "$ZONES" ] || echo " sha256=$(sha256sum "$ZONES" | cut -c1-16) (B 임시 값, 진단 전용: zone_watch.log)")"
  if [ "$D_CONSOLE" = 1 ]; then
    echo "d_cctv=$D_CCTV$([ "$D_CCTV" = 0 ] || echo " $CCTV_TOPIC raw D 직접 구독 (표시용)")"
    echo "d_route=c_telemetry c_telemetry=127.0.0.1:$C_TELEMETRY_PORT camera_transport=compressed ros_fallback=none telemetry_modules=$TM_MODULES logs=telemetry.log,console.log"
    printf 't: C_TELEMETRY_PORT=%s' "$C_TELEMETRY_PORT"; printf ' %q' "${T_CMD[@]}"; echo
  fi
  printf 'sim:'; printf ' %q' ros2 launch "${SIM_ARGS[@]}"; echo
  printf 'nav:'; printf ' %q' ros2 launch "${NAV_ARGS[@]}"; echo
  printf 'b:'; printf ' %q' "${B_CMD[@]}"; echo
  printf 'c:'; printf ' %q' "${C_CMD[@]}"; echo
  # if로 둔다: '[ ] && { }'이면 D_CONSOLE=0일 때 이 묶음의 종료 코드가 1이 되어 기록 실패로 끝났음
  if [ "$D_CONSOLE" = 1 ]; then printf 'd: C_TELEMETRY_PORT=%s' "$C_TELEMETRY_PORT"; printf ' %q' "${D_CMD[@]}"; echo; fi
} | tee "$OUT/run_args.txt"
rec=("${PIPESTATUS[@]}")
[ "${rec[0]}" = 0 ] && [ "${rec[1]}" = 0 ] || die "실행 인자 기록 실패 (${rec[*]}): $OUT/run_args.txt"
cp "$C_YAML" "$OUT/used_mission.yaml" || die "기록 실패: used_mission.yaml"
cp "$B_YAML" "$OUT/used_perception.yaml" || die "기록 실패: used_perception.yaml"
if [ "$D_CONSOLE" = 1 ]; then cp "$D_YAML" "$OUT/used_console.yaml" || die "기록 실패: used_console.yaml"; fi
if [ -n "$ZONES" ]; then cp "$ZONES" "$OUT/used_zones.yaml" || die "기록 실패: used_zones.yaml"; fi
[ ! -e "$MISSION_DB" ] && [ ! -L "$MISSION_DB" ] || die "임무 DB가 이미 있음 (덮어쓰지 않음): $MISSION_DB"
if [ "$DRY" = 1 ]; then echo "DRY_RUN: 아무것도 띄우지 않음"; exit 0; fi

# ---- 실행: 이 스크립트가 띄운 프로세스 그룹만 정리 ----
# set -m는 띄우는 동안만 켠다(프로세스마다 자기 그룹). 켠 채로 앞에서 기다리면 Ctrl+C가 기다리던 명령만
# 끝내고 이 스크립트는 다음 줄로 넘어가, 확인을 건너뛰고 '준비됨'이나 승인까지 갈 수 있다.
PIDS=()
stop() {
  trap - EXIT INT TERM
  for ((i=${#PIDS[@]}-1; i>=0; i--)); do kill -INT -- -"${PIDS[i]}" 2>/dev/null; done
  sleep 8
  for p in "${PIDS[@]}"; do kill -KILL -- -"$p" 2>/dev/null; done
  # 끝난 뒤 분석용 요약. 실패해도 종료 코드는 바꾸지 않는다
  [ ! -f "$OUT/mission.log" ] || python3 "$HERE/obs_summary.py" "$OUT/mission.log" "$OUT/obs_summary.json"
}
trap stop EXIT
trap 'exit 130' INT TERM

NAV_I=1                                                  # PIDS에서 Nav2 자리 (0은 sim)
start_nav() {      # $1 = 로그. 시한은 띄울 때마다 새로 센다
  NAV_T0=$(python3 -c 'import time; print(time.monotonic())') || die "단조 시각 읽기 실패"
  set -m
  ros2 launch "${NAV_ARGS[@]}" > "$1" 2>&1 & PIDS[NAV_I]=$!
  set +m
}
check_nav() {      # $1 = 로그, $2 = 결과 json. 종료 코드 3 = Nav2가 준비 안 됨
  python3 "$HERE/nav_ready.py" "$C_YAML" "$1" "$2" "$NAV_T0" "$NAV_WAIT"
}
stop_nav() {       # Nav2 그룹만 끝낸다. 남은 프로세스가 없으면 0
  # 첫 SIGINT는 launch(그룹 대장)에만. 그룹에 보내면 launch의 전달까지 두 번 받은 노드가 정리 중 죽어 ros_gz 브리지가 멈춘다
  local pg=${PIDS[NAV_I]} to i
  for to in "-INT $pg" "-KILL -- -$pg"; do
    kill $to 2>/dev/null
    for ((i=0; i<40; i++)); do
      kill -0 -- -"$pg" 2>/dev/null || return 0
      sleep 0.2
    done
  done
  return 1
}
no_mission_yet() { # C 임무 DB에 승인이 없으면 0. DB·표가 아직 없으면 C가 뜨는 중. 못 읽으면 1(재시작 안 함)
  python3 - "$MISSION_DB" <<'PY'
import os, sqlite3, sys
from urllib.parse import quote
path = sys.argv[1]
if os.path.exists(path):
    db = sqlite3.connect(f'file:{quote(path)}?mode=ro', uri=True, timeout=2)
    if db.execute("SELECT 1 FROM sqlite_master WHERE name='approvals'").fetchone():
        sys.exit(1 if db.execute('SELECT 1 FROM approvals LIMIT 1').fetchone() else 0)
PY
}

set -m
ros2 launch "${SIM_ARGS[@]}" > "$OUT/sim.log" 2>&1 & PIDS+=($!)
set +m
sleep "${SIM_WAIT:-12}"
python3 "$HERE/place.py" > "$OUT/place.log" 2>&1 || die "place.py 실패 ($OUT/place.log)"
start_nav "$OUT/nav.log"
set -m
PYTHONPATH="$B_PYTHONPATH" "${B_CMD[@]}" > "$OUT/perception.log" 2>&1 & PIDS+=($!)
"${C_CMD[@]}" > "$OUT/mission.log" 2>&1 & PIDS+=($!)
if [ "$D_CONSOLE" = 1 ]; then
  C_TELEMETRY_PORT="$C_TELEMETRY_PORT" "${T_CMD[@]}" > "$OUT/telemetry.log" 2>&1 & PIDS+=($!)
  C_TELEMETRY_PORT="$C_TELEMETRY_PORT" "${D_CMD[@]}" > "$OUT/console.log" 2>&1 & PIDS+=($!)
fi
if [ -n "$ZONES" ]; then
  python3 -u -B "$HERE/zone_watch.py" "$OUT/zone_events.jsonl" "$OUT/zone_summary.json" > "$OUT/zone_watch.log" 2>&1 & PIDS+=($!)
fi
if [ -n "$BAG" ]; then
  ros2 bag record -o "$OUT/bag" /perception/observations /mission_demo/mission_state \
    /tf /tf_static /odom /cmd_vel_safe > "$OUT/bag.log" 2>&1 & PIDS+=($!)
fi
set +m

# 출동 전 확인: Nav2 lifecycle이 모두 active, C가 시연 수신 한도로 실행 중 (auto·손 시연 공통).
# 이 스크립트의 auto·'준비됨'만 막는다. C·D는 이미 떠 있어서 그 사이 D 화면·서비스로 직접 승인하는 것은 못 막는다.
check_nav "$OUT/nav.log" "$OUT/nav_ready.json"; nav_rc=$?
if [ "$nav_rc" = 3 ]; then      # Nav2만 1회 다시 띄운다 (사용자 승인 12-30). C·D 등은 그대로 둔다
  no_mission_yet || die "Nav2 준비 실패. 승인된 임무가 있거나 임무 DB를 읽을 수 없어 재시작하지 않음 ($OUT/nav_ready.json)"
  why=$(python3 -c 'import json, sys; print(" /".join(json.load(open(sys.argv[1]))["report"][:2]))' "$OUT/nav_ready.json")
  if ! stop_nav; then
    echo "nav_restart=0 $(date +%T) Nav2 프로세스가 남아 다시 띄우지 않음 (그룹 ${PIDS[NAV_I]}). 첫 실패 이유: $why" | tee -a "$OUT/run_args.txt"
    die "Nav2 종료 실패 — 준비 안 됨 ($OUT/run_args.txt)"
  fi
  echo "nav_restart=1 $(date +%T) 이유: $why (첫 로그 nav.log, 재시작 로그 nav_retry.log)" | tee -a "$OUT/run_args.txt"
  start_nav "$OUT/nav_retry.log"
  check_nav "$OUT/nav_retry.log" "$OUT/nav_ready_retry.json"; nav_rc=$?
  echo "nav_restart_exit=$nav_rc" | tee -a "$OUT/run_args.txt"
fi
[ "$nav_rc" = 0 ] || die "출동 전 준비 확인 실패 — 준비 안 됨 ($OUT/nav_ready*.json, nav*.log)"
# 나머지 기동 대기: Nav2를 띄운 때부터 모두 STACK_WAIT초가 되게 남은 만큼만
rest=$(python3 -c 'import sys, time; print(max(0.0, float(sys.argv[1]) - (time.monotonic() - float(sys.argv[2]))))' \
  "$STACK_WAIT" "$NAV_T0") || die "남은 기동 대기 계산 실패"
sleep "$rest"

if [ "$D_CONSOLE" = 1 ]; then
  python3 "$HERE/d_link_check.py" "$D_HTTP_PORT" "$D_TCP_PORT" "$OUT/d_link.json" "${D_LINK_WAIT:-90}"
  d_ok=$?
  # 손 시연도 연결이 확인되지 않으면 '준비됨'이라 하지 않고 끝낸다 (띄운 것은 정리)
  [ "$d_ok" = 0 ] || die "D 관제가 C 임무 TCP에 연결되지 않음 — 준비 안 됨 ($OUT/d_link.json)"
  # D가 C 텔레메트리(/api/state의 telemetry: source=c_tcp, connected=true)로 입력을 받는지. 대안 경로 없음
  python3 - "$D_HTTP_PORT" "$OUT/telemetry.json" "${D_LINK_WAIT:-90}" <<'PY'
import json, sys, time, urllib.request
port, out, wait = int(sys.argv[1]), sys.argv[2], float(sys.argv[3])
end, last = time.monotonic() + wait, None
while True:
    try:
        with urllib.request.urlopen(f'http://127.0.0.1:{port}/api/state', timeout=2) as r:
            last = json.load(r).get('telemetry')
    except (OSError, ValueError) as e:
        last = {'error': repr(e)}
    ok = isinstance(last, dict) and last.get('source') == 'c_tcp' and last.get('connected') is True
    if ok or time.monotonic() >= end:
        break
    time.sleep(1)
with open(out, 'w', encoding='utf-8') as f:
    json.dump({'ok': ok, 'telemetry': last}, f, ensure_ascii=False, indent=1)
sys.exit(0 if ok else 1)
PY
  [ $? = 0 ] || die "D가 C 텔레메트리에 연결되지 않음 — 준비 안 됨 ($OUT/telemetry.json, telemetry.log)"
  # D가 이 실행의 C DB를 읽는지, 켰으면 CCTV 설정이 적용됐는지 (오래된 설치본이면 여기서 걸림)
  CCTV_CHECK=(); [ "$D_CCTV" = 0 ] || CCTV_CHECK=(--cctv "$CCTV_TOPIC")
  python3 "$HERE/d_inputs_check.py" "$D_HTTP_PORT" "$MISSION_DB" "$OUT/d_inputs.json" 15 "${CCTV_CHECK[@]}" \
    || die "D가 이 실행의 임무 DB 또는 CCTV를 쓰지 않음 — 준비 안 됨 ($OUT/d_inputs.json, console.log)"
fi

if [ "$1" = auto ]; then
  # --foreground: Ctrl+C가 auto.py에도 닿게 같은 그룹에 둔다
  timeout --foreground --signal=INT --kill-after=15 "$AUTO_TIMEOUT" python3 "$HERE/auto.py" "${@:2}" | tee "$OUT/auto.log"
  st=("${PIPESTATUS[@]}")
  rc=${st[0]}
  [ "$rc" = 124 ] && { echo "RESULT 시간 초과 (${AUTO_TIMEOUT}s)" | tee -a "$OUT/auto.log"; rc=124; }
  [ "${st[1]}" = 0 ] || { echo "run.sh: auto.log 기록 실패 (tee exit ${st[1]})" >&2; [ "$rc" = 0 ] && rc=3; }
  if [ "$rc" = 0 ]; then       # 완료한 임무가 D 이력에도 같은 DB에서 보이는지
    mid=$(grep -oE 'RESULT 복귀 완료 mission_id=[^ ]+$' "$OUT/auto.log" | tail -1); mid=${mid##*=}
    [ -n "$mid" ] && python3 "$HERE/d_inputs_check.py" "$D_HTTP_PORT" "$MISSION_DB" "$OUT/d_history.json" 10 --mission "$mid" \
      || { echo "run.sh: 임무는 끝났지만 D 이력에서 확인되지 않음 ($OUT/d_history.json)" >&2; rc=4; }
  fi
  echo "auto_exit=$rc" >> "$OUT/run_args.txt" || { echo "run.sh: auto_exit 기록 실패" >&2; [ "$rc" = 0 ] && rc=3; }
  exit "$rc"
else
  echo "준비됨. 관제: http://127.0.0.1:$D_HTTP_PORT/  다른 터미널(export ROS_DOMAIN_ID=$ROS_DOMAIN_ID):"
  echo "  ros2 service call /mission_demo/approve std_srvs/srv/Trigger"
  if [ "$LOCKER" = 1 ]; then
    echo "  python3 test/C/confirm_load.py status      # 보관함 도착(phase=loading) 확인. 이 터미널도 source 필요"
    echo "  GZ_PARTITION=$GZ_PARTITION ros2 run raspbot_bringup sim_helmet load      # 안전모를 싣는 동작 (A 도구)"
    echo "  python3 test/C/confirm_load.py confirm --mission-id <위 ID> --operator <이름>   # 120 s 안에"
  fi
  echo "  ros2 service call /mission_demo/receive std_srvs/srv/Trigger   # 도착 뒤"
  echo "  python3 tools/demo_front/swap.py   # 도착 뒤, receive 전: 안전모 착용 (off를 붙이면 미착용. 이 터미널도 source 필요)"
  echo "  ros2 service call /mission_demo/recover std_srvs/srv/Trigger   # 잠겼을 때, 로봇 정지 확인 뒤"
  echo "끝내려면 Ctrl+C"
  wait
fi
