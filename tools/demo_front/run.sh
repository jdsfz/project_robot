#!/usr/bin/env bash
# 앞쪽 공간 시연 구성 실행 (README.md 참고). 사용: [BAG=1] bash tools/demo_front/run.sh [auto [swap]]
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
HERE=$ROOT/tools/demo_front
cd "$ROOT" || exit 1
source /opt/ros/jazzy/setup.bash
source install/setup.bash || { echo "먼저 colcon build"; exit 1; }
export PYTHONPATH=$PYTHONPATH:${PPE_VENV:-$HOME/venvs/ppe-train}/lib/python3.12/site-packages
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-49} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export FASTDDS_BUILTIN_TRANSPORTS=${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4} GZ_PARTITION=${GZ_PARTITION:-demo_front} PYTHONUNBUFFERED=1
OUT=${OUT:-$HOME/ppe_runs/demo_front/$(date +%m%d_%H%M%S)}
mkdir -p "$OUT"
echo "로그: $OUT"

# C 설정은 고치지 않고, 실행할 때 지점 두 개만 바꾼 사본을 만든다
sed -e 's/^\( *point_base:\).*/\1 [-1.6, 2.9, 0.0]/' \
    -e 's/^\( *point_handover:\).*/\1 [0.2, 2.9, 0.0]/' \
    src/robot_mission/config/mission.gazebo.yaml > "$OUT/mission.front.yaml"
[ "$(grep -cE 'point_(base|handover): \[(-1.6|0.2), 2.9' "$OUT/mission.front.yaml")" = 2 ] \
  || { echo "mission.gazebo.yaml 형식이 바뀌어 지점을 바꾸지 못함"; exit 1; }

# 화면을 켜면 시뮬이 느려져 영상이 초당 5장에 못 미치고, B가 STALE로 판정해 C가 멈춘다.
# 시연용 사본에서만 최소 수신 주기를 낮춘다 (지연 0.5초·끊김 2초 검사는 그대로).
sed 's/^\( *min_rate_hz:\) *5\.0/\1 2.0/' src/robot_perception/config/perception.yaml > "$OUT/perception.demo.yaml"
grep -q 'min_rate_hz: 2.0' "$OUT/perception.demo.yaml" \
  || { echo "perception.yaml 형식이 바뀌어 min_rate_hz를 바꾸지 못함"; exit 1; }

set -m
PIDS=()
stop() {
  trap - EXIT INT TERM
  for ((i=${#PIDS[@]}-1; i>=0; i--)); do kill -INT -- -"${PIDS[i]}" 2>/dev/null; done
  sleep 8
  for p in "${PIDS[@]}"; do kill -KILL -- -"$p" 2>/dev/null; done
}
trap stop EXIT
trap 'exit 130' INT TERM

ros2 launch raspbot_bringup sim.launch.py gz_flags:="${GZ_FLAGS:--r}" > "$OUT/sim.log" 2>&1 & PIDS+=($!)
sleep 12
python3 "$HERE/place.py" || exit 1
ros2 launch raspbot_bringup nav.launch.py start_x:=-1.6 start_y:=2.9 start_yaw:=0.0 > "$OUT/nav.log" 2>&1 & PIDS+=($!)
ros2 launch robot_perception perception.launch.py params_file:="$OUT/perception.demo.yaml" > "$OUT/perception.log" 2>&1 & PIDS+=($!)
if [ -n "$MISSION_CMD" ]; then
  $MISSION_CMD --ros-args --params-file "$OUT/mission.front.yaml" -p env:=gazebo -p use_sim_time:=true > "$OUT/mission.log" 2>&1 & PIDS+=($!)
else
  ros2 launch robot_mission mission.launch.py env:=gazebo db_path:="$OUT/mission.db" \
    params_file:="$OUT/mission.front.yaml" > "$OUT/mission.log" 2>&1 & PIDS+=($!)
fi
if [ -n "$BAG" ]; then
  ros2 bag record -o "$OUT/bag" /perception/observations /mission_demo/mission_state \
    /tf /tf_static /odom /cmd_vel_safe > "$OUT/bag.log" 2>&1 & PIDS+=($!)
fi
sleep 25

if [ "$1" = auto ]; then
  timeout 420 python3 "$HERE/auto.py" "${@:2}" | tee "$OUT/auto.log"
else
  echo "준비됨. 다른 터미널(export ROS_DOMAIN_ID=$ROS_DOMAIN_ID)에서:"
  echo "  ros2 service call /mission_demo/approve std_srvs/srv/Trigger"
  echo "  ros2 service call /mission_demo/receive std_srvs/srv/Trigger   # 도착 뒤"
  echo "  python3 tools/demo_front/swap.py   # 도착 뒤, receive 전: 안전모 착용 (off를 붙이면 미착용. 이 터미널도 source 필요)"
  echo "  ros2 service call /mission_demo/recover std_srvs/srv/Trigger   # 잠겼을 때, 로봇 정지 확인 뒤"
  echo "끝내려면 Ctrl+C"
  wait
fi
