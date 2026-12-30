#!/usr/bin/env bash
# Historical stationary comparison only. No D console, mission link or actuation.
set -eo pipefail
cd "$(dirname "$0")/../.."
[[ $# == 3 && $1 == --compare-haiku && $3 =~ ^[1-9][0-9]*$ ]] || { echo "usage: bash tools/c_link_eval/live_demo.sh --compare-haiku user@pi duration_seconds"; exit 2; }
source /opt/ros/jazzy/setup.bash
source install/setup.bash
unset ROS_STATIC_PEERS ROS_LOCALHOST_ONLY FASTRTPS_DEFAULT_PROFILES_FILE CYCLONEDDS_URI ROS_DISCOVERY_SERVER FASTDDS_DEFAULT_PROFILES_FILE P2_SIM_DECISION P2_GAZEBO P2_FIXED_ODOM
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=214 GZ_IP=127.0.0.1 GZ_PARTITION=c_live_$$
export PYTHONPATH="$PWD/src/robot_mission:$PWD/tools/c_link_eval:$PYTHONPATH"
command -v ant
python3 - <<'PY'
import socket
for port in (18770, 18771):
    with socket.socket() as s:
        s.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
        s.bind(('127.0.0.1',port))
PY
out=$(mktemp -d "$PWD/build/live45-XXXXXX")
echo "$out"
export ROS_LOG_DIR="$out/ros"
mkdir "$ROS_LOG_DIR"
pids=()
run() {
  local log=$1
  shift
  setsid "$@" >"$out/$log.log" 2>&1 &
  pids+=("$!")
}
cleanup() {
  trap - EXIT INT TERM
  for pid in "${pids[@]}"; do kill -INT -- "-$pid" 2>/dev/null || true; done
  sleep 5
  for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT TERM
ssh_cmd=(ssh -T -oBatchMode=yes -oStrictHostKeyChecking=yes -oUpdateHostKeys=no -oConnectTimeout=7)
remote=$("${ssh_cmd[@]}" -- "$2" 'umask 077; mktemp -d "$HOME/c-field-567e258-0913/sight-XXXXXX"')
[[ $remote =~ ^/home/[a-z0-9_-]+/c-field-567e258-0913/sight-[[:alnum:]]+$ ]]
echo "$remote" > "$out/pi-dir"
tar cf - tools/c_link_eval/{pi_sight.py,pi_sight.sh,sight_io.py} \
  src/robot_mission/robot_mission/{__init__,onboard_control,local_process,onboard_inference,decision_feed,d_link,dock_evidence}.py \
  src/robot_perception/robot_perception/{__init__,association}.py |
  "${ssh_cmd[@]}" -- "$2" "cd '$remote' && tar xf -"
run sim ros2 launch raspbot_bringup sim.launch.py 'gz_flags:=-r'
run research python3 -m robot_mission.decision_feed --no-project-log
sleep 12
python3 tools/demo_front/place.py
run nav ros2 launch raspbot_bringup nav.launch.py start_x:=-1.6 start_y:=2.9 start_yaw:=0.0 sim_truth_loc:=true
run bridge python3 -u tools/c_link_eval/sight_bridge.py "${ssh_cmd[@]}" -oExitOnForwardFailure=yes \
  -R 127.0.0.1:18770:127.0.0.1:18770 \
  -R 127.0.0.1:18771:127.0.0.1:18771 -- "$2" "cd '$remote' && bash tools/c_link_eval/pi_sight.sh $3"
wait -n
