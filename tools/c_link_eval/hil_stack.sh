#!/usr/bin/env bash
# Isolated classroom and fresh SLAM, no real driver. Run from repository root.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source install/setup.bash
unset ROS_STATIC_PEERS ROS_LOCALHOST_ONLY FASTRTPS_DEFAULT_PROFILES_FILE CYCLONEDDS_URI ROS_DISCOVERY_SERVER FASTDDS_DEFAULT_PROFILES_FILE
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1
export ROS_DOMAIN_ID=218 GZ_PARTITION="hil_$(id -u)_$$"
export PYTHONPATH="$PWD/src/robot_mission:$PYTHONPATH"
out=$(mktemp -d "$PWD/build/hil-XXXXXX")
export ROS_LOG_DIR="$out/ros"
mkdir "$ROS_LOG_DIR"
echo "$out"
pids=()
run() {
  local name=$1
  shift
  setsid "$@" >"$out/$name.log" 2>&1 &
  pids+=("$!")
}
cleanup() {
  trap - EXIT INT TERM
  for pid in "${pids[@]}"; do kill -INT -- "-$pid" 2>/dev/null || true; done
  sleep 4
  for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
  wait || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
run sim ros2 launch raspbot_bringup sim.launch.py 'gz_flags:=-r -s --headless-rendering'
run origin ros2 run tf2_ros static_transform_publisher --y -3.2 --yaw 1.571 --frame-id slam_odom --child-frame-id odom
run slam ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true slam_params_file:="$PWD/src/raspbot_bringup/config/slam.yaml"
python3 tools/c_link_eval/hil_gazebo.py "$out" "$@"
