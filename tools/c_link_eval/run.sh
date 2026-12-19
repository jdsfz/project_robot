#!/usr/bin/env bash
# 사용: bash tools/c_link_eval/run.sh <kill|empty|cam|lat|restart>  (README.md 참고)
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
cd "$HERE/../.."
source /opt/ros/jazzy/setup.bash; source install/setup.bash
export PYTHONPATH=$PYTHONPATH:$HOME/venvs/ppe-train/lib/python3.12/site-packages
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 ROS_DOMAIN_ID=48 GZ_PARTITION=b1218 PYTHONUNBUFFERED=1
export OUT=${OUT:-$HOME/ppe_runs/c_link_eval}
O=$OUT; mkdir -p "$O"
MODE=$1; rm -f $O/steps.log
set -m
ros2 launch raspbot_bringup sim.launch.py gz_flags:="-r -s" > $O/sim.log 2>&1 & SIM=$!
python3 "$HERE/relay.py" > $O/relay.log 2>&1 &
ros2 launch robot_perception perception.launch.py image_topic:=/camera/image_relay > $O/perception.log 2>&1 & PER=$!
ros2 run robot_mission mock_a --ros-args -p use_sim_time:=true -p travel_sec:=12.0 > $O/mock_a.log 2>&1 & MA=$!
ros2 run robot_mission mission_node --ros-args -p use_sim_time:=true > $O/mission.log 2>&1 & MN=$!
sleep 30
timeout 120 python3 "$HERE/scen.py" $MODE
sleep 2
kill -INT -- -$MA -$MN -$SIM -$PER 2>/dev/null; sleep 8
kill -KILL -- -$MA -$MN -$SIM -$PER 2>/dev/null
true
