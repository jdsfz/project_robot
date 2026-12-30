#!/bin/bash
# 명령 하나로 로봇 카메라 + 사람·안전모 인식 + 머리 라벨 + 대시보드. PC 에서 실행, 끄기: Ctrl+C 한 번
# 모터는 연결하지 않음(mock). `see.sh pi` 는 Pi 쪽 절반이고 PC 쪽이 SSH 로 부른다.
HOST=${HOST:-robot-pi@100.95.117.15}
KEY=${KEY:-$HOME/.ssh/id_ed25519_pi}
source /opt/ros/jazzy/setup.bash

if [ "$1" = pi ]; then
  if pgrep -f 'raspbot_bringup/raspbot_driver|usb_cam_node_exe|robot_perception/perception_node|manual_jiy\.py|label_robot\.py' >/dev/null; then
    echo "[로봇] 카메라·인식·로봇 프로그램이 이미 켜져 있습니다. 그 터미널에서 Ctrl+C 로 끄고 다시 실행하세요."; exit 1
  fi
  source ~/usb_cam_ws/install/setup.bash; source ~/project_robot/install/setup.bash
  export ROS_DOMAIN_ID=40 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  export PYTHONPATH=$PYTHONPATH:$HOME/venvs/yolo/lib/python3.12/site-packages
  C=$(ros2 pkg prefix --share robot_perception)/config
  L=$HOME/.ros/see; mkdir -p "$L"
  set -m    # 프로그램마다 묶음을 따로 만들어 Ctrl+C 신호를 자식까지 보냄
  cat <&0 >/dev/null &    # PC 쪽이 끝나거나 연결이 끊기면 같이 끝남
  P=$!
  ros2 launch raspbot_bringup real.launch.py mock:=true camera:=true >"$L/camera.log" 2>&1 </dev/null &
  P="$P $!"
  ros2 run robot_perception perception_node --ros-args --params-file "$C/perception.yaml" \
    --params-file "$C/perception_real.yaml" --params-file "$C/perception_pi.yaml" \
    -p use_sim_time:=false >"$L/perception.log" 2>&1 </dev/null &
  P="$P $!"
  python3 "$(dirname "$0")/label_robot.py" >"$L/label.log" 2>&1 </dev/null &
  P="$P $!"
  trap '' HUP PIPE
  trap 'exec 2>/dev/null; trap "" INT TERM; for p in $P; do kill -INT -- -$p; done; wait' EXIT
  trap 'exit' INT TERM
  echo "[로봇] 카메라, 인식, 라벨을 켰습니다. 인식이 나오기까지 10초쯤 걸립니다."
  wait -n
  echo "[로봇] 끕니다. 저절로 꺼졌다면 기록을 보세요: $L"
  exit
fi

cd "$(dirname "$(readlink -f "$0")")/../.." || exit 1
if ss -ltn | grep -q ':8080 '; then
  echo "대시보드가 이미 켜져 있습니다. 그 터미널에서 Ctrl+C 로 끄고 다시 실행하세요."; exit 1
fi
source install/setup.bash
coproc ssh -i "$KEY" -o ConnectTimeout=8 -o ServerAliveInterval=5 "$HOST" 'bash ~/project_robot/tools/pi_live_view/see.sh pi' >&2
R=$COPROC_PID
sleep 4
kill -0 "$R" 2>/dev/null || { echo "로봇 쪽을 켜지 못했습니다. 위 글자를 확인하세요."; exit 1; }
echo "브라우저에서 http://localhost:8080 을 여세요. 끄기: Ctrl+C 한 번"
(for _ in $(seq 20); do sleep 1; curl -s -m 1 -o /dev/null http://localhost:8080/ && { cd /mnt/c && explorer.exe http://localhost:8080; exit; }; done) >/dev/null 2>&1 &
trap : INT
ros2 run robot_console console_node --ros-args --params-file src/robot_console/config/console.yaml \
  -p input_link:=telemetry -p telemetry_version:=2 -p telemetry_host:="${HOST#*@}" -p telemetry_port:=18766 \
  -p cctv_topic:=/cctv/image_raw/compressed -p cctv_name:="미착용 표시"
echo "로봇 쪽을 끄는 중..."
kill "$R" 2>/dev/null; wait "$R" 2>/dev/null
echo "모두 껐습니다."
