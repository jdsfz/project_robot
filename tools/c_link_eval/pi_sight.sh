#!/usr/bin/env bash
# Staged trial only. Never launch a driver or attach to ROS.
set -eo pipefail
[[ $# == 1 && $1 =~ ^[1-9][0-9]*$ ]] || exit 2
export PYTHONPATH="$PWD/src/robot_mission:$PWD/src/robot_perception"
export ONBOARD_LOCAL_PORT=18289
root="$HOME/c-field-567e258-0913"
export LD_LIBRARY_PATH="$root/llama-b13800:${LD_LIBRARY_PATH:-}"
test "$(cat /sys/class/thermal/thermal_zone0/temp)" -lt 65000
test "$(vcgencmd get_throttled)" = throttled=0x0
! pgrep -x raspbot_driver >/dev/null || exit 4
nice -n 10 "$root/llama-b13800/llama-server" -m "$root/build/onboard-llm/EXAONE-4.0-1.2B-Q4_K_M.gguf" \
  -a onboard-local --host 127.0.0.1 --port "$ONBOARD_LOCAL_PORT" -c 2048 -np 1 -t 2 --jinja --no-webui >model.log 2>&1 &
pid=$!
trap 'kill -TERM "$pid" 2>/dev/null || true; wait "$pid" || true' EXIT
trap 'exit 130' INT TERM HUP
for i in {1..20}; do
  kill -0 "$pid"
  curl -sf http://127.0.0.1:18289/health >/dev/null && break
  sleep 1
done
kill -0 "$pid"
curl -sf http://127.0.0.1:18289/health >/dev/null
~/venvs/yolo/bin/python -uB tools/c_link_eval/pi_sight.py "$1"
