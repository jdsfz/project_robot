#!/usr/bin/env bash
# Start after p0_stack, without any other mission node. Each trial has its own DB.
set -eu
source tools/c_link_eval/p0_logs.sh
haiku=true
if [[ ${P2_SIM_DECISION:-0} == 1 ]]; then haiku=false; fi
if [[ ${P0_LOCAL_LLM:-0} == 1 && ${P0_HAIKU:-0} != 1 ]]; then haiku=false; fi
mission=
metrics=
case_dir=
cleanup() {
  if [[ -n "$mission" ]]; then
    kill -INT "$mission" 2>/dev/null || true
    wait "$mission" || true
    mission=
  fi
  if [[ -n "$metrics" ]]; then
    kill -TERM "$metrics" 2>/dev/null || true
    wait "$metrics" || true
    metrics=
  fi
  if [[ -n "$case_dir" ]]; then
    python3 tools/c_link_eval/p0_log_views.py "$case_dir" || echo 'Log summary failed' >&2
    case_dir=
  fi
}
trap 'cleanup; finish_logs' EXIT
trap 'exit 130' INT TERM
if [[ $# == 0 ]]; then
  set -- normal-1 normal-2 normal-faults internet-moving camera_up-moving internet-receipt camera_up-receipt link_up-moving
fi
for test in "$@"; do
  case "$test" in
    normal-[1-9]|normal-faults|internet-moving|camera_up-moving|internet-receipt|camera_up-receipt|both-moving|both-receipt|link_up-moving) ;;
    *) exit 2 ;;
  esac
  dir="$root/$test"
  mkdir "$dir"
  case_dir=$dir
  echo "$test"
  python3 tools/c_link_eval/p0_metrics.py "$dir" "$$" 2>"$dir/metrics.stderr" &
  metrics=$!
  env --default-signal=INT ros2 launch robot_mission mission.launch.py env:=gazebo p0:=true p0_haiku:="$haiku" \
    params_file:="$PWD/src/robot_mission/config/mission.gazebo_demo.yaml" \
    db_path:="$dir/mission.db" d_tcp_enable:=false >"$dir/mission.log" 2>&1 &
  mission=$!
  code=0
  python3 tools/c_link_eval/p0_trial.py "$dir" "${test%-*}" "${test#*-}" > "$dir/events.jsonl" 2>"$dir/trial.stderr" || code=$?
  echo "$code" > "$dir/result"
  if [[ "$code" != 0 && "$code" != 3 ]]; then exit "$code"; fi
  cleanup
  sleep 2
done
if [[ ${P2_SIM_DECISION:-0} == 1 ]]; then
  python3 tools/c_link_eval/p0_report.py "$root" --simulated-retest > "$root/simulated-report.json"
  exit $?
fi
python3 tools/c_link_eval/p0_report.py "$root" > "$root/report.json"
