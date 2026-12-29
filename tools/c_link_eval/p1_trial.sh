#!/usr/bin/env bash
# Source the isolated local ROS overlay and start p0_stack.py first.
set -eu
umask 077
case "${2:-}" in p1_delivery|p1_low|p1_critical) ;; *) exit 2;; esac
PYTHONPATH="tools/c_link_eval:${PYTHONPATH:-}" python3 -c 'from p1_telemetry import isolated; import os,sys; sys.exit(not isolated(os.environ))'
scenario=$2
tcp=(-p d_tcp_enable:=false)
if [[ -n ${P1_MISSION_PORT:-} ]]; then
    [[ $P1_MISSION_PORT =~ ^[1-9][0-9]{3,4}$ ]] && (( P1_MISSION_PORT >= 1024 && P1_MISSION_PORT <= 65535 )) || exit 2
    tcp=(-p d_tcp_enable:=true -p d_tcp_host:=127.0.0.1 -p d_tcp_port:="$P1_MISSION_PORT")
fi
dir=$(realpath "$1")
mkdir "$dir"
export P1_BATTERY=1
python3 -m robot_mission.mission_node --ros-args \
    --params-file src/robot_mission/config/mission.gazebo_demo.yaml \
    -p use_sim_time:=true -p p0_enabled:=true -p p0_haiku:=true \
    -p sim_receipt_stale_grace_ns:=1000000000 -p db_path:="$dir/mission.db" \
    "${tcp[@]}" -r /perception/cctv/observations:=/p1/fixed \
    >"$dir/mission.log" 2>&1 &
mission=$!
finish_trial() {
    local rc=$?
    local raw=$rc
    trap - EXIT
    kill -INT "$mission" 2>/dev/null || true
    if ! timeout 10 tail --pid="$mission" -f /dev/null -s 0.1; then
        kill -TERM "$mission" 2>/dev/null || true
        timeout 3 tail --pid="$mission" -f /dev/null -s 0.1 || kill -KILL "$mission" 2>/dev/null || true
        if (( rc == 0 )); then rc=4; fi
    fi
    wait "$mission" || true
    printf '%s\n' "$raw" >"$dir/result"
    if ! python3 tools/c_link_eval/p1_diagnostic.py "$dir" --png "$dir/diagnostic.png" \
        >"$dir/diagnostic.json" 2>"$dir/diagnostic.stderr"; then
        echo "P1 diagnostic unavailable: $dir/diagnostic.stderr" >&2
        if (( rc == 0 )); then rc=3; fi
    elif (( rc == 0 )); then
        python3 - "$scenario" "$dir/diagnostic.json" <<'CHECK' || rc=3
import json
import sys
expected = {'p1_delivery': '배송 완료', 'p1_low': '미수령 복귀', 'p1_critical': '취소 후 정지 관측'}
with open(sys.argv[2]) as f:
    sys.exit(json.load(f)['outcome'] != expected[sys.argv[1]])
CHECK
    fi
    printf '%s\n' "$rc" >"$dir/verified_result"
    exit "$rc"
}
trap finish_trial EXIT
trap 'exit 130' INT TERM
python3 tools/c_link_eval/p0_trial.py "$dir" "$2" >"$dir/events.jsonl" 2>"$dir/trial.stderr"
