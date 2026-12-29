#!/usr/bin/env bash
# Fresh local-only Gazebo stack. Rejection leaves the robot away from base, so run it last.
set -eu
source tools/c_link_eval/p0_logs.sh
export P2_SIM_DECISION=1 P2_GAZEBO=1 P2_FIXED_ODOM=1
export HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1
unset P0_LOCAL_LLM
t=tools/c_link_eval
python3 -c 'from p2_guard import isolated; import os, sys; sys.exit(not isolated(os.environ))'
python3 "$t/p0_stack.py" "$root/live" &
stack=$!
mission=
stop_mission() {
    if [[ -n $mission ]]; then
        kill -INT "$mission" 2>/dev/null || true
        wait "$mission" || true
        mission=
    fi
}
cleanup() {
    stop_mission
    touch "$root/live/stop"
    wait "$stack" || true
    finish_logs
}
trap cleanup EXIT
trap 'exit 130' TERM INT
for ((i=0;i<120;i++)); do
    kill -0 "$stack"
    if grep -q 'Managed nodes are active' "$root/live/nav.log" 2>/dev/null &&
       grep -q 'confirmed=NOT_WORN' "$root/live/cctv.log" &&
       grep -q 'confirmed=NOT_WORN' "$root/live/onboard.log"; then break; fi
    sleep 1
done
((i<120))
grep -q 'static_transform_publisher' "$root/live/nav.log"
if grep -q 'sim_truth_localizer' "$root/live/nav.log"; then exit 2; fi
for test in normal-1 normal-2 missing reject; do
    dir="$root/$test"
    mkdir "$dir"
    env --default-signal=INT python3 "$t/p2_return_probe.py" "$dir" >"$dir/mission.log" 2>&1 &
    mission=$!
    code=0
    python3 "$t/p0_trial.py" "$dir" "${test%-*}" return >"$dir/events.jsonl" 2>"$dir/trial.stderr" || code=$?
    echo "$code" >"$dir/result"
    stop_mission
    echo "$test $code"
    if ((code)); then exit "$code"; fi
    sleep 2
done
