#!/usr/bin/env bash
# P2 trials against one running P2 stack. One scenario at a time.
# exit: the first failure wins. 5 recorder, 6 geometry, 7 clock helper, 130 INT, 143 TERM.
set -eu
umask 077
t=tools/c_link_eval
python3 -c 'from p2_guard import isolated; import os,sys; sys.exit(not (isolated(os.environ) and os.getenv("P2_GAZEBO")=="1" and os.getenv("P0_RESILIENCE")=="1"))'
root=$(realpath "$1")
case "$2" in delivery|slow|critical|blocked|combined) ;; *) exit 2;; esac
test -d "$root/live" && test ! -e "$root/live/stop" || exit 2
label=${3:-$2}
[[ $label == "$2" || ( $2 == delivery && $label =~ ^round_[0-9]{2}$ ) ]] || exit 2
d="$root/$label"
mkdir "$d"
rec= geo= clock=
# Wait up to $2 s for our own child $1, then TERM it, then KILL it. Returns its exit status.
# All time limits here are C choices, not agreed with other parts.
settle() {
    if ! timeout "$2" tail --pid="$1" -f /dev/null -s 0.1; then
        kill -TERM "$1" 2>/dev/null || true
        timeout 5 tail --pid="$1" -f /dev/null -s 0.1 || kill -KILL "$1" 2>/dev/null || true
    fi
    wait "$1"
}
finish() {
    local code=$?
    trap : INT TERM     # a second signal must not cut the cleanup short
    trap - EXIT
    touch "$d/stop" || true
    # geo and clock are still set only when the trial was cut short.
    if [[ -n $clock ]]; then pkill -TERM -P "$clock" -x sleep || true; fi
    if [[ -n $geo$clock ]]; then kill -TERM $geo $clock 2>/dev/null || true; fi
    if [[ -n $geo ]]; then settle "$geo" 5 || true; fi
    if [[ -n $clock ]]; then settle "$clock" 75 || true; fi     # restores the speed before it ends
    if [[ -n $rec ]]; then settle "$rec" 30 || (( code )) || code=5; fi
    printf '%s\n' "$code" >"$d/exit"
    exit "$code"
}
trap finish EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
python3 "$t/p2_metrics.py" "$d" >"$d/metrics.log" 2>&1 &
rec=$!
for i in {1..100}; do
    test ! -f "$d/ready" || break
    kill -0 "$rec" || exit 5
    sleep .1
done
test -f "$d/ready" || exit 5
case "$2" in
delivery|slow)
    python3 "$t/p2_geometry.py" "$d" --seconds 42 >"$d/geometry.log" 2>&1 &
    geo=$!
    if [[ $2 == slow ]]; then
        (sleep 14 && exec python3 "$t/p0_clock.py" speed --factor 0.4 --seconds 10) >"$d/clock.log" 2>&1 &
        clock=$!
    fi
    rc=0
    bash "$t/p1_trial.sh" "$d/run" p1_delivery || rc=$?
    settle "$geo" 75 || (( rc )) || rc=6
    geo=
    if [[ -n $clock ]]; then settle "$clock" 75 || (( rc )) || rc=7; fi
    clock=
    exit "$rc";;
critical) bash "$t/p1_trial.sh" "$d/run" p1_critical;;
*) python3 "$t/p2_fault.py" "$root" "$2" >"$d/fault.log" 2>&1;;
esac
