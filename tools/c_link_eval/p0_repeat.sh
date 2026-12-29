#!/usr/bin/env bash
# Repeat five independent deliveries with live Haiku. Requires the local P0 environment.
set -eu
source tools/c_link_eval/p0_logs.sh
if [[ $# == 0 ]]; then set -- normal-1 normal-2 normal-3 normal-4 normal-5; fi
export HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1
python3 tools/c_link_eval/p0_stack.py "$root/live" &
stack=$!
cleanup() {
  if [[ -d "$root/live" ]]; then touch "$root/live/stop"; fi
  wait "$stack" || true
}
trap 'cleanup; finish_logs' EXIT
trap 'exit 130' TERM INT
for ((i=0;i<120;i++)); do
  kill -0 "$stack"
  if grep -q 'Managed nodes are active' "$root/live/nav.log" 2>/dev/null &&
     grep -q 'confirmed=NOT_WORN' "$root/live/cctv.log" &&
     grep -q 'confirmed=NOT_WORN' "$root/live/onboard.log"; then
    rounds=${P0_ROUNDS:-1}
    [[ $rounds =~ ^[1-9][0-9]?$ ]] || exit 2
    failed=0
    for ((n=1;n<=rounds;n++)); do
      suite="$root/suite"
      if (( rounds > 1 )); then suite="$root/round-$n"; fi
      kill -0 "$stack"
      bash tools/c_link_eval/p0_suite.sh "$suite" "$@" || failed=1
    done
    if [[ ${P2_SIM_DECISION:-0} == 1 ]]; then
      python3 tools/c_link_eval/p0_matrix.py "$root" --rounds "$rounds" --simulated-retest > "$root/simulated.json" || failed=1
    fi
    exit "$failed"
  fi
  sleep 1
done
echo 'Navigation or recognition not ready' >&2
exit 1
