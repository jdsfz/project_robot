#!/usr/bin/env bash
# Each row gets a fresh single-AMR world. Only for a local P0 Gazebo workspace.
set -eu
failed=0
run_world() {
  if ! python3 tools/c_link_eval/p0_resilience.py "$@"; then
    echo "Scenario group failed: $*" >&2
    failed=1
  fi
}
run_world cmd_up-moving rearm-only idle-away sensor_up-moving
run_world heartbeat-moving idle-away restart-moving
run_world estop-moving
run_world estop-receipt
run_world estop-return
run_world nav-moving
run_world baseline
run_world clock-reset
exit "$failed"
