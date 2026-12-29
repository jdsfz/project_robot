#!/usr/bin/env bash
# Run from checkout. No root, deployment target, live ROS graph or network.
set -euo pipefail
work=$(mktemp -d)
echo "PC test: $work"
python3 tools/c_deploy/pack.py --output "$work"
cd "$work"
sha256sum -c robot-c.tar.gz.sha256
tar -xzf robot-c.tar.gz
cd robot-c
release=(python3 tools/c_deploy/release.py --host-test --root "$work")
"${release[@]}" verify
"${release[@]}" install
"${release[@]}" check
current="$work/host-test/current"
old=$(readlink -e "$current")
"${release[@]}" install
next=$(readlink -e "$current")
[[ "$old" != "$next" ]]
"${release[@]}" rollback "$(basename "$old")"
[[ "$(readlink -e "$current")" == "$old" ]]
echo '# test corruption' >> "$next/install/robot_mission/share/robot_mission/config/mission.real.yaml"
if "${release[@]}" rollback "$(basename "$next")"; then
    echo 'Modified release was accepted' >&2
    exit 1
fi
[[ "$(readlink -e "$current")" == "$old" ]]
"${release[@]}" check
rc=0
python3 "$current/source/tools/c_link_eval/real_preflight.py" --json > "$work/preflight.json" || rc=$?
[[ $rc == 1 ]]
grep -q 'sim_min_battery must be set' "$work/preflight.json"
echo 'PC smoke passed'
