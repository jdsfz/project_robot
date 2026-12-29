# Sourced from the project root. Preserve the explicit output-directory form.
umask 077
log_tool=src/robot_mission/robot_mission/project_logs.py
managed=
case ${1-} in
  ''|-|normal-[1-9]|normal-faults|internet-moving|camera_up-moving|internet-receipt|camera_up-receipt|both-moving|both-receipt|link_up-moving)
    if [[ ${1-} == - ]]; then shift; fi
    root=$(python3 "$log_tool" new gazebo)
    managed=$root
    export ROS_LOG_DIR="$root/ros"
    mkdir "$ROS_LOG_DIR"
    ;;
  *)
    root=$1
    shift
    mkdir "$root"
    root=$(cd "$root" && pwd)
    ;;
esac
echo "C logs: $root"
finish_logs() {
  if [[ -n "$managed" ]]; then
    python3 "$log_tool" finish "$managed" || echo 'Could not mark log completion' >&2
  fi
}
trap finish_logs EXIT
