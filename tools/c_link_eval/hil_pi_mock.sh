#!/usr/bin/env bash
# On the Pi only. No camera or physical motor driver.
set -e
source /opt/ros/jazzy/setup.bash
source ~/project_robot/install/local_setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=219
unset ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_LOCALHOST_ONLY FASTRTPS_DEFAULT_PROFILES_FILE CYCLONEDDS_URI FASTDDS_DEFAULT_PROFILES_FILE
! pgrep -x raspbot_driver >/dev/null || exit 4
test "$(vcgencmd get_throttled)" = throttled=0x0
test "$(cat /sys/class/thermal/thermal_zone0/temp)" -lt 65000
timeout -s INT 42 ros2 launch raspbot_bringup real.launch.py mock:=true namespace:=hil camera:=false
