#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=42
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
exec ros2 launch rebotarm_moveit_config demo.launch.py model:=dm rviz_config:="$PWD/ik_mvp.rviz" "$@"
