#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
source ./ros-environment.sh
export ROS_DOMAIN_ID=43
exec ros2 launch rebotarm_moveit_config real_moveit.launch.py "$@"
