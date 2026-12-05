#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
source ./ros-environment.sh
exec ros2 launch rebotarm_moveit_config demo.launch.py model:=dm rviz_config:="$(ros2 pkg prefix --share rebotarm_moveit_config)/config/ik_mvp.rviz" "$@"
