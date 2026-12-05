#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
source ./ros-environment.sh
export ROS_DOMAIN_ID=43
exec /usr/bin/python3 tag_tracking.py --ros-args --params-file "$(ros2 pkg prefix --share robotending)/config/real-tag-params.yaml" -p hardware:=true "$@"
