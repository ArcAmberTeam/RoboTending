#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
source ./ros-environment.sh
export ROS_DOMAIN_ID=43
exec ros2 run robotending operator_gateway
