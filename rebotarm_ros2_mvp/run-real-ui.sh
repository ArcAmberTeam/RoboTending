#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
source ./ros-environment.sh
export ROS_DOMAIN_ID=43
export PYTHONPATH="$PWD/../rebot-arm-control:/home/jetson/miniforge3/envs/rebot_arm/lib/python3.12/site-packages${PYTHONPATH:+:$PYTHONPATH}"
state_dir="${XDG_STATE_HOME:-$HOME/.local/state}/rebotarm-desktop"
mkdir -p -- "$state_dir"
./desktop-control.sh real-stack >"$state_dir/real-ui-backend.log" 2>&1 &
exec /usr/bin/python3 real_control_ui.py "$@"
