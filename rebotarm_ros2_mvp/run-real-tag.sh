#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
source ./ros-environment.sh
export ROS_DOMAIN_ID=43
export PYTHONPATH="$PWD/../rebot-arm-control:/home/jetson/miniforge3/envs/rebot_arm/lib/python3.12/site-packages${PYTHONPATH:+:$PYTHONPATH}"
exec /usr/bin/python3 tag_tracking.py --ros-args --params-file "$PWD/real-tag-params.yaml" -p hardware:=true "$@"
