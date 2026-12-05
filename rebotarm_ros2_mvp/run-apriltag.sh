#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
source ./ros-environment.sh
export PYTHONPATH="$PWD/../rebot-arm-control:/home/jetson/miniforge3/envs/rebot_arm/lib/python3.12/site-packages${PYTHONPATH:+:$PYTHONPATH}"
exec /usr/bin/python3 apriltag_node.py "$@"
