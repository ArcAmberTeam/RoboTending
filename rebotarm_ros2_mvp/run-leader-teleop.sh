#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
source ./ros-environment.sh
export PYTHONPATH="/home/jetson/miniforge3/envs/rebot_arm/lib/python3.12/site-packages${PYTHONPATH:+:$PYTHONPATH}"
exec /usr/bin/python3 leader_bridge.py "$@"
