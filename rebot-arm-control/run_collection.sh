#!/usr/bin/env bash
set -e
APP_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ " $(id -G) " != *" 20 "* ]]; then
    command_line="$(printf '%q ' "$APP_DIR/run_collection.sh" "$@")"
    exec sg dialout -c "$command_line"
fi
unset PYTHONHOME
export PYTHONPATH="$APP_DIR/vendor:/home/jetson/miniforge3/envs/rebot_arm/lib/python3.12/site-packages:/home/jetson/rebot_lerobot/lerobot/src"
cd "$APP_DIR"
exec /usr/bin/python3 "$APP_DIR/collect_handeye.py" "$@"
