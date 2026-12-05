#!/usr/bin/env bash
set -e
APP_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

# Older desktop sessions may predate the user's dialout membership. Re-enter
# only this launcher with the required group; SSH sessions already having the
# group skip this branch. printf %q preserves arguments such as --smoke-test.
if [[ " $(id -G) " != *" 20 "* ]]; then
    command_line="$(printf '%q ' "$APP_DIR/run.sh" "$@")"
    exec sg dialout -c "$command_line"
fi

# System Python supplies the Xft Tk build with clear Noto CJK rendering.
# Both Python installations are CPython 3.12 on this Jetson, so the existing
# LeRobot environment and its native modules remain usable without hardware
# lifecycle changes. Editable LeRobot lives in the source tree, not a .pth
# directory processed for PYTHONPATH, so both entries are required.
unset PYTHONHOME
export PYTHONPATH="$APP_DIR/vendor:/home/jetson/miniforge3/envs/rebot_arm/lib/python3.12/site-packages:/home/jetson/rebot_lerobot/lerobot/src"
cd "$APP_DIR"
exec /usr/bin/python3 "$APP_DIR/app.py" "$@"
