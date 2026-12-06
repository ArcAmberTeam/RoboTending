#!/usr/bin/env bash
# Source in Bash before running a station command. Prefer the caller's active overlay.
_launcher_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
if ! command -v ros2 >/dev/null || [[ -z ${AMENT_PREFIX_PATH:-} ]]; then
    source /opt/ros/jazzy/setup.bash || return 1
fi
if [[ -f "$_launcher_dir/src/robotending/package.xml" ]]; then
    export ROBOTENDING_LEGACY_WORKSPACE="${ROBOTENDING_LEGACY_WORKSPACE:-$_launcher_dir}"
fi
# Prefer the selected checkout to another workspace already present in the shell.
for _overlay in "$_launcher_dir/install" "$_launcher_dir/../ros/install" "$_launcher_dir/../../../install" "$_launcher_dir/../../.."; do
    if [[ -f "$_overlay/local_setup.bash" ]] &&
       [[ -e "$_overlay/share/ament_index/resource_index/packages/robotending" ||
          -e "$_overlay/robotending/share/ament_index/resource_index/packages/robotending" ]]; then
        source "$_overlay/local_setup.bash" || return 1
        break
    fi
done
if ! ros2 pkg prefix robotending >/dev/null; then
    echo 'Build the workspace with colcon and source install/setup.bash first.' >&2
    return 1
fi
# Vendor SDKs used by the existing Jetson image.
_sdk="${ROBOTENDING_DEVICE_PYTHONPATH:-/home/jetson/miniforge3/envs/rebot_arm/lib/python3.12/site-packages}"
if [[ -d "$_sdk" && ":${PYTHONPATH:-}:" != *":$_sdk:"* ]]; then
    export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}$_sdk"
fi
unset _launcher_dir _overlay _sdk
export ROS_DOMAIN_ID=42
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
