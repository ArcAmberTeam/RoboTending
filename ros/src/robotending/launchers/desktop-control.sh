#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
state_dir="${XDG_STATE_HOME:-$HOME/.local/state}/rebotarm-desktop"
mkdir -p -- "$state_dir"

notify() {
    if command -v notify-send >/dev/null; then
        notify-send "reBot ROS 2" "$1" || true
    fi
}

fail() {
    notify "$1"
    printf '%s\n' "$1" >&2
    exit 1
}

start_background() {
    local log_name="$1"
    shift
    nohup "$@" >"$state_dir/$log_name.log" 2>&1 </dev/null 9>&- &
}

move_group_in_domain() {
    local pid
    for pid in $(pgrep -u "$UID" -x move_group); do
        if grep -zFxq "ROS_DOMAIN_ID=$ROS_DOMAIN_ID" "/proc/$pid/environ" 2>/dev/null; then
            printf '%s\n' "$pid"
            return 0
        fi
    done
    return 1
}

wait_for_process() {
    local pattern="$1"
    local attempt
    for attempt in {1..40}; do
        if pgrep -u "$UID" -f -- "$pattern" >/dev/null; then return 0; fi
        sleep .25
    done
    return 1
}

node_pattern() {
    # Match the Python child that owns the node, including ros2 run console scripts.
    printf '^([^ ]*/)?python3([.][0-9]+)? (%s[.]py|.*/lib/robotending/%s)' "$1" "$1"
}

start_leader_reader() {
    local pattern="$(node_pattern leader_bridge)"'( |$)'
    if ! pgrep -u "$UID" -f -- "$pattern" >/dev/null; then
        start_background arm102 ./run-leader-teleop.sh
    fi
    wait_for_process "$pattern" || fail "Arm 102 输入桥接未启动。"
}

start_real_connection() {
    local intent="${1:-motion}"
    local operator="$(node_pattern operator_gateway)"'( |$)'
    if ! pgrep -u "$UID" -f -- "$operator" >/dev/null; then
        start_background operator-gateway ./run-operator-gateway.sh
    fi
    wait_for_process "$operator" || fail "Electron 操作台 ROS 节点未启动。"
    local driver="$(node_pattern real_arm)"'( |$)'
    local readonly="$(node_pattern real_arm)"'$'
    local pid
    if [[ "$intent" == motion ]] && pid="$(pgrep -u "$UID" -f -- "$readonly")" && [[ "$pid" =~ ^[0-9]+$ ]]; then
        kill -INT "$pid"
        for _ in {1..40}; do
            if ! kill -0 "$pid" 2>/dev/null; then break; fi
            sleep .25
        done
    fi
    if ! pgrep -u "$UID" -f -- "$driver" >/dev/null; then
        if [[ "$intent" == motion ]]; then
            start_background real-arm ./run-real-arm.sh --motion
        else
            start_background real-readonly ./run-real-arm.sh
        fi
    fi
    wait_for_process "$driver" || fail "真机关节反馈节点未启动。"
}

start_real_stack() {
    start_real_connection
    start_vision
    local tracker="$(node_pattern tag_tracking)"' .*hardware:=true( |$)'
    start_moveit run-real-moveit.sh real-moveit
    if ! pgrep -u "$UID" -f -- "$tracker" >/dev/null; then
        start_background real-tag ./run-real-tag.sh
    fi
    wait_for_process "$tracker" || fail "真机 AprilTag 追踪节点未启动。"
    start_leader_reader
    local follower="$(node_pattern real_arm102)"'( |$)'
    if ! pgrep -u "$UID" -f -- "$follower" >/dev/null; then
        start_background real-arm102 ./run-real-arm102.sh
    fi
    wait_for_process "$follower" || fail "Arm 102 真机跟随节点未启动。"
}

start_vision() {
    local operator="$(node_pattern operator_gateway)"'( |$)'
    if ! pgrep -u "$UID" -f -- "$operator" >/dev/null; then
        start_background operator-gateway ./run-operator-gateway.sh
    fi
    wait_for_process "$operator" || fail "操作台 ROS 节点未启动。"
    local camera="$(node_pattern apriltag_node)"'( |$)'
    if ! pgrep -u "$UID" -f -- "$camera" >/dev/null; then
        start_background apriltag ./run-apriltag.sh
    fi
    wait_for_process "$camera" || fail "AprilTag 相机节点未启动。"
    local yolo="$(node_pattern yolo_node)"'( |$)'
    if ! pgrep -u "$UID" -f -- "$yolo" >/dev/null; then
        start_background yolo ./run-yolo.sh
    fi
    wait_for_process "$yolo" || fail "YOLO 节点未启动。"
}

start_moveit() {
    local launch_script="$1"
    local log_name="$2"
    if move_group_in_domain >/dev/null; then return 0; fi
    start_background "$log_name" "./$launch_script" use_rviz:=false
    local attempt
    for attempt in {1..60}; do
        if move_group_in_domain >/dev/null; then return 0; fi
        sleep .25
    done
    fail "MoveIt 启动失败。日志位于 $state_dir/$log_name.log"
}

open_rviz() {
    local name="$1"
    shift
    if pgrep -u "$UID" -f -- "^/opt/ros/jazzy/lib/rviz2/rviz2 .*__node:=$name( |$)" >/dev/null; then
        notify "RViz 已在运行。"
        return
    fi
    local pid parameter_file index
    local -a arguments
    pid="$(move_group_in_domain)" || fail "未找到当前 ROS 域的 MoveIt。"
    mapfile -d '' arguments <"/proc/$pid/cmdline"
    for index in "${!arguments[@]}"; do
        if [[ "${arguments[index]}" == "--params-file" ]]; then
            parameter_file="${arguments[index+1]}"
            break
        fi
    done
    [[ -r "$parameter_file" ]] || fail "无法读取 MoveIt 的 RViz 参数。"
    start_background "$name" /opt/ros/jazzy/lib/rviz2/rviz2 -d "$(ros2 pkg prefix --share rebotarm_moveit_config)/config/ik_mvp.rviz" \
        --ros-args --params-file "$parameter_file" -r "__node:=$name" "$@"
    wait_for_process "^/opt/ros/jazzy/lib/rviz2/rviz2 .*__node:=$name( |$)" \
        || fail "RViz 启动失败。日志位于 $state_dir/$name.log"
}

action="${1:-sim-rviz}"
if [[ "$action" == "real-hold" ]]; then
    # Keep the hold command independent of any slow desktop startup.
    reply="$(./real-arm-control.sh hold 2>&1)" || fail "真机保持请求失败。$reply"
    if [[ "$reply" == *"message='hold'"* ]]; then
        notify "真机已保持当前姿态。"
    elif [[ "$reply" == *"message='fault'"* ]]; then
        fail "真机当前处于故障状态。"
    elif [[ "$reply" == *"message='disabled'"* || "$reply" == *"message='read_only'"* ]]; then
        notify "真机当前处于失能或只读状态。"
    else
        fail "未能确认真机保持状态。$reply"
    fi
    exit 0
fi

[[ $(uname -s) == Linux ]] || fail "机械臂后台服务需要 Linux 和 ROS 2，请在目标机上操作；当前 macOS 开发预览不能直接启动目标机的机械臂。"
command -v flock >/dev/null || fail "缺少 flock 启动依赖，请在目标机安装 util-linux 后重试。"
exec 9>"$state_dir/start.lock"
flock -w 25 9 || fail "另一个快捷方式正在启动。"
source ./ros-environment.sh

case "$action" in
    vision)
        start_vision
        ;;
    sim-rviz|sim-arm102|sim-tag)
        start_moveit run-ik-sim.sh simulation
        mode="${action#sim-}"
        if [[ "$mode" == "arm102" ]]; then
            start_leader_reader
        elif [[ "$mode" == "tag" ]]; then
            pattern="$(node_pattern apriltag_node)"'( |$)'
            if ! pgrep -u "$UID" -f -- "$pattern" >/dev/null; then
                start_background apriltag ./run-apriltag.sh
            fi
            wait_for_process "$pattern" || fail "AprilTag 相机节点未启动。"
            if ! pgrep -u "$UID" -f -- "$(node_pattern tag_tracking)"'$' >/dev/null; then
                start_background simulation-tag ./run-tag-tracking.sh
            fi
            wait_for_process "$(node_pattern tag_tracking)"'$' || fail "仿真追踪节点未启动。"
        fi
        ./select-arm-control.sh "$mode" >"$state_dir/simulation-mode.log" 2>&1 \
            || fail "切换仿真控制失败。日志位于 $state_dir/simulation-mode.log"
        open_rviz rebot_sim_rviz
        ;;
    real-view)
        export ROS_DOMAIN_ID=43
        pattern="$(node_pattern real_arm)"'( |$)'
        if ! pgrep -u "$UID" -f -- "$pattern" >/dev/null; then
            start_background real-readonly ./run-real-arm.sh
        fi
        wait_for_process "$pattern" || fail "真机关节反馈节点未启动。"
        start_moveit run-real-moveit.sh real-moveit
        open_rviz rebot_real_rviz -r /joint_states:=/rebotarm/joint_states
        ;;
    real-monitor)
        export ROS_DOMAIN_ID=43
        start_real_connection observe
        ;;
    real-connect)
        export ROS_DOMAIN_ID=43
        start_real_connection
        ;;
    real-handling)
        export ROS_DOMAIN_ID=43
        start_moveit run-real-moveit.sh real-moveit
        ;;
    real-stack)
        export ROS_DOMAIN_ID=43
        start_real_stack
        ;;
    *)
        fail "未知桌面快捷方式。"
        ;;
esac
