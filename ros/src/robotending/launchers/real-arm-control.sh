#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
source ./ros-environment.sh
export ROS_DOMAIN_ID=43

case "${1:-status}" in
    status)
        exec timeout 8 ros2 topic echo /rebotarm/control_mode std_msgs/msg/String --qos-durability transient_local --once
        ;;
    enable|hold|disable)
        exec timeout 8 ros2 service call "/rebotarm/$1" std_srvs/srv/Trigger '{}'
        ;;
    adopt)
        exec timeout 8 ros2 service call /rebotarm/adopt_hold std_srvs/srv/Trigger '{}'
        ;;
    zero)
        case "${2:-}" in
            joint[1-6]|all)
                exec timeout 8 ros2 service call /rebotarm/set_zero rebotarm_msgs/srv/SetZero "{joint_name: $2}"
                ;;
            *)
                printf 'Usage: %s zero [joint1|joint2|joint3|joint4|joint5|joint6|all]\n' "$0" >&2
                exit 2
                ;;
        esac
        ;;
    zero-undo)
        exec timeout 8 ros2 service call /rebotarm/undo_zero std_srvs/srv/Trigger '{}'
        ;;
    tag)
        exec timeout 8 ros2 service call /rebotarm/use_tag_tracking std_srvs/srv/SetBool '{data: true}'
        ;;
    arm102)
        exec timeout 8 ros2 service call /rebotarm/use_arm102 std_srvs/srv/Trigger '{}'
        ;;
    approach)
        if [[ $# != 3 || ! $2 =~ ^[0-9]+([.][0-9]+)?$ || ! $3 =~ ^[0-9]+([.][0-9]+)?$ ]]; then
            printf 'Usage: %s approach TAG_SIDE_MM STANDOFF_MM\n' "$0" >&2
            exit 2
        fi
        size="$(LC_ALL=C printf '%.6f' "$2")"
        distance="$(LC_ALL=C printf '%.6f' "$3")"
        request="{parameters: [{name: approach_tag_size_mm, value: {type: 3, double_value: $size}}, {name: approach_standoff_mm, value: {type: 3, double_value: $distance}}]}"
        reply="$(timeout 8 ros2 service call /rebotarm_tag_tracking/set_parameters_atomically rcl_interfaces/srv/SetParametersAtomically "$request")"
        printf '%s\n' "$reply"
        [[ $reply == *'successful=True'* ]] || exit 1
        reply="$(timeout 8 ros2 service call /rebotarm/use_tag_approach std_srvs/srv/Trigger '{}')"
        printf '%s\n' "$reply"
        [[ $reply == *'success=True'* ]]
        ;;
    rviz)
        exec timeout 8 ros2 service call /rebotarm/use_tag_tracking std_srvs/srv/SetBool '{data: false}'
        ;;
    *)
        printf 'Usage: %s [status|enable|hold|adopt|disable|tag|approach TAG_SIDE_MM STANDOFF_MM|arm102|rviz|zero JOINT|zero-undo]\n' "$0" >&2
        exit 2
        ;;
esac
