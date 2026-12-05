"""Verify the official B601-DM MoveIt stack against simulated hardware."""
import copy
import math
import time

import rclpy
from controller_manager_msgs.srv import ListHardwareComponents
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, RobotState
from moveit_msgs.srv import GetPositionFK, GetPositionIK, GetStateValidity
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from visualization_msgs.msg import InteractiveMarkerControl, InteractiveMarkerFeedback
from visualization_msgs.srv import GetInteractiveMarkers


ARM = [f"joint{i}" for i in range(1, 7)]
TIP = "gripper_tcp"


def main():
    rclpy.init()
    node = rclpy.create_node("verify_rebot_dm_ik")
    try:
        def wait(future, timeout=15):
            rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
            if not future.done():
                raise RuntimeError("ROS call timed out")
            return future.result()

        def service(kind, name):
            client = node.create_client(kind, name)
            if not client.wait_for_service(timeout_sec=15):
                raise RuntimeError(f"Missing service: {name}")
            return client

        component_client = service(ListHardwareComponents, "/controller_manager/list_hardware_components")
        hardware = wait(component_client.call_async(ListHardwareComponents.Request())).component
        if not hardware or any(not item.plugin_name.startswith("mock_components/") for item in hardware):
            raise RuntimeError("This verifier may execute only with mock hardware")
        print("Mock hardware:", [(item.name, item.plugin_name) for item in hardware], flush=True)

        last_joint_state = []
        node.create_subscription(JointState, "/joint_states", lambda msg: last_joint_state.__setitem__(slice(None), [msg]), qos_profile_sensor_data)
        for _ in range(30):
            rclpy.spin_once(node, timeout_sec=0.3)
            if last_joint_state and all(j in last_joint_state[0].name for j in ARM):
                break
        if not last_joint_state:
            raise RuntimeError("No simulated joint feedback")
        initial = RobotState(joint_state=copy.deepcopy(last_joint_state[0]))
        initial.joint_state.velocity = []
        initial.joint_state.effort = []
        initial.joint_state.header.stamp = node.get_clock().now().to_msg()
        order = initial.joint_state.name
        initial_positions = dict(zip(order, initial.joint_state.position))

        fk = service(GetPositionFK, "/compute_fk")
        ik = service(GetPositionIK, "/compute_ik")
        validity = service(GetStateValidity, "/check_state_validity")

        def fk_tip(state):
            req = GetPositionFK.Request(fk_link_names=[TIP], robot_state=state)
            req.header.frame_id = "base_link"
            result = wait(fk.call_async(req))
            if result.error_code.val != 1 or not result.pose_stamped:
                raise RuntimeError(f"FK failed: {result.error_code.val}")
            return result.pose_stamped[0]

        initial_tip = fk_tip(initial)
        sol = None
        for offsets in (
            (0.10, -0.16, -0.22, 0.12, -0.15, 0.10),
            (-0.18, -0.12, -0.29, 0.18, 0.19, -0.15),
            (0.17, -0.25, -0.34, 0.22, -0.19, 0.12),
        ):
            target_state = copy.deepcopy(initial)
            for name, delta in zip(ARM, offsets):
                target_state.joint_state.position[order.index(name)] += delta
            if not wait(validity.call_async(GetStateValidity.Request(robot_state=target_state, group_name="arm"))).valid:
                continue
            pose = fk_tip(target_state)
            pose.header.stamp.sec = 0
            pose.header.stamp.nanosec = 0
            req = GetPositionIK.Request()
            req.ik_request.group_name = "arm"
            req.ik_request.ik_link_name = TIP
            req.ik_request.pose_stamped = pose
            req.ik_request.robot_state = initial
            req.ik_request.avoid_collisions = True
            req.ik_request.timeout.sec = 2
            result = wait(ik.call_async(req))
            if result.error_code.val == 1:
                joints = dict(zip(result.solution.joint_state.name, result.solution.joint_state.position))
                if all(abs(joints[j] - initial_positions[j]) > 0.005 for j in ARM):
                    sol = result.solution
                    break
        if sol is None:
            raise RuntimeError("No valid six-axis IK solution")
        error_mm = 1000 * math.dist(
            (pose.pose.position.x, pose.pose.position.y, pose.pose.position.z),
            tuple(getattr(fk_tip(sol).pose.position, key) for key in ("x", "y", "z")),
        )
        moved_mm = 1000 * math.dist(
            (pose.pose.position.x, pose.pose.position.y, pose.pose.position.z),
            (initial_tip.pose.position.x, initial_tip.pose.position.y, initial_tip.pose.position.z),
        )
        assert error_mm < 2 and moved_mm > 10, (error_mm, moved_mm)
        print(f"IK_OK; arm -> {TIP}; goal displacement {moved_mm:.1f} mm; position error {error_mm:.3f} mm", flush=True)
        print("IK joint deltas in degrees:", {j: round(math.degrees(joints[j] - initial_positions[j]), 2) for j in ARM}, flush=True)


        marker_namespace = "/rviz_moveit_motion_planning_display/robot_interaction_interactive_marker_topic"
        marker_client = service(GetInteractiveMarkers, marker_namespace + "/get_interactive_markers")
        marker_request = GetInteractiveMarkers.Request()
        markers = wait(marker_client.call_async(marker_request)).markers
        marker = next(item for item in markers if item.name.startswith("EE:goal_"))
        modes = {control.interaction_mode for control in marker.controls}
        assert InteractiveMarkerControl.MOVE_AXIS in modes and InteractiveMarkerControl.ROTATE_AXIS in modes
        assert marker.header.frame_id == pose.header.frame_id
        pub = node.create_publisher(InteractiveMarkerFeedback, marker_namespace + "/feedback", 10)
        for _ in range(15):
            if pub.get_subscription_count():
                break
            rclpy.spin_once(node, timeout_sec=0.1)
        assert pub.get_subscription_count() > 0
        feedback = InteractiveMarkerFeedback(
            header=pose.header, client_id="b601_ik_sim_validation", marker_name=marker.name,
            event_type=InteractiveMarkerFeedback.POSE_UPDATE, pose=pose.pose,
        )

        def xyz(pos):
            return pos.x, pos.y, pos.z

        start_marker = xyz(marker.pose.position)
        assert math.dist(start_marker, xyz(pose.pose.position)) > .01
        pub.publish(feedback)
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            markers = wait(marker_client.call_async(marker_request)).markers
            moved_marker = next(item for item in markers if item.name == marker.name)
            marker_error = math.dist(xyz(moved_marker.pose.position), xyz(pose.pose.position))
            if marker_error < .002:
                break
            rclpy.spin_once(node, timeout_sec=.15)
        else:
            raise RuntimeError("RViz did not update the goal marker in response to pose feedback")
        print(f"RVIZ_DRAG_FEEDBACK_OK; {marker.name}; position error {marker_error*1000:.3f} mm", flush=True)

        move = ActionClient(node, MoveGroup, "/move_action")
        if not move.wait_for_server(timeout_sec=15):
            raise RuntimeError("Missing /move_action")
        goal = MoveGroup.Goal()
        goal.request.group_name = "arm"
        goal.request.num_planning_attempts = 5
        goal.request.allowed_planning_time = 5.0
        goal.request.max_velocity_scaling_factor = 0.25
        goal.request.max_acceleration_scaling_factor = 0.25
        goal.request.start_state.is_diff = True
        goal.request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=j, position=joints[j], tolerance_above=0.001,
                            tolerance_below=0.001, weight=1.0) for j in ARM
        ])]
        goal.planning_options.plan_only = False
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        handle = wait(move.send_goal_async(goal))
        if not handle.accepted:
            raise RuntimeError("MoveGroup goal rejected")
        outcome = wait(handle.get_result_async(), timeout=35).result
        if outcome.error_code.val != 1:
            raise RuntimeError(f"Plan/execute failed: {outcome.error_code.val}")
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.1)
        measured = dict(zip(last_joint_state[0].name, last_joint_state[0].position))
        residual = max(abs(joints[j] - measured[j]) for j in ARM)
        assert residual < 0.005, residual
        print(f"SIM_EXECUTE_OK; {len(outcome.planned_trajectory.joint_trajectory.points)} points; max simulated joint error {math.degrees(residual):.3f} deg", flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
