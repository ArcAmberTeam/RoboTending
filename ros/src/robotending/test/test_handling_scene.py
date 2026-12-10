"""Opt-in integration against a real planner, with no hardware controller."""
import math
import os
from pathlib import Path
import signal
import subprocess
import time
from types import SimpleNamespace

import numpy as np
import pytest
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetStateValidity, GetCartesianPath
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Header

from robotending.arm.contract import ARM, arm_description, joint_limits
from robotending.approach.snapshot_approach import camera_model
from robotending.operator.handling_geometry import grip_pose, inverse
from robotending.operator.handling_motion import pose_message
from robotending.operator.handling_scene import HandlingScene
from robotending_core.arm.robot_model import compose_transform


@pytest.mark.skipif(os.getenv("ROBOTENDING_TEST_MOVEIT") != "1", reason="isolated MoveIt integration opt-in")
def test_cad_scene_attachment_and_complete_insertion(tmp_path):
    assert os.environ.get("ROS_DOMAIN_ID") == "187", "Never launch this fixture in a hardware domain"
    log = (tmp_path / "moveit.log").open("w")
    process = subprocess.Popen([
        "ros2", "launch", "rebotarm_moveit_config", "real_moveit.launch.py", "use_rviz:=false",
    ], stdout=log, stderr=log, start_new_session=True)
    rclpy.init()
    node = Node("handling_scene_validation")
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def result(future, timeout=10):
        executor.spin_until_future_complete(future, timeout_sec=timeout)
        assert future.done(), "Isolated planner timed out"
        return future.result()

    try:
        share = Path(get_package_share_directory("robotending"))
        config = yaml.safe_load((share / "config/real-tag-params.yaml").read_text())["/**"]["ros__parameters"]
        model, limits = camera_model(arm_description(), ARM, config), joint_limits()
        node.share, node.snapshot_model = share, model
        q = np.zeros(6)
        publisher = node.create_publisher(JointState, "/rebotarm/joint_states", 10)

        def state():
            return JointState(header=Header(stamp=node.get_clock().now().to_msg()),
                              name=[*ARM, "finger_left"], position=[*q, .0285])

        node.create_timer(.04, lambda: publisher.publish(state()))

        class Task:
            owner = node
            loaded = False
            motion = SimpleNamespace(q=lambda: q)

            async def wait(self, future, seconds):
                return await future

            async def compute(self, operation, *args):
                return operation(*args)

        scene = HandlingScene(Task())
        validity = node.create_client(GetStateValidity, "/check_state_validity")
        deadline = time.monotonic() + 20
        while not scene.ready() or not validity.service_is_ready():
            assert time.monotonic() < deadline, "MoveIt unavailable"
            executor.spin_once(timeout_sec=.1)
        board = compose_transform((.25, 0, 0), (0, 0, math.pi / 2))
        result(executor.create_task(scene.setup(board)), 15)
        for height in (.06, .03, 0):
            q = inverse(model, q, grip_pose(board, height), limits)
            answer = result(validity.call_async(GetStateValidity.Request(
                robot_state=RobotState(joint_state=state()), group_name="arm")))
            assert answer.valid, [(c.contact_body_1, c.contact_body_2) for c in answer.contacts]
        # MoveIt implicitly removes a world body when attaching it; an extra
        # removal in the same scene diff must not invalidate the transaction.
        result(executor.create_task(scene.contacts(True)))
        result(executor.create_task(scene.attach()))
        assert scene.attached
        result(executor.create_task(scene.detach(board)))
        result(executor.create_task(scene.contacts(False)))
        q = inverse(model, q, grip_pose(board, .06), limits)
        cartesian = node.create_client(GetCartesianPath, "/compute_cartesian_path")
        request = GetCartesianPath.Request(group_name="arm", link_name="gripper_tcp",
            start_state=RobotState(is_diff=True, joint_state=state()),
            waypoints=[pose_message(grip_pose(board))], max_step=.003, avoid_collisions=True)
        request.header.frame_id = "base_link"
        answer = result(cartesian.call_async(request))
        assert answer.fraction > .999 and answer.error_code.val == 1
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=5)
        log.close()
