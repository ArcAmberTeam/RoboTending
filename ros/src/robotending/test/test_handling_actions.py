"""Exercise action tracking with real Jazzy goal handles, without arm hardware."""

import time
from types import SimpleNamespace

import pytest
import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.task import Future

from robotending.operator.handling import Handling


@pytest.mark.parametrize("outcome", ["success", "reject", "abort", "cancel", "late_cancel", "visual_adjust"])
def test_real_action_handles_finish_and_cancel_without_sticking(outcome):
    context = rclpy.context.Context()
    context.init(domain_id=186)
    node = Node("handling_action_test", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    task = Handling.__new__(Handling)
    task.owner = node
    node.mode = "hold"
    node.halt = lambda: None
    task.active, task.canceled = True, False
    task.speed_deg_s = None
    task.run_id, task.kind = "test", "pickup_test"
    task.stage, task.label, task.error = "preparing", "", ""
    task.prepared_at = time.monotonic()
    task.handles, task.waiters, task.pending_goals = [], [], set()
    task.running = None
    executed = []
    release = Future(executor=executor)

    async def execute(handle):
        executed.append(handle)
        if outcome in {"cancel", "late_cancel"} or (outcome == "visual_adjust" and len(executed) == 1):
            await release
            assert handle.is_cancel_requested
            handle.canceled()
        elif outcome == "abort":
            handle.abort()
        else:
            handle.succeed()
        return FollowJointTrajectory.Result(error_code=0)

    def cancel(_):
        # Let rclpy apply CANCELING before releasing the execute coroutine.
        executor.create_task(lambda: release.set_result(None))
        return CancelResponse.ACCEPT

    server = ActionServer(node, FollowJointTrajectory, "/test_handling_action", execute,
        goal_callback=lambda _: GoalResponse.REJECT if outcome == "reject" else GoalResponse.ACCEPT,
        cancel_callback=cancel)
    client = ActionClient(node, FollowJointTrajectory, "/test_handling_action")
    delayed = None
    actual = None

    def send(goal):
        nonlocal delayed, actual
        actual = client.send_goal_async(goal)
        if outcome != "late_cancel":
            return actual
        delayed = Future(executor=executor)
        return delayed

    async def run():
        try:
            adapter = SimpleNamespace(server_is_ready=client.server_is_ready, send_goal_async=send)
            answer = await task.action(adapter, FollowJointTrajectory.Goal(), 2,
                interrupt=(lambda: bool(executed)) if outcome == "visual_adjust" else None)
            if outcome == "visual_adjust":
                assert answer is None and task.active and not task.canceled
                # The next correction/approach action belongs to the same run.
                answer = await task.action(adapter, FollowJointTrajectory.Goal(), 2)
            return answer
        except Exception as error:
            if not task.canceled:
                task.stop(str(error))

    def poll():
        if outcome == "cancel" and task.handles and not task.canceled:
            task.stop("operator stop")
        if outcome == "late_cancel" and actual is not None and actual.done() and not task.canceled:
            task.stop("operator stop")
            delayed.set_result(actual.result())
        task.poll(time.monotonic())

    timer = node.create_timer(.01, poll)
    try:
        assert client.wait_for_server(timeout_sec=3)
        task.running = executor.create_task(run)
        deadline = time.monotonic()+5
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.02)
            if task.running.done() and not task.handles and not task.pending_goals:
                task.poll(time.monotonic())
                break
        assert task.running.done()
        assert not task.handles and not task.pending_goals
        if outcome == "success":
            assert task.running.result().error_code == 0
            assert not task.canceled
        elif outcome == "visual_adjust":
            assert task.running.result().error_code == 0
            assert len(executed) == 2 and executed[1].status == GoalStatus.STATUS_SUCCEEDED
            assert task.active and not task.canceled and not task.error
            assert executed[0].status == GoalStatus.STATUS_CANCELED
        else:
            assert not task.active and task.stage == "error"
            assert "unhashable" not in task.error
            if outcome in {"cancel", "late_cancel", "visual_adjust"}:
                assert executed and executed[0].status == GoalStatus.STATUS_CANCELED
            elif outcome == "reject":
                assert "拒绝" in task.error
            else:
                assert "未成功" in task.error
    finally:
        node.destroy_timer(timer)
        client.destroy()
        server.destroy()
        executor.shutdown()
        node.destroy_node()
        context.try_shutdown()
