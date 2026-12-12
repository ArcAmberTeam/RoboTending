"""Collision-checked planning and measured execution for explicit handling tasks."""

import math
import numpy as np
import cv2
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, Point, Quaternion
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, RobotState
from moveit_msgs.srv import GetCartesianPath
from rclpy.action import ActionClient
from rebotarm_msgs.action import Grip
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from robotending.arm.contract import ARM, TRAJECTORY_SPEED_LIMIT_DEG_S
from .handling_geometry import inverse, tcp
from .handling_settings import DEFAULT_SPEED_DEG_S, validate_speed
from .handling_timing import smooth_path


def pose_message(matrix):
    # Stable conversion even for the 180-degree tool-down orientation.
    vector = cv2.Rodrigues(matrix[:3, :3])[0].reshape(3)
    angle = float(np.linalg.norm(vector))
    xyz = vector * (math.sin(angle/2)/angle if angle > 1e-9 else .5)
    return Pose(position=Point(x=float(matrix[0, 3]), y=float(matrix[1, 3]), z=float(matrix[2, 3])),
                orientation=Quaternion(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]), w=math.cos(angle/2)))


def retime(trajectory, start, limits, model, *, cartesian=False, speed_deg_s=DEFAULT_SPEED_DEG_S):
    """Ignore planner timing: enforce the physical driver's slower limits."""
    if set(trajectory.joint_names) != set(ARM) or len(trajectory.joint_names) != 6:
        raise ValueError("规划结果缺少六轴关节")
    order = [trajectory.joint_names.index(name) for name in ARM]
    points = [np.array(point.positions)[order] for point in trajectory.points]
    if not 1 <= len(points) <= 1999 or np.max(np.abs(points[0]-start)) > .015:
        raise ValueError("轨迹起点与实机关节不一致")
    result = JointTrajectory(joint_names=list(ARM))
    previous = np.array(start)
    path, intervals = [previous], []
    configured = validate_speed(speed_deg_s)
    speed = math.radians(min(TRAJECTORY_SPEED_LIMIT_DEG_S, configured * (.5 if cartesian else 1.)))
    linear_speed = .0175 * configured/DEFAULT_SPEED_DEG_S
    for point in points:
        if not np.all(np.isfinite(point)) or any(not lo <= p <= hi for p, (lo, hi) in zip(point, limits)):
            raise ValueError("规划轨迹超出真机软限位")
        delta = float(np.max(np.abs(point-previous)))
        if delta < 1e-7: continue
        if delta > .18: raise ValueError("规划关节步长过大")
        dt = delta/speed
        if cartesian:
            dt = max(dt, float(np.linalg.norm(tcp(model, point)[0][:3, 3]-tcp(model, previous)[0][:3, 3]))/linear_speed)
        path.append(point)
        intervals.append(dt)
        previous = point
    if sum(intervals) > 84.9: raise ValueError("单段运动超过 85 秒，请调整工位")
    samples = smooth_path(path, intervals, math.radians(min(4., configured))*(.5 if cartesian else 1.)) if intervals else [(0., previous)]
    elapsed = samples[-1][0]+.1
    if elapsed > 85: raise ValueError("单段运动超过 85 秒，请调整工位")
    if len(samples) > 1999: raise ValueError("平滑轨迹采样超过驱动上限")
    for at, point in samples:
        at += .1
        result.points.append(JointTrajectoryPoint(positions=point.tolist(),
            time_from_start=Duration(sec=int(at), nanosec=int((at % 1)*1e9))))
    return result, elapsed


class CartesianPathUnavailable(ValueError):
    """MoveIt could not plan this candidate. No trajectory was dispatched."""


class HandlingMotion:
    def __init__(self, task):
        self.task, self.owner = task, task.owner
        self.plan = ActionClient(self.owner, MoveGroup, "/move_action")
        self.arm = ActionClient(self.owner, FollowJointTrajectory, "/rebotarm/follow_joint_trajectory")
        self.gripper = ActionClient(self.owner, Grip, "/rebotarm/gripper/move")
        self.cartesian = self.owner.create_client(GetCartesianPath, "/compute_cartesian_path")

    def ready(self):
        return (all(client.server_is_ready() for client in (self.plan, self.arm, self.gripper))
                and self.cartesian.service_is_ready())

    def q(self):
        return np.array([self.owner.joints[name] for name in ARM])

    def robot_state(self):
        names = [*ARM, "finger_left"]
        return RobotState(is_diff=True, joint_state=JointState(name=names,
            position=[float(self.owner.joints[name]) for name in names]))

    async def move(self, target, *, cartesian=False, base_only=False, interrupt=None, via=()):
        task, owner = self.task, self.owner
        start = self.q()
        if cartesian:
            request = GetCartesianPath.Request(group_name="arm", link_name="gripper_tcp",
                start_state=self.robot_state(), waypoints=[pose_message(pose) for pose in (*via, target)],
                max_step=.003, jump_threshold=2., avoid_collisions=True,
                max_velocity_scaling_factor=.05, max_acceleration_scaling_factor=.05)
            request.header.frame_id = "base_link"
            request.path_constraints = self.bounds()
            answer = await task.wait(self.cartesian.call_async(request), 12)
            if answer.error_code.val != 1 or answer.fraction < .999:
                raise CartesianPathUnavailable(f"直线取放路径不完整（{answer.fraction:.0%}），已保持")
            trajectory = answer.solution.joint_trajectory
        else:
            destination = target if np.shape(target) == (6,) else await task.compute(
                inverse, owner.snapshot_model, start, target, owner.snapshot_limits)
            goal = MoveGroup.Goal()
            goal.request.group_name = "arm"
            goal.request.start_state = self.robot_state()
            goal.request.allowed_planning_time = 5.
            goal.request.num_planning_attempts = 2
            goal.request.max_velocity_scaling_factor = .05
            goal.request.max_acceleration_scaling_factor = .05
            goal.request.path_constraints = self.bounds(start if base_only else None)
            goal.request.goal_constraints = [Constraints(joint_constraints=[
                JointConstraint(joint_name=name, position=float(q), tolerance_above=.0005,
                    tolerance_below=.0005, weight=1.) for name, q in zip(ARM, destination)])]
            goal.planning_options.plan_only = True
            goal.planning_options.planning_scene_diff.is_diff = True
            goal.planning_options.planning_scene_diff.robot_state.is_diff = True
            result = await task.action(self.plan, goal, 15)
            if result.error_code.val != 1: raise ValueError(f"未找到无碰撞路径（{result.error_code.val}）")
            trajectory = result.planned_trajectory.joint_trajectory
        if np.max(np.abs(self.q()-start)) > .01: raise ValueError("规划期间机械臂位置改变")
        trajectory, duration = retime(trajectory, start, owner.snapshot_limits, owner.snapshot_model, cartesian=cartesian, speed_deg_s=task.speed_deg_s)
        if interrupt is not None and interrupt(): return False
        if len(trajectory.points) < 2: return True
        result = await task.action(self.arm, FollowJointTrajectory.Goal(trajectory=trajectory), duration+12, interrupt=interrupt)
        if result is None:
            await task.pause(.4)
            return False
        if result.error_code != 0: raise ValueError(f"实机轨迹执行失败：{result.error_string}")
        await task.pause(.35)
        if np.max(np.abs(self.q()-trajectory.points[-1].positions)) > math.radians(.7):
            raise ValueError("实机关节未到达规划终点")
        return True

    def bounds(self, base_start=None):
        result = Constraints()
        for index, (name, (low, high)) in enumerate(zip(ARM, self.owner.snapshot_limits)):
            if base_start is not None and index > 0:
                low, high = max(low, base_start[index]-.0008), min(high, base_start[index]+.0008)
            result.joint_constraints.append(JointConstraint(joint_name=name,
                position=(low+high)/2, tolerance_above=(high-low)/2, tolerance_below=(high-low)/2, weight=1.))
        return result

    async def grip(self, opening):
        result = await self.task.action(self.gripper, Grip.Goal(opening_m=float(opening), max_torque_nm=.2), 22)
        if opening > .05:
            if not result.reached or result.opening_m < .0565: raise ValueError("夹爪未完全张开")
        elif not result.contact or not .037 <= result.opening_m <= .043:
            raise ValueError(f"未确认夹住 40 mm 夹持槽，实际开口 {result.opening_m*1000:.1f} mm")
        return result
