"""Freeze a Tag in base coordinates and solve camera centering, range and roll."""
from dataclasses import dataclass
import math

import numpy as np

from robotending_core.arm.robot_model import compose_transform
from robotending.approach.tag_detour import TagCameraKinematics
from robotending_core.approach.whole_arm_approach import feature_jacobian, solve_bounded


def camera_model(description, names, config):
    axes = np.asarray(config["camera_axes_tcp"])
    basis = np.eye(3)[:, np.abs(axes) - 1] * np.sign(axes)
    mount = compose_transform(rpy=config["camera_mount_rpy_rad"])[:3, :3]
    return TagCameraKinematics(description, names, np.array(config["camera_offset_tcp_m"]), mount @ basis)


@dataclass(frozen=True)
class Snapshot:
    target: np.ndarray
    edge: np.ndarray
    normal: np.ndarray
    standoff: float
    focal: float

    @classmethod
    def capture(cls, model, q, position, rotation, standoff, focal, size):
        camera, basis, _, _ = model.camera(q)
        if not .08 <= position[2] <= 2.5 or np.linalg.norm(position) < standoff - .005:
            raise ValueError("目标过近或测距超出范围。")
        normal = basis @ rotation[:, 2]
        if normal @ (basis @ position) > 0:
            normal = -normal
        if -normal @ (basis @ position) < .04:
            raise ValueError("Tag 平面视角过斜，无法可靠估计接近方向。")
        return cls(camera + basis @ position, basis @ rotation[:, 0] * size / 2, normal, standoff, focal)

    def features(self, model, q):
        camera, basis, axes, origins = model.camera(q)
        points = np.array([self.target, self.target + self.edge, self.target - self.edge])
        views = (points - camera) @ basis
        if np.min(views[:, 2]) < .04:
            return None
        matrices = [feature_jacobian(v, -basis.T @ np.cross(axes, p - origins).T)
                    for p, v in zip(points, views)]
        bearing = views[:, :2] / views[:, 2:3]
        dx, dy = bearing[1] - bearing[2]
        if dx*dx + dy*dy < 1e-6:
            return None
        slope = np.array([-dy, dx]) @ (matrices[1][:2] - matrices[2][:2]) / (dx*dx + dy*dy)
        angle = (math.atan2(dy, dx) + math.pi / 2) % math.pi - math.pi / 2
        return (np.r_[bearing[0], np.linalg.norm(views[0]) - self.standoff, angle],
                np.vstack((matrices[0], slope)))

    def reached(self, values):
        return (np.linalg.norm(values[:2]) * self.focal <= 6 and abs(values[2]) <= .005
                and abs(values[3]) <= math.radians(3))

    def solutions(self, model, start, limits):
        lower, upper = np.asarray(limits).T
        seeds = ([0]*6, [0,-20,-25,0,25,0], [0,18,-35,0,-20,0],
                 [15,-35,-55,20,40,-20], [-15,-35,-55,-20,-40,20])
        goals = []
        for seed in seeds:
            q = np.clip(start + np.radians(seed), lower, upper)
            for _ in range(75):
                sample = self.features(model, q)
                if sample is None:
                    break
                values, jac = sample
                if (np.linalg.norm(values[:2]) * self.focal <= 3 and abs(values[2]) <= .0025
                        and abs(values[3]) <= math.radians(1.5)):
                    if ((model.camera(q)[0] - self.target) @ self.normal > .04
                            and all(np.max(np.abs(q-old)) > .035 for old in goals)):
                        goals.append(q)
                    break
                weights = np.array([1., 1., 5., .55])
                step = solve_bounded(weights[:, None] * jac, -weights * values,
                                     np.maximum(lower-q, -.09), np.minimum(upper-q, .09))
                if np.max(np.abs(step)) < .0001:
                    break
                q = np.clip(q + step, lower, upper)
        return sorted(goals, key=lambda goal: np.linalg.norm(goal-start))


def snapshot_goal(snapshot, model, joints, limits, speed, *, fine_motion=False):
    from geometry_msgs.msg import Point, Pose, Quaternion, Vector3
    from moveit_msgs.action import MoveGroup
    from moveit_msgs.msg import BoundingVolume, Constraints, JointConstraint, PositionConstraint
    from shape_msgs.msg import SolidPrimitive
    from std_msgs.msg import Header

    solutions = snapshot.solutions(model, joints, limits)
    if not solutions:
        raise ValueError("当前限位内未找到满足停距、对中及横滚的终点。")
    if fine_motion:
        # Prefer the nearest IK branch for residual image errors. Avoid a large wrist
        # excursion between equivalent endpoints while the lens is next to the Tag.
        solutions = solutions[:1]
        travel = np.abs(solutions[0]-joints) + math.radians(1.5)
        if max(travel) > math.radians(16.5):
            raise ValueError("附近未找到小幅关节修正，已保持姿态。")
        limits = [(max(lo,q-d),min(hi,q+d)) for (lo,hi),q,d in zip(limits,joints,travel)]
    goal = MoveGroup.Goal()
    request = goal.request
    request.group_name = "arm"
    request.start_state.is_diff = True
    request.num_planning_attempts = 4
    request.allowed_planning_time = 5.
    request.max_velocity_scaling_factor = min(1., math.radians(speed) / .14)
    request.max_acceleration_scaling_factor = min(.5, request.max_velocity_scaling_factor)
    for i, (lo, hi) in enumerate(limits):
        request.path_constraints.joint_constraints.append(JointConstraint(
            joint_name=f"joint{i+1}", position=(lo+hi)/2, tolerance_above=(hi-lo)/2,
            tolerance_below=(hi-lo)/2, weight=1.))
    # Constrain the lens to the measured front side of the Tag for the whole path.
    n = snapshot.normal
    quat = np.array([-n[1], n[0], 0., 1+n[2]])
    quat = quat / np.linalg.norm(quat) if np.linalg.norm(quat) > 1e-8 else np.array([1., 0., 0., 0.])
    x,y,z = map(float, snapshot.target + n * 1.035)
    pose = Pose(position=Point(x=x,y=y,z=z), orientation=Quaternion(**dict(zip("xyzw", map(float, quat)))))
    region = BoundingVolume(primitives=[SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[3.,3.,2.])],
                            primitive_poses=[pose])
    request.path_constraints.position_constraints.append(PositionConstraint(
        header=Header(frame_id="base_link"), link_name="gripper_tcp", constraint_region=region,
        target_point_offset=Vector3(**dict(zip("xyz", map(float,model.offset)))), weight=1.))
    for solution in solutions:
        request.goal_constraints.append(Constraints(joint_constraints=[
            JointConstraint(joint_name=f"joint{i+1}", position=float(v),
                            tolerance_above=min(.0008, max(0., limits[i][1]-v)),
                            tolerance_below=min(.0008, max(0., v-limits[i][0])), weight=1.)
            for i,v in enumerate(solution)]))
    goal.planning_options.planning_scene_diff.is_diff = True
    goal.planning_options.planning_scene_diff.robot_state.is_diff = True
    return goal
