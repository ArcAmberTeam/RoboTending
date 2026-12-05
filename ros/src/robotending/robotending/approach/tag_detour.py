"""Plan a bounded change of viewpoint before resuming the AprilTag servo."""

from dataclasses import dataclass
from itertools import product
import math

import numpy as np
from geometry_msgs.msg import Point, Pose, Quaternion
from moveit_msgs.msg import BoundingVolume, Constraints, JointConstraint, OrientationConstraint, PositionConstraint, RobotState
from moveit_msgs.srv import GetMotionPlan
from robotending_core.arm.robot_model import axis_transform, origin_transform, vector
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Header
from robotending_core.approach.whole_arm_approach import COMBINED_BEARING_LIMIT, feature_jacobian, solve_bounded


MAX_ATTEMPTS = 2
START_TOLERANCE = 0.0012
MAX_PATH_SWING = math.radians(24.0)
FOLDED_AXES = slice(2, 5)


@dataclass(frozen=True)
class DetourStep:
    start: np.ndarray
    goal: np.ndarray
    error: np.ndarray
    distance: float


class TagCameraKinematics:
    def __init__(self, description, names, offset, basis):
        joints = {joint.find("child").get("link"): joint for joint in description.findall("joint")}
        chain = []
        # The physical MoveIt model adds gripper_tcp at end_link with an identity transform.
        link = "gripper_tcp" if "gripper_tcp" in joints else "end_link"
        while link != "base_link":
            joint = joints[link]
            name = joint.get("name")
            axis = joint.find("axis")
            index = names.index(name) if name in names else None
            if index is None and joint.get("type") != "fixed":
                raise ValueError(f"Unmodeled joint in camera chain: {name}")
            chain.append((origin_transform(joint.find("origin")),
                          vector(axis.get("xyz")) if axis is not None else None, index))
            link = joint.find("parent").get("link")
        self.chain = tuple(reversed(chain))
        self.offset, self.basis = offset, basis
        self.axis_count = len(names)

    def camera(self, joints):
        transform = np.eye(4)
        axes, origins = np.empty((self.axis_count, 3)), np.empty((self.axis_count, 3))
        for origin, axis, index in self.chain:
            transform = transform @ origin
            if index is not None:
                axes[index] = transform[:3, :3] @ axis
                origins[index] = transform[:3, 3]
                transform = transform @ axis_transform(axis, joints[index], False)
        return (transform[:3, 3] + transform[:3, :3] @ self.offset,
                transform[:3, :3] @ self.basis, axes, origins)

    def observe(self, joints, target):
        position, basis, axes, origins = self.camera(joints)
        optical = basis.T @ (target - position)
        if optical[2] < 0.04:
            return None
        return optical, feature_jacobian(optical, -basis.T @ np.cross(axes, target - origins).T)

    def recovery_paths(self, current, lower, upper, optical, error, focal, floor, roll=None):
        """Try small line-of-sight improvements that need fewer joints to leave a folded pose."""
        paths = tuple(self.approach_goals(current, lower, upper, optical, error, focal, floor))
        if np.any(current < lower) or np.any(current > upper):
            return ()
        camera, basis, _, _ = self.camera(current)
        target = camera + basis @ optical
        distance = np.linalg.norm(optical)
        bearing = optical[:2] / optical[2]
        offset = np.linalg.norm(error)
        alternatives = []
        for axis in range(len(current)):
            for sign in (-1, 1):
                goal = current.copy()
                goal[axis] = np.clip(current[axis] + sign * math.radians(3), lower[axis], upper[axis])
                if abs(goal[axis] - current[axis]) < math.radians(0.45):
                    continue
                points = np.linspace(current, goal, 5)[1:]
                for point in points:
                    position, rotation, _, _ = self.camera(point)
                    view = rotation.T @ (target - position)
                    length = np.linalg.norm(view)
                    if view[2] < 0.04 or not floor < length <= distance + 0.004:
                        break
                    pixels = np.linalg.norm(error + focal * (view[:2] / view[2] - bearing))
                    if pixels > max(15.0, offset + 2.0):
                        break
                else:
                    aim_gain = offset - pixels
                    advance = distance - length
                    if aim_gain >= 3 or (advance >= 0.0018 and aim_gain >= -1):
                        alternatives.append((aim_gain + focal * advance / distance, points))
        alternatives.sort(key=lambda item: item[0], reverse=True)
        candidates = tuple(points for _, points in alternatives) + paths
        if roll is not None:
            world_edge = basis @ [math.cos(roll), math.sin(roll), 0.]
            def roll_ok(path):
                for joint in path:
                    _, rotation, _, _ = self.camera(joint)
                    x, y, _ = rotation.T @ world_edge
                    tilt = abs(math.atan2(y, x))
                    if min(tilt, math.pi - tilt) > max(math.radians(4), abs(roll) + math.radians(1)):
                        return False
                return True
            candidates = tuple(path for path in candidates if roll_ok(path))
        if offset > focal * COMBINED_BEARING_LIMIT:
            return candidates

        def inward_efficiency(path):
            position, rotation, _, _ = self.camera(path[-1])
            view = rotation.T @ (target - position)
            advance = distance - np.linalg.norm(view)
            final_error = np.linalg.norm(error + focal * (view[:2] / view[2] - bearing))
            if advance < 0.0018 or final_error > max(9.0, offset):
                return 0.0
            # Number of control steps is proportional to the largest joint swing.
            swing = np.max(np.abs(path[-1] - current))
            return advance / swing

        return tuple(sorted(candidates, key=inward_efficiency, reverse=True))

    def approach_goals(self, current, lower, upper, optical, error, focal, floor):
        if np.any(current < lower) or np.any(current > upper):
            return
        position, basis, _, _ = self.camera(current)
        target = position + basis @ optical
        range_now = float(np.linalg.norm(optical))
        bearing = optical[:2] / optical[2]
        image_error = float(np.linalg.norm(error))
        max_bearing = max(15.0, image_error + 5.0)
        # Near stop distance, allow deliberate inward motion only if the full
        # modeled segment retains room for visual/model residuals.
        profiles = ((0.018, 0.35), (0.009, 0.35), (0.004, 0.35), (0.0, 0.35), (0.0, 0.65), (0.0, 0.85))
        for advance, bearing_fraction in profiles:
            if range_now - advance < floor + 0.0015:
                continue
            if advance == 0.0 and image_error < 12.0:
                continue
            desired = np.r_[bearing * (bearing_fraction if image_error > 12.0 else 0.0), range_now - advance]
            joints = current.copy()
            for _ in range(12):
                observation = self.observe(joints, target)
                if observation is None:
                    break
                view, matrix = observation
                features = np.r_[view[:2] / view[2], np.linalg.norm(view)]
                residual = (desired - features) * [1., 1., 5.]
                delta = solve_bounded(matrix * [[1.], [1.], [5.]], residual,
                                      np.maximum(lower - joints, -0.05), np.minimum(upper - joints, 0.05))
                joints = np.clip(joints + delta, lower, upper)
                if np.max(np.abs(delta)) < 0.0008:
                    break
            swing = np.max(np.abs(joints - current))
            if swing < math.radians(0.45):
                continue
            points = np.linspace(current, joints, max(3, math.ceil(swing / math.radians(0.8)) + 1))
            views = [self.observe(point, target) for point in points]
            if any(view is None for view in views):
                continue
            optical_path = np.asarray([view[0] for view in views])
            distances = np.linalg.norm(optical_path, axis=1)
            pixels = np.linalg.norm(error + focal * (optical_path[:, :2] / optical_path[:, 2:3] - bearing), axis=1)
            if np.min(distances) <= floor or np.max(distances) > range_now + 0.007 or np.max(pixels) > max_bearing:
                continue
            # A near-alignment candidate must actually improve alignment. Keep
            # testing smaller corrections when a full correction exceeds travel.
            if (advance > 0 and range_now - distances[-1] >= 0.0018) or image_error - pixels[-1] >= 3.0:
                yield points[1:]


def rotate(q, vector):
    axis, scalar = q[:3], q[3]
    cross = np.cross(axis, vector)
    return vector + 2.0 * (scalar * cross + np.cross(axis, cross))


def rotate_orientation(q, axis, angle):
    delta = axis * math.sin(angle / 2)
    scalar = math.cos(angle / 2)
    xyz = scalar * q[:3] + q[3] * delta + np.cross(delta, q[:3])
    result = np.r_[xyz, scalar * q[3] - np.dot(delta, q[:3])]
    return result / np.linalg.norm(result)


def pointed_orientation(q, forward, toward):
    axis = np.cross(forward, toward)
    length = np.linalg.norm(axis)
    if length < 1e-9:
        return q if np.dot(forward, toward) > 0 else None
    return rotate_orientation(q, axis / length, math.atan2(length, float(np.dot(forward, toward))))


def candidate_viewpoints(tcp, q, camera_offset, optical_basis, optical, attempt):
    camera = tcp + rotate(q, camera_offset)
    axes = np.column_stack([rotate(q, axis) for axis in optical_basis.T])
    distance = float(np.linalg.norm(optical))
    ray = axes @ optical / distance
    tag = camera + distance * ray
    inward = 1.0 if attempt == 1 else 1.5
    for lateral_axis in axes.T[:2]:
        tangent = lateral_axis - ray * np.dot(ray, lateral_axis)
        length = np.linalg.norm(tangent)
        if length < 1e-6:
            continue
        tangent /= length
        for sign in (-1, 1):
            angle = sign * min(math.radians(8.0 * inward), math.atan2(0.026 * inward, distance))
            look = math.cos(angle) * ray + math.sin(angle) * tangent
            view = tag - (distance + 0.012) * look
            goal_q = pointed_orientation(q, axes[:, 2], look)
            if goal_q is not None:
                yield view - rotate(goal_q, camera_offset), goal_q
    centered = pointed_orientation(q, axes[:, 2], ray)
    if centered is not None:
        for retreat in (0.004, 0.012):
            yield camera - retreat * ray - rotate(centered, camera_offset), centered


def plan_request(joints, joint_names, base, tcp, lower, upper, viewpoints, joint_goals=()):
    request = GetMotionPlan.Request()
    plan = request.motion_plan_request
    plan.group_name = "arm"
    plan.start_state = RobotState(joint_state=joints, is_diff=True)
    plan.num_planning_attempts = 1
    plan.allowed_planning_time = 1.75
    plan.max_velocity_scaling_factor = 0.1
    plan.max_acceleration_scaling_factor = 0.1
    plan.path_constraints.joint_constraints = [
        JointConstraint(joint_name=name, position=float((lo + hi) / 2), tolerance_below=float((hi - lo) / 2),
                        tolerance_above=float((hi - lo) / 2), weight=1.0)
        for name, lo, hi in zip(joint_names, lower, upper)
    ]
    header = Header(frame_id=base)
    for endpoint in joint_goals:
        if not np.all((lower <= endpoint) & (endpoint <= upper)):
            continue
        plan.goal_constraints.append(Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=float(value), tolerance_above=min(.001, float(hi-value)),
                            tolerance_below=min(.001, float(value-lo)), weight=1.)
            for name, value, lo, hi in zip(joint_names, endpoint, lower, upper)
        ]))
    for position, rotation in viewpoints:
        x, y, z = map(float, position)
        qx, qy, qz, qw = map(float, rotation)
        area = BoundingVolume(
            primitives=[SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.009])],
            primitive_poses=[Pose(position=Point(x=x, y=y, z=z), orientation=Quaternion(w=1.0))],
        )
        plan.goal_constraints.append(Constraints(
            position_constraints=[PositionConstraint(header=header, link_name=tcp, constraint_region=area, weight=1.0)],
            orientation_constraints=[OrientationConstraint(
                header=header, link_name=tcp, orientation=Quaternion(x=qx, y=qy, z=qz, w=qw),
                absolute_x_axis_tolerance=0.075, absolute_y_axis_tolerance=0.075, absolute_z_axis_tolerance=0.075,
                parameterization=OrientationConstraint.ROTATION_VECTOR, weight=1.0,
            )],
        ))
    return request


def checked_plan_path(trajectory, names, start, lower, upper):
    joints = trajectory.joint_trajectory
    if trajectory.multi_dof_joint_trajectory.points or len(joints.joint_names) != len(names):
        return None
    if set(joints.joint_names) != set(names) or not 2 <= len(joints.points) <= 1000:
        return None
    if any(len(point.positions) != len(names) for point in joints.points):
        return None
    order = [joints.joint_names.index(name) for name in names]
    path = np.asarray([point.positions for point in joints.points])[:, order]
    if not np.all(np.isfinite(path)) or np.any(path < lower - 1e-9) or np.any(path > upper + 1e-9):
        return None
    if (np.max(np.abs(path[0] - start)) > START_TOLERANCE
            or np.max(np.abs(path[-1] - start)) < math.radians(1.2)
            or np.max(np.abs(np.diff(path, axis=0)), axis=1).sum() > MAX_PATH_SWING):
        return None
    return path[1:]


def waypoint_samples(start, goal, model_lower, model_upper):
    """Check folded-arm edges even if the three involved joints settle out of sync."""
    midpoint = (start + goal) / 2
    margin = math.radians(0.08)
    lower = np.maximum(np.minimum(start, goal - margin), model_lower)
    upper = np.minimum(np.maximum(start, goal + margin), model_upper)
    yield start
    # Preserve the collision sampling resolution at higher joint speeds.
    segments = max(2, 2 * math.ceil(np.max(np.abs(goal - start)) / math.radians(0.8)))
    for index in range(1, segments):
        yield start + (goal - start) * (index / segments)
    yield goal
    for corner in product(*zip(lower[FOLDED_AXES], upper[FOLDED_AXES])):
        sample = midpoint.copy()
        sample[FOLDED_AXES] = corner
        yield sample
