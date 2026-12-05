"""Dependency-free bounded numerical IK for the official B601-DM model.

Only NumPy and the console's URDF FK are required. Multiple deterministic seeds
are used to avoid a single folded-arm local minimum. The caller, not this module,
limits the physical action to a small increment from the measured pose.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from robot_model import GRASP_ALIGNMENT, MOTOR_TO_URDF, RobotModel
from visual_servo import SERVO_JOINTS


@dataclass(frozen=True)
class IKSolution:
    q: np.ndarray
    position_error_mm: float
    aim_error_deg: float
    cost: float
    iterations: int


class WholeArmIKSolver:
    """Five-task IK: three position coordinates and two aiming coordinates.

    Wrist roll and Tag-plane orientation are deliberately unconstrained. Bounds
    always combine actual driver limits with travel from this run's origin.
    """

    POSITION_WEIGHT = 20.0
    MAX_INTERNAL_STEP_RAD = math.radians(12.0)
    MAX_ITERATIONS = 100

    def __init__(
        self, model: RobotModel, camera_extrinsic: np.ndarray | None = None
    ) -> None:
        self.model = model
        self.camera_extrinsic = (
            np.eye(4, dtype=np.float64)
            if camera_extrinsic is None else np.asarray(camera_extrinsic, dtype=np.float64).copy()
        )
        if self.camera_extrinsic.shape != (4, 4) or not np.all(np.isfinite(self.camera_extrinsic)):
            raise ValueError("相机外参必须是有限的 4×4 矩阵")
        self.reference_raw_degrees = np.zeros(6, dtype=np.float64)
        self.joint_limits: dict[str, tuple[float, float]] = {}

    def reset(
        self,
        raw_degrees: np.ndarray,
        reference_raw_degrees: dict[str, float],
        joint_limits: dict[str, tuple[float, float]],
    ) -> None:
        self.reference_raw_degrees = np.asarray(raw_degrees, dtype=np.float64).copy()
        for joint in SERVO_JOINTS:
            self.reference_raw_degrees[SERVO_JOINTS.index(joint)] = reference_raw_degrees[joint]
        self.joint_limits = dict(joint_limits)

    def camera(self, raw_radians: np.ndarray) -> tuple[dict[str, np.ndarray], np.ndarray]:
        positions = {
            MOTOR_TO_URDF[joint]: float(value)
            for joint, value in zip(SERVO_JOINTS, raw_radians)
        }
        transforms = self.model.forward_kinematics(positions)
        aligned_gripper = self.model.tool_frames(transforms)["grasp"]
        return transforms, aligned_gripper @ self.camera_extrinsic

    def jacobian(
        self, transforms: dict[str, np.ndarray], target_point: np.ndarray
    ) -> np.ndarray:
        jacobian = np.zeros((6, 6), dtype=np.float64)
        for index, motor in enumerate(SERVO_JOINTS):
            joint = self.model.joints[MOTOR_TO_URDF[motor]]
            joint_origin = transforms[joint.parent] @ joint.origin
            axis = joint_origin[:3, :3] @ joint.axis
            axis /= np.linalg.norm(axis)
            jacobian[:3, index] = np.cross(axis, target_point - joint_origin[:3, 3])
            jacobian[3:, index] = axis
        return jacobian

    def bounds(self, raw_degrees: np.ndarray, max_travel_deg: float) -> tuple[np.ndarray, np.ndarray]:
        lower = np.empty(6, dtype=np.float64)
        upper = np.empty(6, dtype=np.float64)
        for index, joint in enumerate(SERVO_JOINTS):
            current = float(raw_degrees[index])
            hardware_lower, hardware_upper = self.joint_limits[joint]
            if not hardware_lower - 0.25 <= current <= hardware_upper + 0.25:
                raise ValueError(f"{joint} 当前位置超出机械限位，请检查零位校准")
            origin = self.reference_raw_degrees[index]
            lower[index] = max(hardware_lower, origin - max_travel_deg)
            upper[index] = min(hardware_upper, origin + max_travel_deg)
            if lower[index] > upper[index]:
                raise ValueError(f"{joint} 没有可用的安全运动范围")
        return np.radians(lower), np.radians(upper)

    @staticmethod
    def task_error(
        camera: np.ndarray, target_position: np.ndarray, target_axis: np.ndarray
    ) -> np.ndarray:
        position = (target_position - camera[:3, 3]) * WholeArmIKSolver.POSITION_WEIGHT
        aim = np.cross(camera[:3, 2], target_axis)
        return np.concatenate((position, aim))

    def task_jacobian(
        self, camera: np.ndarray, target_axis: np.ndarray, jacobian: np.ndarray
    ) -> np.ndarray:
        axis = camera[:3, 2]
        aim_derivative = (
            np.outer(axis, target_axis) - float(np.dot(axis, target_axis)) * np.eye(3)
        )
        return np.vstack((
            -jacobian[:3] * self.POSITION_WEIGHT,
            aim_derivative @ jacobian[3:],
        ))

    @staticmethod
    def errors(camera: np.ndarray, target_position: np.ndarray, target_axis: np.ndarray) -> tuple[float, float]:
        position = float(np.linalg.norm(target_position - camera[:3, 3]) * 1000.0)
        cosine = float(np.clip(np.dot(camera[:3, 2], target_axis), -1.0, 1.0))
        return position, math.degrees(math.acos(cosine))

    @staticmethod
    def bounded_dls(
        jacobian: np.ndarray,
        desired_motion: np.ndarray,
        damping: float,
        lower: np.ndarray,
        upper: np.ndarray,
    ) -> np.ndarray:
        """Solve again after freezing a limiting joint; never clip independently."""
        joint_count = jacobian.shape[1]
        free = np.ones(joint_count, dtype=bool)
        result = np.zeros(joint_count, dtype=np.float64)
        regularizer = np.eye(len(desired_motion), dtype=np.float64) * damping**2
        for _iteration in range(joint_count + 1):
            if not np.any(free):
                break
            free_jacobian = jacobian[:, free]
            residual = desired_motion - jacobian @ result
            candidate = result.copy()
            candidate[free] = free_jacobian.T @ np.linalg.solve(
                free_jacobian @ free_jacobian.T + regularizer, residual
            )
            violation = np.maximum(lower - candidate, candidate - upper)
            index = int(np.argmax(violation))
            if violation[index] <= 1e-10:
                return candidate
            result[index] = upper[index] if candidate[index] > upper[index] else lower[index]
            free[index] = False
        if np.any(result < lower - 1e-8) or np.any(result > upper + 1e-8):
            raise ValueError("关节限位约束求解失败")
        return result

    def _clik(
        self,
        seed: np.ndarray,
        target_position: np.ndarray,
        target_axis: np.ndarray,
        damping: float,
        lower: np.ndarray,
        upper: np.ndarray,
        position_tolerance_mm: float,
        aim_tolerance_deg: float,
        position_only: bool = False,
    ) -> IKSolution:
        q = np.clip(np.asarray(seed, dtype=np.float64), lower, upper)
        _transforms, camera = self.camera(q)
        error = self.task_error(camera, target_position, target_axis)
        if position_only:
            error = error[:3]
        cost = float(np.linalg.norm(error))

        def converged(position_mm: float, aim_deg: float) -> bool:
            return position_mm <= position_tolerance_mm and (
                position_only or aim_deg <= aim_tolerance_deg
            )

        iteration = 0
        for iteration in range(1, self.MAX_ITERATIONS + 1):
            position_mm, aim_deg = self.errors(camera, target_position, target_axis)
            if converged(position_mm, aim_deg):
                break
            transforms, camera = self.camera(q)
            jacobian = self.jacobian(transforms, camera[:3, 3])
            weighted = self.task_jacobian(camera, target_axis, jacobian)
            if position_only:
                weighted = weighted[:3]
            # task_error is residual(q), so its descent direction is -Jᵀr.
            delta = self.bounded_dls(weighted, -error, damping, lower - q, upper - q)
            largest = float(np.max(np.abs(delta)))
            if largest < 1e-11:
                break
            if largest > self.MAX_INTERNAL_STEP_RAD:
                delta *= self.MAX_INTERNAL_STEP_RAD / largest
            accepted = False
            alpha = 1.0
            for _line_search in range(10):
                candidate = np.clip(q + alpha * delta, lower, upper)
                _transforms, candidate_camera = self.camera(candidate)
                candidate_error = self.task_error(candidate_camera, target_position, target_axis)
                if position_only:
                    candidate_error = candidate_error[:3]
                candidate_cost = float(np.linalg.norm(candidate_error))
                if np.isfinite(candidate_cost) and candidate_cost < cost - 1e-12:
                    q, camera, error, cost = candidate, candidate_camera, candidate_error, candidate_cost
                    accepted = True
                    break
                alpha *= 0.5
            if not accepted:
                break
        position_mm, aim_deg = self.errors(camera, target_position, target_axis)
        return IKSolution(q, position_mm, aim_deg, cost, iteration)

    def solve(
        self,
        raw_degrees: np.ndarray,
        target_position: np.ndarray,
        target_axis: np.ndarray,
        damping: float,
        max_travel_deg: float,
        extra_seeds: tuple[np.ndarray, ...] = (),
        *,
        position_tolerance_mm: float = 0.1,
        aim_tolerance_deg: float = 0.05,
        position_only: bool = False,
    ) -> IKSolution:
        """Return the first acceptable nearby solution, or the best bounded one."""
        lower, upper = self.bounds(raw_degrees, max_travel_deg)
        current = np.radians(raw_degrees)
        seeds = [current, *(np.asarray(seed, dtype=np.float64) for seed in extra_seeds)]
        for shoulder_delta, elbow_delta in ((-20.0, -20.0), (0.0, -45.0), (-45.0, 0.0), (-30.0, -45.0)):
            seed = current.copy()
            seed[1] += math.radians(shoulder_delta)
            seed[2] += math.radians(elbow_delta)
            seeds.append(seed)
        best: IKSolution | None = None
        for seed in seeds:
            result = self._clik(
                seed, target_position, target_axis, damping, lower, upper,
                position_tolerance_mm, aim_tolerance_deg, position_only,
            )
            if not np.all(np.isfinite(result.q)) or not np.isfinite(result.cost):
                continue
            if best is None or (result.cost, float(np.linalg.norm(result.q - current))) < (
                best.cost, float(np.linalg.norm(best.q - current))
            ):
                best = result
            if result.position_error_mm <= position_tolerance_mm and (
                position_only or result.aim_error_deg <= aim_tolerance_deg
            ):
                break
        if best is None:
            raise ValueError("数值逆运动学未产生有效解")
        return best
