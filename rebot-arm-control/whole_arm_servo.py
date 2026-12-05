"""Bounded six-joint AprilTag attraction using the official B601-DM URDF.

Only a bounded differential step toward the current standoff/aiming target is
required before motion; iterative IK is a fallback when that step is rejected.
Distance, progress and four-corner visibility are previewed. This is not
Tag-plane docking, collision
avoidance, gripper control, or CNC control. Camera intrinsics/extrinsics remain
approximate until measured by a hand-eye calibration.
"""

from __future__ import annotations

import math

import cv2
import numpy as np

from camera_calibration import (
    CameraCalibration,
    camera_distortion,
    camera_matrix,
    estimate_tag_pose,
    tag_object_points,
)
from robot_model import MOTOR_TO_URDF, RobotModel, observation_to_urdf
from visual_servo import (
    MIN_RELIABLE_TAG_PX,
    SERVO_JOINTS,
    ServoConfig,
    ServoStep,
    TagMeasurement,
)
from whole_arm_ik import WholeArmIKSolver


def estimate_tag_position(
    config: ServoConfig, measurement: TagMeasurement
) -> np.ndarray:
    """Return the Tag centre (x right, y down, z forward) in metres."""
    return estimate_tag_pose(config, measurement)[1]


class WholeArmServo:
    """Whole-arm target IK plus bounded increments in raw motor coordinates."""

    MAX_AIM_STEP_RAD = math.radians(1.5)
    MAX_PREVIEW_REGRESSION_M = 0.0005
    # Start correcting visibility before a corner rides the detector boundary.
    IMAGE_MARGIN_PX = 20.0

    def __init__(
        self,
        model: RobotModel | None = None,
        calibration: CameraCalibration | None = None,
    ) -> None:
        self.model = model or RobotModel()
        self.calibration = calibration
        self.camera_extrinsic = (
            np.eye(4, dtype=np.float64) if calibration is None else calibration.extrinsic.copy()
        )
        self.model_limits: dict[str, tuple[float, float]] = {}
        motor_names = {urdf: motor for motor, urdf in MOTOR_TO_URDF.items()}
        for element in self.model.root.findall("joint"):
            motor = motor_names.get(element.get("name", ""))
            limit = element.find("limit")
            if motor is None or limit is None:
                continue
            lower, upper = sorted((
                math.degrees(float(limit.get("lower", "nan"))),
                math.degrees(float(limit.get("upper", "nan"))),
            ))
            if not math.isfinite(lower) or not math.isfinite(upper):
                raise ValueError(f"{motor} 的 URDF 限位无效")
            self.model_limits[motor] = (lower, upper)
        self.reference_raw_degrees: dict[str, float] = {}
        self.joint_limits = dict(self.model_limits)
        self.ik = WholeArmIKSolver(self.model, self.camera_extrinsic)

    def _positions(
        self, observation: dict[str, float]
    ) -> tuple[np.ndarray, dict[str, float]]:
        raw = np.array(
            [float(observation[f"{joint}.pos"]) for joint in SERVO_JOINTS],
            dtype=np.float64,
        )
        if not np.all(np.isfinite(raw)):
            raise ValueError("六关节位置反馈包含非有限数值，无法计算整臂运动")
        positions = observation_to_urdf(observation)
        if any(MOTOR_TO_URDF[joint] not in positions for joint in SERVO_JOINTS):
            raise ValueError("六关节位置反馈不完整，无法计算整臂运动")
        return raw, positions

    def reset(
        self,
        observation: dict[str, float],
        joint_limits: dict[str, tuple[float, float]] | None = None,
    ) -> None:
        """Capture travel origin and intersect URDF with actual driver limits."""
        raw, _positions = self._positions(observation)
        self.reference_raw_degrees = {
            joint: float(value) for joint, value in zip(SERVO_JOINTS, raw)
        }
        self.joint_limits = {}
        for joint in SERVO_JOINTS:
            model_lower, model_upper = self.model_limits[joint]
            values = (joint_limits or {}).get(joint)
            hardware_lower, hardware_upper = (
                (model_lower, model_upper) if values is None
                else sorted((float(values[0]), float(values[1])))
            )
            if not math.isfinite(hardware_lower) or not math.isfinite(hardware_upper):
                raise ValueError(f"{joint} 的机械限位无效")
            lower, upper = max(model_lower, hardware_lower), min(model_upper, hardware_upper)
            if lower > upper:
                raise ValueError(f"{joint} 的 URDF 与驱动限位没有交集")
            self.joint_limits[joint] = (lower, upper)
        self.ik.reset(raw, self.reference_raw_degrees, self.joint_limits)

    def camera_transform(self, transforms: dict[str, np.ndarray]) -> np.ndarray:
        aligned_gripper = self.model.tool_frames(transforms)["grasp"]
        return aligned_gripper @ self.camera_extrinsic

    def geometric_jacobian(
        self,
        transforms: dict[str, np.ndarray],
        target_point: np.ndarray,
    ) -> np.ndarray:
        return self.ik.jacobian(transforms, target_point)

    def position_jacobian(
        self,
        transforms: dict[str, np.ndarray],
        target_point: np.ndarray,
    ) -> np.ndarray:
        return self.geometric_jacobian(transforms, target_point)[:3]

    @staticmethod
    def _axis_angle_degrees(first: np.ndarray, second: np.ndarray) -> float:
        cosine = float(np.clip(np.dot(first, second), -1.0, 1.0))
        return math.degrees(math.acos(cosine))

    def _preview_corners(
        self,
        config: ServoConfig,
        measurement: TagMeasurement,
        tag_base: np.ndarray,
        candidate_camera: np.ndarray,
    ) -> np.ndarray:
        tag_camera = np.linalg.inv(candidate_camera) @ tag_base
        if tag_camera[2, 3] <= 0.0:
            raise ValueError("本步会使 Tag 转到相机后方，已保持当前姿态")
        projected, _ = cv2.projectPoints(
            tag_object_points(config), tag_camera[:3, :3], tag_camera[:3, 3],
            camera_matrix(config, measurement, self.calibration),
            camera_distortion(self.calibration),
        )
        corners = projected.reshape(4, 2)
        if not np.all(np.isfinite(corners)):
            raise ValueError("本步的 Tag 视野预检产生无效数据，已保持当前姿态")
        margin = self.IMAGE_MARGIN_PX
        if np.any(corners < margin) or np.any(
            corners[:, 0] > measurement.image_width - margin
        ) or np.any(corners[:, 1] > measurement.image_height - margin):
            raise ValueError("本步会使 Tag 接近或离开视野边界，已保持；请停止后重新调整臂形")
        return tag_camera[:3, 3]

    def compute_step(
        self,
        config: ServoConfig,
        measurement: TagMeasurement,
        observation: dict[str, float],
        joint_directions: dict[str, float],
    ) -> ServoStep:
        config.validate()
        if config.servo_mode != "whole_arm":
            raise ValueError("整臂求解器只接受 whole_arm 模式")
        error_x = (measurement.center_x - measurement.image_width / 2.0) / (
            measurement.image_width / 2.0
        )
        error_y = (measurement.center_y - measurement.image_height / 2.0) / (
            measurement.image_height / 2.0
        )
        common = {
            "distance_mm": measurement.estimated_distance_mm(config),
            "error_x": error_x,
            "error_y": error_y,
        }
        if measurement.size_px < MIN_RELIABLE_TAG_PX:
            return ServoStep(
                "unreliable", {}, **common,
                message=f"Tag 仅 {measurement.size_px:.1f} px，测距不可靠；请手动靠近后再启动",
            )
        if measurement.corners is None:
            return ServoStep(
                "unreliable", {}, **common,
                message="整臂吸引缺少 Tag 四角数据，已保持当前姿态",
            )

        tag_rotation, tag_position = estimate_tag_pose(
            config, measurement, self.calibration
        )
        distance = float(np.linalg.norm(tag_position) * 1000.0)
        common["distance_mm"] = distance
        distance_error = distance - config.target_distance_mm
        centered = (
            abs(error_x) <= config.center_tolerance
            and abs(error_y) <= config.center_tolerance
        )
        if centered and abs(distance_error) <= config.distance_tolerance_mm:
            return ServoStep(
                "complete", {}, **common,
                message=f"整臂已到达目标附近：空间距离约 {distance:.0f} mm；尚未完成姿态对接",
            )
        if distance_error < -config.distance_tolerance_mm:
            return ServoStep(
                "too_close", {}, **common,
                message=f"空间距离约 {distance:.0f} mm，已小于设定值；不会自动后退",
            )

        raw_degrees, _urdf_positions = self._positions(observation)
        if not self.reference_raw_degrees:
            self.reset(observation)
        _transforms, camera = self.ik.camera(np.radians(raw_degrees))
        direction_camera = tag_position / np.linalg.norm(tag_position)
        direction_base = camera[:3, :3] @ direction_camera
        tag_base = np.eye(4, dtype=np.float64)
        tag_base[:3, :3] = camera[:3, :3] @ tag_rotation
        tag_base[:3, 3] = camera[:3, 3] + camera[:3, :3] @ tag_position
        # Blend optical-axis translation (arm centering) with the camera–Tag
        # ray (bounded wrist-assisted aiming) to avoid exhausting arm travel.
        standoff_direction = camera[:3, 2] + 3.0 * direction_base
        standoff_direction /= np.linalg.norm(standoff_direction)
        goal_position = tag_base[:3, 3] - standoff_direction * (config.target_distance_mm / 1000.0)
        old_goal_error = float(np.linalg.norm(goal_position - camera[:3, 3]))

        raw_radians = np.radians(raw_degrees)
        step_metres = config.translation_step_mm / 1000.0
        failures: list[str] = []

        def checked_delta(target_q: np.ndarray) -> np.ndarray:
            """Scale a legal IK target, then reject regression or visibility loss."""
            raw_delta = target_q - raw_radians
            _transforms, target_camera = self.ik.camera(target_q)
            translation = float(np.linalg.norm(target_camera[:3, 3] - camera[:3, 3]))
            fraction = 1.0 if translation <= step_metres else step_metres / translation
            aim_angle = self._axis_angle_degrees(camera[:3, 2], target_camera[:3, 2])
            if aim_angle > math.degrees(self.MAX_AIM_STEP_RAD):
                fraction = min(fraction, math.degrees(self.MAX_AIM_STEP_RAD) / aim_angle)
            raw_delta *= fraction
            raw_deltas = np.degrees(raw_delta)
            if not np.all(np.isfinite(raw_deltas)):
                raise ValueError("整臂轨迹求解产生无效数值")
            largest_step = float(np.max(np.abs(raw_deltas)))
            if largest_step > config.step_deg:
                raw_deltas *= config.step_deg / largest_step
                raw_delta = np.radians(raw_deltas)
            if float(np.max(np.abs(raw_deltas))) < max(0.005, config.step_deg * 0.01):
                raise ValueError("限位内没有有效整臂轨迹增量")
            _transforms, candidate_camera = self.ik.camera(raw_radians + raw_delta)
            new_goal_error = float(np.linalg.norm(goal_position - candidate_camera[:3, 3]))
            minimum_progress = min(
                step_metres * 0.01, old_goal_error * 0.01, 0.00005
            )
            position_progress = new_goal_error <= old_goal_error - minimum_progress
            old_aim_error = self._axis_angle_degrees(camera[:3, 2], direction_base)
            candidate_direction = tag_base[:3, 3] - candidate_camera[:3, 3]
            candidate_direction /= np.linalg.norm(candidate_direction)
            new_aim_error = self._axis_angle_degrees(
                candidate_camera[:3, 2], candidate_direction
            )
            aiming_progress = (
                old_goal_error <= max(0.001, step_metres)
                and new_goal_error <= old_goal_error + self.MAX_PREVIEW_REGRESSION_M
                and old_aim_error > 1e-6
                and new_aim_error <= old_aim_error - min(0.005, old_aim_error * 0.01)
            )
            if not position_progress and not aiming_progress:
                raise ValueError("本步没有实际接近或有效对中，已拒绝原地消耗关节行程")
            self._preview_corners(config, measurement, tag_base, candidate_camera)
            return raw_deltas

        def moving_step(raw_deltas: np.ndarray, mode_text: str) -> ServoStep:
            deltas: dict[str, float] = {}
            for joint, raw_delta_value in zip(SERVO_JOINTS, raw_deltas):
                direction = float(joint_directions.get(joint, 1.0))
                if not math.isfinite(direction) or direction == 0.0:
                    raise ValueError(f"{joint} 的动作方向映射无效，已拒绝运动")
                action_delta = float(raw_delta_value / direction)
                if abs(action_delta) >= 1e-5:
                    deltas[joint] = action_delta
            largest_step = float(np.max(np.abs(raw_deltas)))
            return ServoStep(
                "whole_arm", deltas, **common,
                message=(
                    f"{mode_text}：空间距离 {distance:.0f} mm，"
                    f"本步最大关节变化 {largest_step:.2f}°；"
                    "已预检限位、接近趋势和 Tag 视野，不包含姿态对接与碰撞检测"
                ),
            )

        # Shoulder/elbow translation moves along the current optical axis.
        # The wrist compensates arm-induced rotation to hold that axis fixed;
        # it does not have to chase the Tag instead of the shoulder and elbow.
        try:
            optical_axis = camera[:3, 2].copy()
            residual = self.ik.task_error(camera, goal_position, optical_axis)
            position_motion = float(np.linalg.norm(residual[:3])) / self.ik.POSITION_WEIGHT
            if position_motion > step_metres:
                residual[:3] *= step_metres / position_motion
            jacobian = self.ik.task_jacobian(
                camera, optical_axis,
                self.ik.jacobian(_transforms, camera[:3, 3]),
            )
            lower, upper = self.ik.bounds(raw_degrees, config.max_travel_deg)
            primary = np.zeros(6, dtype=np.float64)
            primary[:3] = self.ik.bounded_dls(
                jacobian[:3, :3], -residual[:3], config.damping,
                (lower - raw_radians)[:3], (upper - raw_radians)[:3],
            )
            secondary_residual = -residual - jacobian @ primary
            position_hold_weight = 1.0
            secondary_jacobian = np.vstack((
                jacobian[:3] * position_hold_weight, jacobian[3:],
            ))
            secondary_motion = np.concatenate((
                secondary_residual[:3] * position_hold_weight,
                secondary_residual[3:],
            ))
            secondary_weights = np.array((1.0, 1.0, 1.0, 2.0, 3.0, 12.0))
            scaled_correction = self.ik.bounded_dls(
                secondary_jacobian / secondary_weights,
                secondary_motion, config.damping,
                (lower - raw_radians - primary) * secondary_weights,
                (upper - raw_radians - primary) * secondary_weights,
            )
            combined = primary + scaled_correction / secondary_weights
            try:
                raw_deltas = checked_delta(raw_radians + combined)
            except ValueError as exc:
                failures.append(f"腕部姿态保持：{exc}")
                raw_deltas = checked_delta(raw_radians + primary)
            else:
                return moving_step(raw_deltas, "肩肘平移与腕部姿态保持")
        except ValueError as exc:
            failures.append(f"肩肘平移：{exc}")
        else:
            return moving_step(raw_deltas, "肩肘整臂平移")

        # A distant goal need not be exactly reachable from a folded zero pose.
        # First plan only a small nearby pose; the next camera frame replans it.
        offset = goal_position - camera[:3, 3]
        offset_norm = float(np.linalg.norm(offset))
        local_position = camera[:3, 3] + offset * min(1.0, step_metres / offset_norm)
        aim_angle = math.radians(self._axis_angle_degrees(camera[:3, 2], direction_base))
        local_axis = camera[:3, 2] + (direction_base - camera[:3, 2]) * min(
            1.0, self.MAX_AIM_STEP_RAD / max(aim_angle, 1e-12)
        )
        local_axis /= np.linalg.norm(local_axis)
        # Position attraction is the primary behaviour: do not consume the
        # travel budget by forcing a wrist-aiming solution during every small
        # approach step. Every candidate still passes all geometric prechecks.
        position_only = self.ik.solve(
            raw_degrees, local_position, direction_base,
            config.damping, config.max_travel_deg,
            position_tolerance_mm=0.05, position_only=True,
        )
        if position_only.position_error_mm <= 0.5:
            try:
                raw_deltas = checked_delta(position_only.q)
            except ValueError as exc:
                failures.append(f"位置吸引：{exc}")
            else:
                return moving_step(raw_deltas, "整臂位置吸引")
        else:
            failures.append(f"位置吸引残差 {position_only.position_error_mm:.2f} mm")

        # If position-only motion cannot preserve visibility or make progress,
        # try a small local target that also turns the camera toward the Tag.
        best_local = None
        for fraction in (1.0, 0.5, 0.25, 0.125):
            trial_position = camera[:3, 3] + fraction * (local_position - camera[:3, 3])
            trial_axis = camera[:3, 2] + fraction * (local_axis - camera[:3, 2])
            trial_axis /= np.linalg.norm(trial_axis)
            position_tol = min(
                0.4, max(0.02, config.translation_step_mm * fraction * 0.2)
            )
            aim_tol = min(
                0.4,
                max(0.02, math.degrees(self.MAX_AIM_STEP_RAD * fraction) * 0.2),
            )
            local = self.ik.solve(
                raw_degrees, trial_position, trial_axis,
                config.damping, config.max_travel_deg,
                position_tolerance_mm=position_tol, aim_tolerance_deg=aim_tol,
            )
            if best_local is None or local.cost < best_local.cost:
                best_local = local
            if local.position_error_mm > 0.5 or local.aim_error_deg > 0.5:
                continue
            try:
                raw_deltas = checked_delta(local.q)
            except ValueError as exc:
                failures.append(f"渐进轨迹：{exc}")
                break
            return moving_step(raw_deltas, "整臂渐进接近")

        # If a nearby Cartesian pose stalls, a fully verified endpoint can still
        # provide a legal joint trajectory. It is never required to be far away.
        solution = self.ik.solve(
            raw_degrees, goal_position, direction_base,
            config.damping, config.max_travel_deg,
        )
        goal_position_tolerance = min(
            5.0, max(2.0, config.distance_tolerance_mm * 0.25)
        )
        calibrated_matrix = camera_matrix(config, measurement, self.calibration)
        centre_angle = math.degrees(math.atan2(
            config.center_tolerance * min(measurement.image_width, measurement.image_height) / 2.0,
            float((calibrated_matrix[0, 0] + calibrated_matrix[1, 1]) / 2.0),
        ))
        if solution.position_error_mm <= goal_position_tolerance and solution.aim_error_deg <= centre_angle + 0.5:
            try:
                raw_deltas = checked_delta(solution.q)
            except ValueError as exc:
                failures.append(f"终点轨迹：{exc}")
            else:
                return moving_step(raw_deltas, "整臂终点轨迹")
        else:
            failures.append(
                f"完整终点残差 {solution.position_error_mm:.1f} mm / "
                f"{solution.aim_error_deg:.1f}°"
            )
        if best_local is not None:
            failures.append(
                f"邻近目标残差 {best_local.position_error_mm:.2f} mm / "
                f"{best_local.aim_error_deg:.2f}°"
            )
        return ServoStep(
            "unreliable", {}, **common,
            message=(
                "当前没有同时满足限位、距离缩短和 Tag 视野要求的整臂小步，"
                "已保持未发送运动。" + "；".join(failures)
                + "。请手动展开臂形或调整目标后重试"
            ),
        )
