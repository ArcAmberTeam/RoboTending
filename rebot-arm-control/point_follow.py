"""Continuous, bounded camera standoff and look-at control.

The approach direction is captured in the base frame at start. Moving the Tag
then translates the camera goal in all three dimensions. Tag orientation is
used only for visibility prediction, never as an orientation command.
"""
from __future__ import annotations

import math
import cv2
import numpy as np

from camera_calibration import camera_distortion, camera_matrix, estimate_tag_pose, tag_object_points
from visual_servo import MIN_RELIABLE_TAG_PX, SERVO_JOINTS, ServoConfig, ServoStep, TagMeasurement
from whole_arm_servo import WholeArmServo


def skew(vector: np.ndarray) -> np.ndarray:
    x, y, z = vector
    return np.array(((0., -z, y), (z, 0., -x), (-y, x, 0.)))


class WholeArmPointFollower(WholeArmServo):
    """Five-task differential servo; no multi-seed endpoint IK in the loop."""

    MIN_DISTANCE_M = 0.05
    KEEP_NEAR_DISTANCE = False
    SERVO_MODE = "whole_arm"

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._clear_tracking()

    def _clear_tracking(self):
        self.approach_axis = None
        self.tag_base = None
        self.measurement_key = None
        self.measurement_observation = None
        self.holding = False
        self.aligning = False

    def reset(self, observation, joint_limits=None):
        super().reset(observation, joint_limits)
        self._clear_tracking()

    def set_measurement_pose(self, observation):
        """Receive the controller's interpolated pose at image-read time."""
        self.measurement_observation = dict(observation)

    def _visible(self, config, measurement, camera, minimum_margin):
        relative = np.linalg.inv(camera) @ self.tag_base
        points = tag_object_points(config)
        depths = (relative[:3, :3] @ points.T + relative[:3, 3:4])[2]
        if np.any(depths <= 0):
            raise ValueError("目标角点位于相机后方")
        projected, _ = cv2.projectPoints(
            points, relative[:3, :3], relative[:3, 3],
            camera_matrix(config, measurement, self.calibration), camera_distortion(self.calibration),
        )
        corners = projected.reshape(4, 2)
        margin = min(float(corners.min()), float((measurement.image_width - corners[:, 0]).min()),
                     float((measurement.image_height - corners[:, 1]).min()))
        if not np.all(np.isfinite(corners)) or margin < minimum_margin:
            raise ValueError("本步不能保持或改善目标四角视野")
        return margin

    def compute_step(self, config: ServoConfig, measurement: TagMeasurement,
                     observation: dict, joint_directions: dict) -> ServoStep:
        config.validate()
        if config.servo_mode != self.SERVO_MODE:
            raise ValueError("三维跟随模式不匹配")
        common = dict(distance_mm=None, error_x=0., error_y=0.)

        def stopped(phase, message):
            return ServoStep(phase, {}, **common, message=message)

        if measurement.corners is None or measurement.size_px < MIN_RELIABLE_TAG_PX:
            return stopped("unreliable", "目标四角缺失或像素尺寸过小，已保持")
        raw, _ = self._positions(observation)
        if not self.reference_raw_degrees:
            self.reset(observation)
        q = np.radians(raw)
        transforms, camera = self.ik.camera(q)
        lower, upper = self.ik.bounds(raw, config.max_travel_deg)
        key = (measurement.timestamp, measurement.family, measurement.tag_id)
        if self.measurement_key is not None and key[0] < self.measurement_key[0]:
            return stopped("unreliable", "目标图像时间倒退，已保持")
        if key != self.measurement_key:
            rotation, position = estimate_tag_pose(config, measurement, self.calibration)
            sampled = self.measurement_observation or observation
            sample_q, _ = self._positions(sampled)
            _, sample_camera = self.ik.camera(np.radians(sample_q))
            tag_camera = np.eye(4)
            tag_camera[:3, :3], tag_camera[:3, 3] = rotation, position
            self.tag_base = sample_camera @ tag_camera
            self.measurement_key = key
        self.measurement_observation = None
        offset = self.tag_base[:3, 3] - camera[:3, 3]
        distance = float(np.linalg.norm(offset))
        relative = camera[:3, :3].T @ offset
        common["distance_mm"] = distance * 1000.
        minimum = max(self.MIN_DISTANCE_M, config.target_distance_mm / 2000.)
        if relative[2] <= 0 or distance < minimum:
            return stopped("too_close", "目标过近或位于相机后方，已锁停；需重新确认后启动")
        matrix = camera_matrix(config, measurement, self.calibration)
        common["error_x"] = float(relative[0] / relative[2] * matrix[0, 0] / (measurement.image_width / 2))
        common["error_y"] = float(relative[1] / relative[2] * matrix[1, 1] / (measurement.image_height / 2))
        if self.approach_axis is None:
            self.approach_axis = offset / distance
        standoff = config.target_distance_mm / 1000.
        target = self.tag_base[:3, 3] - self.approach_axis * standoff
        direction = offset / distance
        aim_deg = self._axis_angle_degrees(camera[:3, 2], direction)
        aim_tolerance = math.degrees(math.atan(
            config.center_tolerance * min(measurement.image_width, measurement.image_height) / 2
            / max(matrix[0, 0], matrix[1, 1])
        ))
        tolerance = config.distance_tolerance_mm / 1000.
        inside_standoff = self.KEEP_NEAR_DISTANCE and distance <= standoff + tolerance
        if self.KEEP_NEAR_DISTANCE:
            # Keep working distance, even when an orientation correction alone is needed.
            minimum = max(minimum, min(distance, standoff - tolerance))
        if inside_standoff:
            target = camera[:3, 3]
        position_error = target - camera[:3, 3]
        hysteresis = 1.4 if self.holding else 1.
        if (np.linalg.norm(position_error) <= tolerance * hysteresis
                and (inside_standoff or abs(distance - standoff) <= tolerance * hysteresis)
                and aim_deg <= aim_tolerance * hysteresis):
            self.holding = True
            return stopped("holding", "已进入距离与朝向容差，保持跟踪；目标移出容差后继续跟随")
        self.holding = False
        if self.aligning:
            self.aligning = aim_deg > max(aim_tolerance, 4.)
        else:
            self.aligning = aim_deg > max(aim_tolerance * 2., 8.)
        position_weight = 2. if self.aligning else self.ik.POSITION_WEIGHT
        axis = camera[:3, 2]
        aim_error = np.cross(axis, direction)
        geometric = self.ik.jacobian(transforms, camera[:3, 3])
        # Differentiate both the camera axis AND the changing camera-to-Tag ray.
        aim_jacobian = ((np.outer(axis, direction) - np.dot(axis, direction) * np.eye(3)) @ geometric[3:]
                        - skew(axis) @ (np.eye(3) - np.outer(direction, direction)) @ geometric[:3] / distance)
        jacobian = np.vstack((-geometric[:3] * position_weight, aim_jacobian))
        translation_step = config.translation_step_mm / 1000.
        residual = np.r_[position_error * min(1., translation_step / max(np.linalg.norm(position_error), 1e-12)) * position_weight,
                         aim_error * min(1., self.MAX_AIM_STEP_RAD / max(np.linalg.norm(aim_error), 1e-12))]
        # Respect both action-coordinate and raw-motor caps, including non-unit mappings.
        directions = np.array([float(joint_directions.get(joint, 1.)) for joint in SERVO_JOINTS])
        if not np.all(np.isfinite(directions)) or np.any(directions == 0):
            raise ValueError("关节动作方向映射无效")
        cap = np.radians(min(config.step_deg, config.speed_deg_s / 30.)) * np.minimum(1., np.abs(directions))
        lower_step, upper_step = np.maximum(lower - q, -cap), np.minimum(upper - q, cap)
        if np.any(lower_step > upper_step):
            return stopped("unreliable", "当前姿态在本次行程范围外，已保持")
        delta = self.ik.bounded_dls(jacobian, -residual, config.damping,
                                    lower_step, upper_step)
        initial_margin = self._visible(config, measurement, camera, 0.)
        required_margin = (self.IMAGE_MARGIN_PX if initial_margin >= self.IMAGE_MARGIN_PX
                           else initial_margin + 1e-5)

        def cost(pose):
            ray = self.tag_base[:3, 3] - pose[:3, 3]
            ray /= np.linalg.norm(ray)
            return float(np.linalg.norm(np.r_[(target - pose[:3, 3]) * position_weight,
                                               np.cross(pose[:3, 2], ray)]))

        initial_cost = cost(camera)
        # Bounded work: six line-search trials, four joint-path checkpoints each.
        for scale in (1., .5, .25, .125, .0625, .03125):
            trial = delta * scale
            if (np.max(np.abs(np.degrees(trial))) < .001
                    or np.any(trial < lower_step - 1e-10) or np.any(trial > upper_step + 1e-10)):
                continue
            valid = True
            for fraction in (.25, .5, .75, 1.):
                _, preview = self.ik.camera(q + trial * fraction)
                angle = math.acos(float(np.clip((np.trace(preview[:3, :3] @ camera[:3, :3].T) - 1) / 2, -1., 1.)))
                if (np.linalg.norm(preview[:3, 3] - camera[:3, 3]) > translation_step + 1e-9
                        or angle > self.MAX_AIM_STEP_RAD + 1e-9
                        or np.linalg.norm(self.tag_base[:3, 3] - preview[:3, 3]) < minimum - 1e-9):
                    valid = False
                    break
                try:
                    self._visible(config, measurement, preview, required_margin)
                except ValueError:
                    valid = False
                    break
            if valid and cost(preview) < initial_cost - 1e-8:
                action_delta = np.degrees(trial) / directions
                label = "视野对中" if self.aligning else "三维定距跟随"
                planned_mm = camera[:3, :3].T @ (preview[:3, 3] - camera[:3, 3]) * 1000
                return ServoStep("align" if self.aligning else "whole_arm",
                                 {joint: float(value) for joint, value in zip(SERVO_JOINTS, action_delta) if abs(value) > 1e-7},
                                 **common, message=f"{label}：位置误差 {np.linalg.norm(position_error)*1000:.1f} mm，朝向误差 {aim_deg:.1f}°；不跟随标签倾角",
                                 motion_vector_mm=tuple(float(value) for value in planned_mm))
        return stopped("unreliable", "没有满足关节行程、视野和误差下降要求的小步；请调整臂形后重新启动")
