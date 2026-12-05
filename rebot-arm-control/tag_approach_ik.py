"""Short, bounded approach steps after image-axis centering."""

from collections import deque
import math

import numpy as np

from camera_calibration import estimate_tag_pose
from tag_center_ik import TagCenterIK
from visual_servo import CENTER_CONTROL_HZ, MAX_APPROACH_SPEED_DEG_S, SERVO_JOINTS, ServoStep


class TagApproachIK(TagCenterIK):
    approach_enabled = True
    MIN_TAG_PX = 32.0
    MIN_DISTANCE_MM = 150.0
    STEP_MM = 2.0
    UNVERIFIED_TRAVEL_MM = 10.0
    PROGRESS_MM = 3.0
    REVERSE_TREND_MM = 10.0

    def __init__(self):
        super().__init__("both")
        self.range_samples: deque[float] = deque(maxlen=3)
        self.range_anchor_mm: float | None = None
        self.pose_anchor: np.ndarray | None = None
        self.verify_frames = 0

    def compute_step(self, config, measurement, observation, joint_directions, image_observation):
        centered = super().compute_step(
            config, measurement, observation, joint_directions, image_observation,
        )
        if centered.phase == "unreliable":
            self.range_samples.clear()
            return centered

        stable_center = (
            centered.phase == "holding"
            and max(abs(centered.error_x), abs(centered.error_y)) <= config.center_tolerance
        )

        def step(phase, message, distance_mm=None, deltas=None):
            return ServoStep(
                phase, deltas or {}, distance_mm, centered.error_x, centered.error_y, message,
            )

        # Check near-range interlocks even while doing the wrist corrections.
        if measurement.size_px < self.MIN_TAG_PX:
            self.range_samples.clear()
            if stable_center:
                return step("holding", "标签在画面里太小，等待可可靠测距的图像")
            return centered
        try:
            _, tag_position = estimate_tag_pose(config, measurement)
        except ValueError as exc:
            self.range_samples.clear()
            return step("holding", f"距离估算未通过，已保持：{exc}")
        distance_mm = float(np.linalg.norm(tag_position) * 1000)
        if distance_mm < self.MIN_DISTANCE_MM:
            return step("too_close", "Tag 低于最小估算距离，已停止", distance_mm)
        if not stable_center:
            self.range_samples.clear()
            return ServoStep(
                centered.phase, centered.deltas, distance_mm, centered.error_x,
                centered.error_y, centered.message, centered.motion_direction, centered.motion_amount,
            )
        if distance_mm <= config.target_distance_mm + config.distance_tolerance_mm:
            self.range_samples.clear()
            return step("holding", "已在目标距离容差内或更近，保持等待", distance_mm)

        raw, _ = self._positions(observation)
        sampled, _ = self._positions(image_observation)
        if np.max(np.abs(raw - sampled)) > 0.18:
            return step("holding", "等待与当前姿态匹配的新图像", distance_mm)
        self.range_samples.append(distance_mm)
        if len(self.range_samples) < self.range_samples.maxlen:
            return step("holding", "正在确认连续三帧的距离", distance_mm)
        distance_mm = float(np.median(self.range_samples))
        if distance_mm <= config.target_distance_mm + config.distance_tolerance_mm:
            return step("holding", "已在目标距离容差内或更近，保持等待", distance_mm)

        q = np.radians(raw)
        transforms, tool = self.ik.camera(q)
        current_position = tool[:3, 3]
        _, sampled_tool = self.ik.camera(np.radians(sampled))
        sample_position = sampled_tool[:3, 3]
        if self.pose_anchor is None:
            self._reset_range_check(distance_mm, sample_position)
        verified_travel = np.linalg.norm(sample_position - self.pose_anchor) * 1000
        if distance_mm > self.range_anchor_mm + self.REVERSE_TREND_MM and verified_travel >= 1.0:
            return step("approach_blocked", "实测距离增大，已停止接近，请核对镜头朝向", distance_mm)
        if self.range_anchor_mm - distance_mm >= self.PROGRESS_MM and verified_travel >= 1.5:
            self._reset_range_check(distance_mm, sample_position)

        travel_mm = np.linalg.norm(current_position - self.pose_anchor) * 1000
        remaining = self.UNVERIFIED_TRAVEL_MM - travel_mm
        if remaining < 0.35:
            self.verify_frames += 1
            if self.verify_frames >= 3:
                return step("approach_blocked", "小步后未确认距离缩短，已停止接近", distance_mm)
            return step("holding", "保持姿态，复核接近后的距离", distance_mm)

        desired_mm = min(self.STEP_MM, remaining, distance_mm - config.target_distance_mm)
        plan = self._forward_step(config, q, raw, transforms, tool, joint_directions, desired_mm)
        if plan is None:
            return step("waiting_range", "当前臂形无法继续沿夹爪前方接近", distance_mm)
        deltas, advance_mm = plan
        return ServoStep(
            "approach", deltas, distance_mm, centered.error_x, centered.error_y,
            "Tag 已对中，逆向 IK 正在小步接近", "forward", advance_mm,
        )

    def _reset_range_check(self, distance_mm, point):
        self.range_anchor_mm = distance_mm
        self.pose_anchor = np.array(point, copy=True)
        self.verify_frames = 0

    def discard_range_samples(self):
        self.range_samples.clear()
        self.verify_frames = 0

    def _forward_step(self, config, q, raw, transforms, tool, joint_directions, desired_mm):
        forward = tool[:3, 2]
        origin = tool[:3, 3]
        jacobian = self.ik.jacobian(transforms, origin)
        weighted = np.vstack((jacobian[:3], 0.25 * jacobian[3:]))
        lower, upper = self.ik.bounds(raw, config.max_travel_deg)
        scales = np.array([float(joint_directions.get(joint, 1.0)) for joint in SERVO_JOINTS])
        if not np.all(np.isfinite(scales)) or np.any(scales == 0):
            raise ValueError("关节动作方向映射无效")
        step_cap = min(config.step_deg, config.speed_deg_s / CENTER_CONTROL_HZ,
                       MAX_APPROACH_SPEED_DEG_S / CENTER_CONTROL_HZ)
        cap = math.radians(step_cap) * np.minimum(1.0, np.abs(scales))
        low, high = np.maximum(lower - q, -cap), np.minimum(upper - q, cap)
        if np.any(low > high):
            return None
        delta = self.ik.bounded_dls(
            weighted, np.r_[forward * desired_mm / 1000, np.zeros(3)], config.damping, low, high,
        )
        for scale in (1.0, 0.5, 0.25):
            candidate = delta * scale
            if np.any(candidate < low - 1e-10) or np.any(candidate > high + 1e-10):
                continue
            _, next_tool = self.ik.camera(q + candidate)
            travel = (next_tool[:3, 3] - origin) * 1000
            advance = float(travel @ forward)
            sideways = np.linalg.norm(travel - advance * forward)
            rotation = tool[:3, :3].T @ next_tool[:3, :3]
            turn = math.degrees(math.acos(float(np.clip((np.trace(rotation) - 1) / 2, -1, 1))))
            if (
                advance >= 0.04 and np.linalg.norm(travel) <= desired_mm + 1e-6
                and sideways <= min(0.6, advance * 0.6) and turn <= 0.2
            ):
                return dict(zip(SERVO_JOINTS, np.degrees(candidate) / scales)), advance
        return None
