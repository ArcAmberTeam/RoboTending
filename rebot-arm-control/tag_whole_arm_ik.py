"""Whole-arm standoff and optical-axis tracking from the verified wrist mapping."""

from dataclasses import replace
import math

import numpy as np

from point_follow import WholeArmPointFollower
from visual_servo import SERVO_JOINTS, ServoStep


class TagWholeArmIK(WholeArmPointFollower):
    approach_enabled = True
    KEEP_NEAR_DISTANCE = True
    MIN_DISTANCE_M = 0.15
    MIN_TAG_PX = 32.0
    MAX_AIM_STEP_RAD = math.radians(0.35)
    SERVO_MODE = "center_ik"

    def __init__(self, config):
        super().__init__()
        self.mapping = config
        self.valid_frames = 0
        self.reference_view = None

    def reset(self, observation, joint_limits=None):
        super().reset(observation, joint_limits)
        raw, _ = self._positions(observation)
        self.ik.camera_extrinsic[:] = np.eye(4)
        transforms, grasp = self.ik.camera(np.radians(raw))
        axes = grasp[:3, :3].T @ self.ik.jacobian(transforms, grasp[:3, 3])[3:]
        # To turn the camera toward a tag on the right requires +Y angular
        # motion; to turn it down requires -X. Infer the fixed mount from the
        # two motor directions that the user has verified in the image.
        x_hint = -self.mapping.vertical_sign * axes[:, SERVO_JOINTS.index(self.mapping.vertical_joint)]
        y_hint = self.mapping.horizontal_sign * axes[:, SERVO_JOINTS.index(self.mapping.horizontal_joint)]
        x_hint[2] = y_hint[2] = 0.0
        handedness = np.cross(x_hint, y_hint)[2]
        if abs(handedness) < 0.5:
            raise ValueError("腕关节轴与镜头方向对应不明确，请换一个起始臂形")
        forward = np.array((0.0, 0.0, math.copysign(1.0, handedness)))
        right = x_hint + np.cross(y_hint, forward)
        right /= np.linalg.norm(right)
        down = np.cross(forward, right)
        self.ik.camera_extrinsic[:3, :3] = np.column_stack((right, down, forward))
        self.valid_frames = 0
        self.reference_view = None

    def discard_range_samples(self):
        self.valid_frames = 0
        self.measurement_key = None

    def compute_step(self, config, measurement, observation, joint_directions, image_observation):
        def hold(phase, message, step=None):
            if step is not None:
                return replace(step, phase=phase, message=message, deltas={}, motion_vector_mm=None)
            return ServoStep(phase, {}, None, 0.0, 0.0, message)

        if measurement.corners is None or measurement.size_px < self.MIN_TAG_PX:
            self.discard_range_samples()
            return hold("unreliable", "标签过小或四角不完整，整臂保持")
        self.set_measurement_pose(image_observation)
        # Reuse the six-joint position + look-at objective and path checks.
        config = replace(config, translation_step_mm=2.0)
        try:
            step = super().compute_step(config, measurement, observation, joint_directions)
        except ValueError as exc:
            self.discard_range_samples()
            return hold("waiting_range", f"整臂未生成可执行动作：{exc}")
        if step.phase == "too_close":
            return step
        if self.tag_base is None:
            self.discard_range_samples()
            return step
        self.valid_frames += 1
        if self.valid_frames < 3:
            return hold("holding", "正在确认连续三帧的 Tag 位姿", step)
        if not self._visual_progress(image_observation):
            return hold("approach_blocked", "图像变化与整臂运动预测不符，已停止", step)
        if step.phase == "unreliable":
            return hold("waiting_range", "当前臂形与视野内没有可继续的整臂小步，保持等待", step)
        return step

    def _visual_progress(self, image_observation):
        raw, _ = self._positions(image_observation)
        _, camera = self.ik.camera(np.radians(raw))
        tag = self.tag_base[:3, 3]
        rotation, position = camera[:3, :3], camera[:3, 3]
        actual = rotation.T @ (tag - position)
        if self.reference_view is None:
            self.reference_view = camera, actual
            return True
        reference_camera, reference_tag = self.reference_view
        old_rotation, old_position = reference_camera[:3, :3], reference_camera[:3, 3]
        turn = math.acos(float(np.clip((np.trace(old_rotation.T @ rotation) - 1) / 2, -1., 1.)))
        if np.linalg.norm(position - old_position) < 0.010 and turn < math.radians(2):
            return True
        predicted = rotation.T @ (old_rotation @ reference_tag + old_position - position) - reference_tag
        # Compare predicted and observed changes in the physical camera frame.
        # Require evidence before continuing beyond the initial small motion.
        magnitude = np.linalg.norm(predicted)
        if magnitude < 0.003 or float((actual - reference_tag) @ predicted) < 0.20 * magnitude**2:
            return False
        self.reference_view = camera, actual
        return True
