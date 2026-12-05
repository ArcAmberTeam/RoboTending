"""Center a decoded Tag by correcting one image axis at a time."""

import math

from visual_servo import CENTER_CONTROL_HZ, MIN_RELIABLE_TAG_PX, SERVO_JOINTS, ServoStep
from whole_arm_servo import WholeArmServo


class TagCenterIK(WholeArmServo):
    approach_enabled = False
    IMAGE_STEP_GAIN = 0.18
    MAX_IMAGE_STEP_PX = 4.0

    def __init__(self, axes: str):
        super().__init__()
        self.axes = axes
        self.previous_axis: str | None = None

    def compute_step(self, config, measurement, observation, joint_directions, image_observation):
        half_width, half_height = measurement.image_width / 2, measurement.image_height / 2
        error_x = (measurement.center_x - half_width) / half_width
        error_y = (measurement.center_y - half_height) / half_height

        def step(phase, message, deltas=None):
            return ServoStep(phase, deltas or {}, None, error_x, error_y, message)

        if (
            measurement.corners is None or measurement.size_px < MIN_RELIABLE_TAG_PX
            or max(abs(error_x), abs(error_y)) >= 1
        ):
            return step("unreliable", "标签太小或几何数据不完整，已保持")

        axes = (
            ("horizontal", "水平", error_x, half_width, config.horizontal_joint, config.horizontal_sign),
            ("vertical", "垂直", error_y, half_height, config.vertical_joint, config.vertical_sign),
        )
        selected = [row for row in axes if self.axes in {"both", row[0]}]
        active = [row for row in selected if abs(row[2]) > config.center_tolerance]
        if not active:
            return step("holding", "所选轴已对中，继续监测位置变化")

        raw, _ = self._positions(observation)
        sampled, _ = self._positions(image_observation)
        lower, upper = self.ik.bounds(raw, config.max_travel_deg)
        # Alternate when both axes need correction. If one is at a limit or
        # still waiting for a fresh frame, the other axis can make progress.
        active.sort(key=lambda row: (row[0] == self.previous_axis, -abs(row[2])))
        pending_frame = False
        for axis, label, error, half_extent, joint, sign in active:
            index = SERVO_JOINTS.index(joint)
            direction = float(joint_directions.get(joint, 1.0))
            if not math.isfinite(direction) or direction == 0:
                raise ValueError(f"{joint} 的动作方向映射无效")

            bearing = math.degrees(math.atan2(error * half_extent, config.focal_length_px))
            corrected = bearing - sign * (raw[index] - sampled[index])
            tolerance = math.degrees(math.atan2(config.center_tolerance * half_extent, config.focal_length_px))
            # Motion since this frame may already have corrected this axis.
            # Reverse only on the evidence of a new image, not an extrapolation.
            if corrected * bearing <= 0 or abs(corrected) <= tolerance:
                pending_frame = True
                continue

            correction = sign * corrected * self.IMAGE_STEP_GAIN
            image_cap = math.degrees(math.atan2(self.MAX_IMAGE_STEP_PX, config.focal_length_px))
            motor_cap = min(config.step_deg, config.speed_deg_s / CENTER_CONTROL_HZ, image_cap)
            motor_cap *= min(1.0, abs(direction))
            low = max(math.degrees(lower[index]) - raw[index], -motor_cap)
            high = min(math.degrees(upper[index]) - raw[index], motor_cap)
            if low > high:
                continue
            delta = min(high, max(low, correction))
            if abs(delta) <= 1e-8 or delta * correction <= 0:
                continue
            self.previous_axis = axis
            if axis == "horizontal":
                image_direction = "right" if corrected > 0 else "left"
            else:
                image_direction = "down" if corrected > 0 else "up"
            return ServoStep(
                "align", {joint: float(delta / direction)}, None, error_x, error_y,
                f"正在单轴调整{label}偏差", image_direction, abs(delta),
            )

        if pending_frame:
            return step("holding", "等待新图像确认单轴调整结果")
        return step("waiting_range", "所选关节在当前行程内无法继续对中，保持并等待")
