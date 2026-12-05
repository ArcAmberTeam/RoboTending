"""Conservative 2D AprilTag visual-servo calculations.

This is image-based centering and apparent-size approach, not 6-DoF docking.
The module performs no I/O; the hardware controller owns all interlocks.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, fields
from robotending_core.vision.tag_families import TAG_FAMILY_MAX_IDS


SERVO_JOINTS = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_yaw",
    "wrist_roll",
)
MIN_RELIABLE_TAG_PX = 12.0
CENTER_CONTROL_HZ = 30.0
CENTER_WRIST_JOINTS = {"wrist_yaw", "wrist_flex"}
CENTER_AXIS_MODES = {"both", "horizontal", "vertical"}
MIN_APPROACH_TARGET_MM = 180.0
MAX_APPROACH_SPEED_DEG_S = 5.0


def _finite(name: str, value: object) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} 必须是数值") from exc
    if not math.isfinite(number):
        raise ValueError(f"{name} 必须是有限数值")
    return number


@dataclass(frozen=True)
class ServoConfig:
    servo_mode: str = "joint"
    tag_size_mm: float = 50.0
    target_distance_mm: float = 250.0
    focal_length_px: float = 520.0
    center_tolerance: float = 0.06
    distance_tolerance_mm: float = 20.0
    step_deg: float = 0.5
    speed_deg_s: float = 8.0
    max_travel_deg: float = 20.0
    max_duration_s: float = 60.0
    translation_step_mm: float = 8.0
    damping: float = 0.08
    horizontal_joint: str = "wrist_yaw"
    vertical_joint: str = "wrist_flex"
    approach_joint: str = "elbow_flex"
    horizontal_sign: float = 1.0
    vertical_sign: float = 1.0
    approach_sign: float = 1.0

    @classmethod
    def from_dict(cls, values: dict[str, object]) -> "ServoConfig":
        if not isinstance(values, dict):
            raise ValueError("视觉伺服参数必须是字典")
        definitions = tuple(fields(cls))
        known = {item.name for item in definitions}
        unknown = set(values) - known
        if unknown:
            raise ValueError(f"未知视觉伺服参数：{sorted(unknown)}")
        string_names = {"servo_mode", "horizontal_joint", "vertical_joint", "approach_joint"}
        kwargs = {}
        for item in definitions:
            raw = values.get(item.name, item.default)
            kwargs[item.name] = str(raw) if item.name in string_names else _finite(item.name, raw)
        config = cls(**kwargs)
        config.validate()
        return config

    def validate(self) -> None:
        if self.servo_mode not in {"joint", "whole_arm", "center_ik"}:
            raise ValueError("未知的跟随模式")
        ranges = (
            ("tag_size_mm", "Tag 实际边长", self.tag_size_mm, 10.0, 300.0),
            ("target_distance_mm", "目标距离", self.target_distance_mm, 80.0, 800.0),
            ("focal_length_px", "焦距", self.focal_length_px, 200.0, 2000.0),
            ("center_tolerance", "对中容差", self.center_tolerance, 0.02, 0.30),
            ("distance_tolerance_mm", "距离容差", self.distance_tolerance_mm, 5.0, 100.0),
            ("step_deg", "单步角度", self.step_deg, 0.05 if self.servo_mode == "center_ik" else 0.1, 1.5),
            ("speed_deg_s", "关节速度", self.speed_deg_s, 2.0, 20.0),
            ("max_travel_deg", "行程限制", self.max_travel_deg, 5.0, 90.0),
            ("max_duration_s", "运行时限", self.max_duration_s, 10.0, 600.0),
            ("translation_step_mm", "整臂平移步长", self.translation_step_mm, 1.0, 25.0),
            ("damping", "雅可比阻尼", self.damping, 0.01, 0.50),
        )
        for _key, title, raw, minimum, maximum in ranges:
            value = _finite(title, raw)
            if not minimum <= value <= maximum:
                raise ValueError(f"{title}必须在 {minimum:g}–{maximum:g} 之间")
        if self.distance_tolerance_mm >= self.target_distance_mm * 0.5:
            raise ValueError("距离容差必须小于目标距离的一半")
        joints = (self.horizontal_joint, self.vertical_joint, self.approach_joint)
        if any(joint not in SERVO_JOINTS for joint in joints):
            raise ValueError("跟随关节必须是六个臂关节之一")
        if len(set(joints)) != 3:
            raise ValueError("水平、垂直和接近关节必须互不相同")
        for title, value in (
            ("水平方向", self.horizontal_sign),
            ("垂直方向", self.vertical_sign),
            ("接近方向", self.approach_sign),
        ):
            if _finite(title, value) not in (-1.0, 1.0):
                raise ValueError(f"{title}只能为 +1 或 -1")


@dataclass(frozen=True)
class TagMeasurement:
    tag_id: int
    center_x: float
    center_y: float
    size_px: float
    image_width: int
    image_height: int
    timestamp: float
    corners: tuple[tuple[float, float], ...] | None = None
    family: str = "36h11"

    @classmethod
    def from_dict(cls, values: dict[str, object]) -> "TagMeasurement":
        if not isinstance(values, dict):
            raise ValueError("视觉目标数据无效")
        family = str(values.get("family", "36h11"))
        if family not in TAG_FAMILY_MAX_IDS:
            raise ValueError("不支持的 AprilTag 编码家族")
        if values.get("decoded", True) is not True:
            raise ValueError("未解码的疑似目标不能作为有效 Tag 测量")
        try:
            tag_id = int(values["id"])
            center = values["center"]
            center_x = _finite("目标中心 X", center[0])
            center_y = _finite("目标中心 Y", center[1])
            size_px = _finite("Tag 像素尺寸", values["size_px"])
            image_width = int(values["image_width"])
            image_height = int(values["image_height"])
            timestamp = _finite("视觉时间戳", values["timestamp"])
            raw_corners = values.get("corners")
            corners = None
            if raw_corners is not None:
                if len(raw_corners) != 4:
                    raise ValueError("AprilTag 必须有四个角点")
                corners = tuple(
                    (
                        _finite(f"角点 {index} X", point[0]),
                        _finite(f"角点 {index} Y", point[1]),
                    )
                    for index, point in enumerate(raw_corners, 1)
                )
        except (KeyError, IndexError, TypeError, ValueError) as exc:
            raise ValueError(f"视觉目标数据不完整：{exc}") from exc
        if not 0 <= tag_id <= TAG_FAMILY_MAX_IDS[family]:
            raise ValueError(f"AprilTag {family} ID 超出范围")
        if image_width < 32 or image_height < 32:
            raise ValueError("图像尺寸无效")
        if not 4.0 <= size_px <= max(image_width, image_height) * 2.0:
            raise ValueError("Tag 像素尺寸无效")
        if timestamp < 0.0:
            raise ValueError("视觉时间戳无效")
        if not (
            -image_width <= center_x <= image_width * 2.0
            and -image_height <= center_y <= image_height * 2.0
        ):
            raise ValueError("目标中心坐标无效")
        if corners is not None and any(
            not (-image_width <= x <= image_width * 2.0)
            or not (-image_height <= y <= image_height * 2.0)
            for x, y in corners
        ):
            raise ValueError("Tag 角点坐标无效")
        return cls(
            tag_id=tag_id,
            center_x=center_x,
            center_y=center_y,
            size_px=size_px,
            image_width=image_width,
            image_height=image_height,
            timestamp=timestamp,
            corners=corners,
            family=family,
        )

    def estimated_distance_mm(self, config: ServoConfig) -> float:
        return config.focal_length_px * config.tag_size_mm / self.size_px


@dataclass(frozen=True)
class ServoStep:
    phase: str
    deltas: dict[str, float]
    distance_mm: float | None
    error_x: float
    error_y: float
    message: str
    motion_direction: str | None = None
    motion_amount: float | None = None  # Wrist rotation in degrees, or axial advance in mm.
    motion_vector_mm: tuple[float, float, float] | None = None  # Camera right, down, forward.


def _limited(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def compute_servo_step(config: ServoConfig, measurement: TagMeasurement) -> ServoStep:
    """Return small joint deltas; no retreat is generated when too close."""
    config.validate()
    error_x = (measurement.center_x - measurement.image_width / 2.0) / (
        measurement.image_width / 2.0
    )
    error_y = (measurement.center_y - measurement.image_height / 2.0) / (
        measurement.image_height / 2.0
    )
    distance = measurement.estimated_distance_mm(config)
    common = {
        "distance_mm": distance,
        "error_x": error_x,
        "error_y": error_y,
    }
    if measurement.size_px < MIN_RELIABLE_TAG_PX:
        return ServoStep(
            "unreliable",
            {},
            **common,
            message=f"Tag 仅 {measurement.size_px:.1f} px，测距不可靠；请手动靠近后再启动",
        )

    centered = (
        abs(error_x) <= config.center_tolerance
        and abs(error_y) <= config.center_tolerance
    )
    distance_error = distance - config.target_distance_mm
    if centered and abs(distance_error) <= config.distance_tolerance_mm:
        return ServoStep(
            "complete",
            {},
            **common,
            message=f"已对中并到达目标距离：约 {distance:.0f} mm",
        )
    if distance_error < -config.distance_tolerance_mm:
        return ServoStep(
            "too_close",
            {},
            **common,
            message=f"目标距离约 {distance:.0f} mm，已小于设定值；不会自动后退",
        )

    deltas: dict[str, float] = {}
    if not centered:
        if abs(error_x) > config.center_tolerance:
            deltas[config.horizontal_joint] = config.horizontal_sign * _limited(
                2.0 * error_x, config.step_deg
            )
        if abs(error_y) > config.center_tolerance:
            deltas[config.vertical_joint] = config.vertical_sign * _limited(
                2.0 * error_y, config.step_deg
            )
        return ServoStep(
            "align",
            deltas,
            **common,
            message=f"对中：水平误差 {error_x:+.2f}，垂直误差 {error_y:+.2f}",
        )

    deltas[config.approach_joint] = config.approach_sign * _limited(
        2.0 * distance_error / config.target_distance_mm, config.step_deg
    )
    return ServoStep(
        "approach",
        deltas,
        **common,
        message=f"受控接近：估算距离 {distance:.0f} mm，目标 {config.target_distance_mm:.0f} mm",
    )
