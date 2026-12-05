"""Camera intrinsics, eye-in-hand calibration and shared Tag pose geometry.

All calibration functions are hardware-independent. Raw samples contain only
joint observations and Tag corners captured by the existing console. The
calibrated transform maps the aligned gripper frame to the camera frame.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
from typing import Iterable

import cv2
import numpy as np

from robotending_core.station_paths import calibration_directory
from robotending_core.arm.robot_model import RobotModel, observation_to_urdf
from robotending_core.vision.visual_servo import ServoConfig, TagMeasurement


CALIBRATION_DIR = calibration_directory()
CALIBRATION_PATH = CALIBRATION_DIR / "camera_calibration.json"
SAMPLES_PATH = CALIBRATION_DIR / "handeye_samples.json"
REPORT_PATH = CALIBRATION_DIR / "handeye_report.json"
SCHEMA = "rebot-eye-in-hand-v1"
MIN_HANDEYE_SAMPLES = 8
MIN_COMBINED_SAMPLES = 12


def _finite_array(value: object, shape: tuple[int, ...], title: str) -> np.ndarray:
    array = np.asarray(value, dtype=np.float64)
    if array.shape != shape or not np.all(np.isfinite(array)):
        raise ValueError(f"{title}必须是有限的 {shape} 数组")
    return array.copy()


def validate_transform(value: object, title: str = "相机外参") -> np.ndarray:
    transform = _finite_array(value, (4, 4), title)
    if not np.allclose(transform[3], (0.0, 0.0, 0.0, 1.0), atol=1e-8):
        raise ValueError(f"{title}的齐次矩阵末行无效")
    rotation = transform[:3, :3]
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5) or not math.isclose(
        float(np.linalg.det(rotation)), 1.0, abs_tol=1e-5
    ):
        raise ValueError(f"{title}的旋转部分不是有效右手旋转")
    if np.linalg.norm(transform[:3, 3]) > 1.0:
        raise ValueError(f"{title}的平移超过 1 m，请检查单位和坐标系")
    return transform


def _rotation_angle(first: np.ndarray, second: np.ndarray) -> float:
    relative = first @ second.T
    cosine = float(np.clip((np.trace(relative) - 1.0) / 2.0, -1.0, 1.0))
    return math.degrees(math.acos(cosine))


def _mean_rotation(rotations: Iterable[np.ndarray]) -> np.ndarray:
    matrices = list(rotations)
    if not matrices:
        raise ValueError("没有可用于求均值的旋转")
    average = np.mean(matrices, axis=0)
    u, _singular, vt = np.linalg.svd(average)
    rotation = u @ vt
    if np.linalg.det(rotation) < 0.0:
        u[:, -1] *= -1.0
        rotation = u @ vt
    return rotation


@dataclass(frozen=True)
class CameraCalibration:
    matrix: np.ndarray
    distortion: np.ndarray
    extrinsic: np.ndarray = field(default_factory=lambda: np.eye(4))
    image_width: int = 640
    image_height: int = 480
    validated: bool = False
    metrics: dict = field(default_factory=dict)
    method: str = ""

    def __post_init__(self) -> None:
        matrix = _finite_array(self.matrix, (3, 3), "相机内参矩阵")
        distortion = np.asarray(self.distortion, dtype=np.float64).reshape(-1)
        if distortion.size not in (4, 5, 8, 12, 14) or not np.all(np.isfinite(distortion)):
            raise ValueError("相机畸变系数数量或数值无效")
        if matrix[0, 0] <= 0.0 or matrix[1, 1] <= 0.0:
            raise ValueError("相机焦距必须为正数")
        if self.image_width < 32 or self.image_height < 32:
            raise ValueError("标定图像尺寸无效")
        object.__setattr__(self, "matrix", matrix)
        object.__setattr__(self, "distortion", distortion.copy())
        object.__setattr__(self, "extrinsic", validate_transform(self.extrinsic))
        object.__setattr__(self, "metrics", dict(self.metrics))

    def matrix_for(self, image_width: int, image_height: int) -> np.ndarray:
        matrix = self.matrix.copy()
        matrix[0] *= image_width / self.image_width
        matrix[1] *= image_height / self.image_height
        return matrix

    def to_dict(self) -> dict:
        return {
            "schema": SCHEMA,
            "created_at": datetime.now(timezone.utc).isoformat(),
            "validated": self.validated,
            "image_width": self.image_width,
            "image_height": self.image_height,
            "camera_matrix": self.matrix.tolist(),
            "dist_coeffs": self.distortion.tolist(),
            "T_aligned_gripper_camera": self.extrinsic.tolist(),
            "handeye_method": self.method,
            "metrics": self.metrics,
        }


def load_camera_calibration(
    path: Path = CALIBRATION_PATH, *, require_validated: bool = False
) -> CameraCalibration | None:
    path = Path(path)
    if not path.exists():
        if require_validated:
            raise ValueError("缺少相机手眼标定文件，不能启动整臂跟随")
        return None
    raw = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(raw, dict) or raw.get("schema") != SCHEMA:
        raise ValueError("相机标定文件格式版本不匹配")
    if "T_aligned_gripper_camera" not in raw:
        raise ValueError("相机标定缺少手眼外参，不能使用默认单位矩阵替代")
    calibration = CameraCalibration(
        matrix=raw["camera_matrix"],
        distortion=raw["dist_coeffs"],
        extrinsic=raw["T_aligned_gripper_camera"],
        image_width=int(raw["image_width"]),
        image_height=int(raw["image_height"]),
        validated=raw.get("validated", False) is True,
        metrics=raw.get("metrics", {}),
        method=str(raw.get("handeye_method", "")),
    )
    if require_validated and not calibration.validated:
        raise ValueError("相机标定残差未通过验证，不能作为有效手眼标定")
    return calibration


def save_json_atomic(path: Path, payload: dict | list) -> None:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8"
    )
    os.replace(temporary, path)


def save_camera_calibration(
    calibration: CameraCalibration, path: Path = CALIBRATION_PATH
) -> None:
    if not calibration.validated:
        raise ValueError("残差未通过的标定不能覆盖正式相机配置")
    save_json_atomic(path, calibration.to_dict())


def load_handeye_samples(path: Path = SAMPLES_PATH) -> list[dict]:
    path = Path(path)
    if not path.exists():
        return []
    payload = json.loads(path.read_text(encoding="utf-8"))
    if payload.get("schema") != SCHEMA or not isinstance(payload.get("samples"), list):
        raise ValueError("手眼标定样本文件无效")
    return list(payload["samples"])


def save_handeye_samples(samples: list[dict], path: Path = SAMPLES_PATH) -> None:
    save_json_atomic(path, {"schema": SCHEMA, "samples": samples})


def make_raw_sample(
    observation: dict[str, float], measurement: TagMeasurement, tag_size_mm: float
) -> dict:
    required = {
        "shoulder_pan", "shoulder_lift", "elbow_flex",
        "wrist_flex", "wrist_yaw", "wrist_roll",
    }
    values = {}
    for joint in sorted(required):
        value = float(observation[f"{joint}.pos"])
        if not math.isfinite(value):
            raise ValueError(f"{joint} 关节反馈不是有限数值")
        values[f"{joint}.pos"] = value
    if measurement.corners is None or measurement.size_px < 20.0:
        raise ValueError("Tag 四角缺失或像素边长小于 20 px，不能采集")
    if not 10.0 <= float(tag_size_mm) <= 300.0:
        raise ValueError("Tag 实际边长必须在 10–300 mm 之间")
    return {
        "observation": values,
        "measurement": {
            "id": measurement.tag_id,
            "family": measurement.family,
            "center": [measurement.center_x, measurement.center_y],
            "corners": [list(point) for point in measurement.corners],
            "size_px": measurement.size_px,
            "image_width": measurement.image_width,
            "image_height": measurement.image_height,
            "timestamp": measurement.timestamp,
        },
        "tag_size_mm": float(tag_size_mm),
    }


def tag_object_points(config: ServoConfig) -> np.ndarray:
    half_size = config.tag_size_mm / 2000.0
    return np.array(
        ((-half_size, half_size, 0.0), (half_size, half_size, 0.0),
         (half_size, -half_size, 0.0), (-half_size, -half_size, 0.0)),
        dtype=np.float64,
    )


def camera_matrix(
    config: ServoConfig,
    measurement: TagMeasurement,
    calibration: CameraCalibration | None = None,
) -> np.ndarray:
    if calibration is not None:
        return calibration.matrix_for(measurement.image_width, measurement.image_height)
    return np.array(
        ((config.focal_length_px, 0.0, measurement.image_width / 2.0),
         (0.0, config.focal_length_px, measurement.image_height / 2.0),
         (0.0, 0.0, 1.0)),
        dtype=np.float64,
    )


def camera_distortion(calibration: CameraCalibration | None) -> np.ndarray:
    if calibration is not None:
        return calibration.distortion.reshape(-1, 1)
    return np.zeros((5, 1), dtype=np.float64)


def estimate_tag_pose(
    config: ServoConfig,
    measurement: TagMeasurement,
    calibration: CameraCalibration | None = None,
    *,
    max_reprojection_error_px: float = 2.0,
) -> tuple[np.ndarray, np.ndarray]:
    if measurement.corners is None:
        raise ValueError("整臂吸引需要实时 AprilTag 四角数据")
    image_points = np.asarray(measurement.corners, dtype=np.float64).reshape(4, 2)
    if (not np.all(np.isfinite(image_points))
            or not cv2.isContourConvex(image_points.astype(np.float32))
            or abs(cv2.contourArea(image_points.astype(np.float32))) < 4.):
        raise ValueError("AprilTag 四角退化或顺序无效，已拒绝运动")
    points = tag_object_points(config)
    matrix = camera_matrix(config, measurement, calibration)
    distortion = camera_distortion(calibration)
    # IPPE can report success with NaNs for nearly frontal squares on Jetson.
    # The planar iterative fallback must pass the same geometric checks.
    for method in (cv2.SOLVEPNP_IPPE_SQUARE, cv2.SOLVEPNP_ITERATIVE):
        try:
            valid, rvec, tvec = cv2.solvePnP(points, image_points, matrix, distortion, flags=method)
            if not valid or rvec is None or tvec is None:
                continue
            position = np.asarray(tvec, dtype=np.float64).reshape(3)
            if not np.all(np.isfinite(position)) or not np.all(np.isfinite(rvec)):
                continue
            rotation, _ = cv2.Rodrigues(rvec)
            if not np.all(np.isfinite(rotation)) or np.any((rotation @ points.T + position[:, None])[2] <= 0.):
                continue
            projected, _ = cv2.projectPoints(points, rvec, tvec, matrix, distortion)
            error = projected.reshape(4, 2) - image_points
            rmse = float(np.sqrt(np.mean(np.sum(error**2, axis=1))))
            if math.isfinite(rmse) and rmse <= max_reprojection_error_px:
                return rotation, position
        except cv2.error:
            continue
    raise ValueError("AprilTag 位姿求解未通过有限数值、正深度或重投影检查，已拒绝运动")


def _raw_sample_parts(samples: list[dict]) -> tuple[list[np.ndarray], list[np.ndarray], tuple[int, int], float]:
    if len(samples) < MIN_COMBINED_SAMPLES:
        raise ValueError(f"联合内参与手眼标定至少需要 {MIN_COMBINED_SAMPLES} 个不同臂形样本")
    object_points = []
    image_points = []
    sizes = set()
    tag_sizes = set()
    tag_identities = set()
    for raw in samples:
        measurement = TagMeasurement.from_dict(raw["measurement"])
        if measurement.corners is None:
            raise ValueError("样本缺少 Tag 四角")
        tag_size = float(raw["tag_size_mm"])
        config = ServoConfig(tag_size_mm=tag_size)
        object_points.append(tag_object_points(config))
        image_points.append(np.asarray(measurement.corners, dtype=np.float64).reshape(4, 2))
        sizes.add((measurement.image_width, measurement.image_height))
        tag_sizes.add(tag_size)
        tag_identities.add((measurement.family, measurement.tag_id))
    if len(sizes) != 1:
        raise ValueError("所有标定样本必须使用相同图像分辨率")
    if len(tag_sizes) != 1:
        raise ValueError("所有标定样本必须使用同一个实际边长的 Tag")
    if len(tag_identities) != 1:
        raise ValueError("所有标定样本必须使用同一编码家族、同一 ID 的固定 Tag")
    return object_points, image_points, sizes.pop(), tag_sizes.pop()


def calibrate_intrinsics_from_tags(
    samples: list[dict], initial_focal_px: float = 520.0
) -> CameraCalibration:
    object_points, image_points, (width, height), _tag_size = _raw_sample_parts(samples)
    guess = np.array(
        ((initial_focal_px, 0.0, width / 2.0),
         (0.0, initial_focal_px, height / 2.0), (0.0, 0.0, 1.0)),
        dtype=np.float64,
    )
    flags = (
        cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_ZERO_TANGENT_DIST
        | cv2.CALIB_FIX_K3 | cv2.CALIB_FIX_K4 | cv2.CALIB_FIX_K5
    )
    try:
        _rms, matrix, distortion, rvecs, tvecs = cv2.calibrateCamera(
            [points.astype(np.float32) for points in object_points],
            [points.astype(np.float32) for points in image_points],
            (width, height), guess, None, flags=flags,
        )
    except cv2.error as exc:
        raise ValueError(f"相机内参标定失败：{exc}") from exc
    squared_errors = []
    for points, corners, rvec, tvec in zip(object_points, image_points, rvecs, tvecs):
        projected, _ = cv2.projectPoints(points, rvec, tvec, matrix, distortion)
        difference = projected.reshape(4, 2) - corners
        squared_errors.extend(np.sum(difference**2, axis=1).tolist())
    reprojection_rmse = math.sqrt(float(np.mean(squared_errors)))
    fx, fy = float(matrix[0, 0]), float(matrix[1, 1])
    if not 200.0 <= fx <= 2000.0 or not 200.0 <= fy <= 2000.0:
        raise ValueError(f"内参标定焦距异常：fx={fx:.2f}, fy={fy:.2f}")
    return CameraCalibration(
        matrix=matrix, distortion=distortion, image_width=width, image_height=height,
        validated=False,
        metrics={"intrinsics_reprojection_rmse_px": reprojection_rmse},
    )


def _prepare_handeye_samples(
    samples: list[dict], calibration: CameraCalibration, model: RobotModel
) -> tuple[list[np.ndarray], list[np.ndarray], float]:
    base_gripper = []
    camera_tag = []
    squared_errors = []
    for raw in samples:
        measurement = TagMeasurement.from_dict(raw["measurement"])
        config = ServoConfig(tag_size_mm=float(raw["tag_size_mm"]))
        rotation, position = estimate_tag_pose(config, measurement, calibration)
        transforms = model.forward_kinematics(observation_to_urdf(raw["observation"]))
        aligned_gripper = model.tool_frames(transforms)["grasp"]
        tag_transform = np.eye(4)
        tag_transform[:3, :3] = rotation
        tag_transform[:3, 3] = position
        base_gripper.append(aligned_gripper)
        camera_tag.append(tag_transform)
        rvec, _ = cv2.Rodrigues(rotation)
        projected, _ = cv2.projectPoints(
            tag_object_points(config), rvec, position,
            camera_matrix(config, measurement, calibration), camera_distortion(calibration),
        )
        difference = projected.reshape(4, 2) - np.asarray(measurement.corners)
        squared_errors.extend(np.sum(difference**2, axis=1).tolist())
    return base_gripper, camera_tag, math.sqrt(float(np.mean(squared_errors)))


def _handeye_metrics(
    base_gripper: list[np.ndarray], camera_tag: list[np.ndarray], extrinsic: np.ndarray
) -> dict:
    tag_base = [bg @ extrinsic @ ct for bg, ct in zip(base_gripper, camera_tag)]
    centre = np.mean([transform[:3, 3] for transform in tag_base], axis=0)
    rotation = _mean_rotation([transform[:3, :3] for transform in tag_base])
    translation_errors = [float(np.linalg.norm(item[:3, 3] - centre) * 1000.0) for item in tag_base]
    rotation_errors = [_rotation_angle(item[:3, :3], rotation) for item in tag_base]
    pair_translation = []
    pair_rotation = []
    for first in range(len(tag_base)):
        for second in range(first + 1, len(tag_base)):
            # inv(T_bg_second) T_bg_first X = X T_ct_second inv(T_ct_first)
            a = np.linalg.inv(base_gripper[second]) @ base_gripper[first]
            b = camera_tag[second] @ np.linalg.inv(camera_tag[first])
            left = a @ extrinsic
            right = extrinsic @ b
            pair_translation.append(float(np.linalg.norm(left[:3, 3] - right[:3, 3]) * 1000.0))
            pair_rotation.append(_rotation_angle(left[:3, :3], right[:3, :3]))
    return {
        "tag_base_translation_rms_mm": math.sqrt(float(np.mean(np.square(translation_errors)))),
        "tag_base_translation_max_mm": max(translation_errors),
        "tag_base_rotation_rms_deg": math.sqrt(float(np.mean(np.square(rotation_errors)))),
        "tag_base_rotation_max_deg": max(rotation_errors),
        "ax_xb_translation_rms_mm": math.sqrt(float(np.mean(np.square(pair_translation)))),
        "ax_xb_translation_max_mm": max(pair_translation),
        "ax_xb_rotation_rms_deg": math.sqrt(float(np.mean(np.square(pair_rotation)))),
        "ax_xb_rotation_max_deg": max(pair_rotation),
    }


def calibrate_handeye_transforms(
    base_gripper: list[np.ndarray], camera_tag: list[np.ndarray]
) -> tuple[np.ndarray, dict]:
    if len(base_gripper) != len(camera_tag) or len(base_gripper) < MIN_HANDEYE_SAMPLES:
        raise ValueError(f"手眼标定至少需要 {MIN_HANDEYE_SAMPLES} 对有效位姿")
    gripper_rotations = []
    gripper_translations = []
    tag_rotations = []
    tag_translations = []
    for bg, ct in zip(base_gripper, camera_tag):
        bg = validate_transform(bg, "基座到夹爪位姿")
        ct = validate_transform(ct, "相机到 Tag 位姿")
        gripper_rotations.append(bg[:3, :3])
        gripper_translations.append(bg[:3, 3].reshape(3, 1))
        tag_rotations.append(ct[:3, :3])
        tag_translations.append(ct[:3, 3].reshape(3, 1))
    methods = (
        ("TSAI", cv2.CALIB_HAND_EYE_TSAI),
        ("PARK", cv2.CALIB_HAND_EYE_PARK),
        ("HORAUD", cv2.CALIB_HAND_EYE_HORAUD),
        ("ANDREFF", cv2.CALIB_HAND_EYE_ANDREFF),
        ("DANIILIDIS", cv2.CALIB_HAND_EYE_DANIILIDIS),
    )
    best = None
    for name, method in methods:
        try:
            rotation, translation = cv2.calibrateHandEye(
                gripper_rotations, gripper_translations, tag_rotations, tag_translations,
                method=method,
            )
            extrinsic = np.eye(4)
            extrinsic[:3, :3] = rotation
            extrinsic[:3, 3] = translation.reshape(3)
            extrinsic = validate_transform(extrinsic)
            metrics = _handeye_metrics(base_gripper, camera_tag, extrinsic)
        except (cv2.error, ValueError, np.linalg.LinAlgError):
            continue
        score = (
            metrics["tag_base_translation_rms_mm"]
            + 10.0 * metrics["tag_base_rotation_rms_deg"]
            + metrics["ax_xb_translation_rms_mm"]
            + 10.0 * metrics["ax_xb_rotation_rms_deg"]
        )
        if best is None or score < best[0]:
            best = (score, name, extrinsic, metrics)
    if best is None:
        raise ValueError("手眼标定没有产生有效结果，请增加臂形和旋转变化")
    _score, name, extrinsic, metrics = best
    metrics["method"] = name
    return extrinsic, metrics


def calibrate_from_samples(samples: list[dict], model: RobotModel) -> CameraCalibration:
    camera = calibrate_intrinsics_from_tags(samples)
    base_gripper, camera_tag, reprojection_rmse = _prepare_handeye_samples(samples, camera, model)
    extrinsic, metrics = calibrate_handeye_transforms(base_gripper, camera_tag)
    metrics["handeye_reprojection_rmse_px"] = reprojection_rmse
    metrics.update(camera.metrics)
    metrics["sample_count"] = len(samples)
    metrics["acceptance"] = {
        "max_reprojection_rmse_px": 2.0,
        "max_tag_base_translation_rms_mm": 10.0,
        "max_tag_base_rotation_rms_deg": 2.0,
        "max_ax_xb_translation_rms_mm": 10.0,
        "max_ax_xb_rotation_rms_deg": 2.0,
    }
    validated = (
        reprojection_rmse <= 2.0
        and metrics["tag_base_translation_rms_mm"] <= 10.0
        and metrics["tag_base_rotation_rms_deg"] <= 2.0
        and metrics["ax_xb_translation_rms_mm"] <= 10.0
        and metrics["ax_xb_rotation_rms_deg"] <= 2.0
    )
    return CameraCalibration(
        matrix=camera.matrix, distortion=camera.distortion, extrinsic=extrinsic,
        image_width=camera.image_width, image_height=camera.image_height,
        validated=validated, metrics=metrics, method=metrics["method"],
    )
