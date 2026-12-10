"""Non-blocking USB camera preview and AprilTag measurement.

Frames contain JPEG data, detected IDs and 2D marker measurements. Distance is
estimated later from configurable focal length and physical tag size; no 6-DoF
pose, robot command or CNC output is produced here.
"""

from __future__ import annotations

import os
import queue
import threading
import time
from typing import Any

import cv2
from robotending_core.vision.tag_families import TAG_FAMILY_MAX_IDS


TAG_FAMILIES = {
    "36h11": {"dictionary": cv2.aruco.DICT_APRILTAG_36h11, "max_id": TAG_FAMILY_MAX_IDS["36h11"]},
    "25h9": {"dictionary": cv2.aruco.DICT_APRILTAG_25h9, "max_id": TAG_FAMILY_MAX_IDS["25h9"]},
}


def create_detector(family: str, *, refine_corners: bool = False) -> Any:
    """Create only an explicitly selected detector; never silently swap families."""
    if family not in TAG_FAMILIES:
        raise ValueError(f"不支持的 AprilTag 编码：{family}")
    dictionary = cv2.aruco.getPredefinedDictionary(TAG_FAMILIES[family]["dictionary"])
    parameters = cv2.aruco.DetectorParameters()
    # Let the measurement bounds decide whether all four corners are in-frame.
    # OpenCV's default rejects intact markers touching the outer 3 px band.
    parameters.minDistanceToBorder = 1
    if refine_corners:
        parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        parameters.cornerRefinementWinSize = 3
    return cv2.aruco.ArucoDetector(dictionary, parameters)


def _quad_measurements(raw_corners: Any, width: int, height: int) -> dict[str, Any]:
    import numpy as np

    points = np.asarray(raw_corners, dtype=np.float32).reshape(4, 2)
    sides = np.linalg.norm(np.roll(points, -1, axis=0) - points, axis=1)
    if not np.all(np.isfinite(points)) or not np.all(np.isfinite(sides)):
        raise ValueError("标签角点不是有限数值")
    if not cv2.isContourConvex(points) or float(sides.min()) < 8.0:
        raise ValueError("标签四边形太小或不是凸四边形")
    if float(sides.max() / sides.min()) > 4.0:
        raise ValueError("标签四边形透视变形过大")
    if np.any(points < 2.0) or np.any(points[:, 0] > width - 2.0) or np.any(points[:, 1] > height - 2.0):
        raise ValueError("标签四边形或边缘不完整")
    area = abs(float(cv2.contourArea(points)))
    if area < 32.0 or area > width * height * 0.5:
        raise ValueError("标签四边形面积不合理")
    # The projected center of a planar square is its diagonal intersection.
    # Averaging the four image corners shifts the aim when the tag is tilted.
    a, b, c, d = points.astype(np.float64)
    first, second = c - a, d - b
    offset = b - a
    denominator = first[0] * second[1] - first[1] * second[0]
    if abs(denominator) < 1e-9:
        raise ValueError("标签对角线退化")
    fraction = (offset[0] * second[1] - offset[1] * second[0]) / denominator
    center = a + fraction * first
    return {
        "center": (float(center[0]), float(center[1])),
        "corners": tuple((float(point[0]), float(point[1])) for point in points),
        "size_px": float(sides.mean()),
        "image_width": int(width),
        "image_height": int(height),
    }


def detect_apriltags_detailed(
    frame: Any,
    detector: Any,
    target_id: int | None = None,
    family: str = "36h11",
) -> dict[str, Any]:
    """Return decoded tags with valid geometry. Ignore rejected quadrilaterals."""
    if family not in TAG_FAMILIES:
        raise ValueError(f"不支持的 AprilTag 编码：{family}")
    frame = frame.copy()
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners, marker_ids, _ = detector.detectMarkers(gray)
    detected_ids = sorted(int(value) for value in marker_ids.flatten()) if marker_ids is not None else []
    image_height, image_width = frame.shape[:2]
    quality = {
        "brightness": float(gray.mean()),
        "contrast": float(gray.std()),
        "focus_score": float(cv2.Laplacian(gray, cv2.CV_64F).var()),
    }
    quality["hint"] = (
        "画面可能偏暗" if quality["brightness"] < 40.0 else
        "画面可能过曝" if quality["brightness"] > 220.0 else
        "画面可能失焦或运动模糊" if quality["focus_score"] < 45.0 else
        "图像质量仅作辅助提示；保持完整白色静区"
    )
    cv2.drawMarker(frame, (image_width // 2, image_height // 2), (180, 180, 180), cv2.MARKER_CROSS, 22, 1)
    tags = []
    if marker_ids is not None:
        cv2.aruco.drawDetectedMarkers(frame, corners, marker_ids)
        for marker_corners, raw_id in zip(corners, marker_ids.flatten()):
            tag_id = int(raw_id)
            try:
                tag = _quad_measurements(marker_corners, image_width, image_height)
            except (ValueError, TypeError):
                # A decoded ID can still have unusable geometry. Keep the ID
                # for diagnostics, but never publish it as a motion target.
                continue
            tag.update(id=tag_id, family=family, decoded=True)
            tags.append(tag)
            if tag_id == target_id:
                center_x, center_y = tag["center"]
                center = (round(center_x), round(center_y))
                cv2.circle(frame, center, 8, (0, 220, 0), 2)
                cv2.line(frame, (image_width // 2, image_height // 2), center, (0, 220, 0), 1)
                cv2.putText(
                    frame, f"TARGET {family} ID {tag_id}  {tag['size_px']:.1f}px",
                    (max(4, center[0] - 70), max(18, center[1] - 14)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 220, 0), 1,
                )
    tags.sort(key=lambda tag: tag["id"])
    return {
        "frame": frame, "ids": detected_ids, "tags": tags,
        "quality": quality, "family": family,
    }


def detect_apriltags(
    frame: Any,
    detector: Any,
    target_id: int | None = None,
) -> tuple[Any, list[int], list[dict[str, Any]]]:
    """Keep the original three-value API for camera and calibration callers."""
    result = detect_apriltags_detailed(frame, detector, target_id)
    return result["frame"], result["ids"], result["tags"]


class CameraStream:
    def __init__(self, device: str, target_id: int | None = None, family: str = "36h11",
                 *, refine_corners: bool = False, width: int = 640, height: int = 480,
                 pixel_format: str | None = None) -> None:
        if family not in TAG_FAMILIES:
            raise ValueError(f"不支持的 AprilTag 编码：{family}")
        self.device = device.strip()
        self.width, self.height, self.pixel_format = width, height, pixel_format
        self._target = family, target_id
        self.refine_corners = refine_corners
        self.frames: queue.Queue[dict[str, Any]] = queue.Queue(maxsize=1)
        self.statuses: queue.Queue[dict[str, str]] = queue.Queue()
        self._stop_requested = threading.Event()
        self._thread = threading.Thread(
            target=self._run,
            name="rebot-camera",
            daemon=True,
        )
        self._started = False

    @property
    def running(self) -> bool:
        return self._started and self._thread.is_alive() and not self._stop_requested.is_set()

    @property
    def closed(self) -> bool:
        return not self._started or not self._thread.is_alive()

    @property
    def target_id(self) -> int | None:
        return self._target[1]

    @target_id.setter
    def target_id(self, value: int | None) -> None:
        self._target = self._target[0], value

    def start(self) -> None:
        if self._started:
            return
        self._started = True
        self._thread.start()

    def set_target(self, family: str, target_id: int | None) -> None:
        if family not in TAG_FAMILIES:
            raise ValueError(f"不支持的 AprilTag 编码：{family}")
        self._target = family, target_id

    def stop(self) -> None:
        self._stop_requested.set()
        if self._started and self._thread is not threading.current_thread():
            self._thread.join(timeout=1.5)

    def _status(self, state: str, message: str) -> None:
        self.statuses.put({"state": state, "message": message})

    def _publish_frame(self, item: dict[str, Any]) -> None:
        try:
            self.frames.put_nowait(item)
        except queue.Full:
            try:
                self.frames.get_nowait()
            except queue.Empty:
                pass
            try:
                self.frames.put_nowait(item)
            except queue.Full:
                pass

    def _run(self) -> None:
        failed = False
        capture = None
        try:
            if not os.path.exists(self.device):
                raise RuntimeError(f"相机设备不存在：{self.device}")
            if not os.access(self.device, os.R_OK | os.W_OK):
                raise RuntimeError(f"没有相机读写权限：{self.device}")

            self._status("opening", f"正在打开 {self.device}")
            capture = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
            if not capture.isOpened():
                raise RuntimeError(f"无法打开相机：{self.device}")
            if self.pixel_format:
                capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*self.pixel_format))
            capture.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            capture.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
            actual = (round(capture.get(cv2.CAP_PROP_FRAME_WIDTH)), round(capture.get(cv2.CAP_PROP_FRAME_HEIGHT)))
            if actual != (self.width, self.height):
                raise RuntimeError(f"相机未接受所选分辨率：请求 {self.width}×{self.height}，实际 {actual[0]}×{actual[1]}")
            capture.set(cv2.CAP_PROP_FPS, 30.0)
            capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)

            family, _ = self._target
            detector = create_detector(family, refine_corners=self.refine_corners)
            read_failures = 0
            last_frame_at = 0.0
            sequence = 0
            self._status("running", f"相机已打开；AprilTag {family} 识别中")

            while not self._stop_requested.is_set():
                read_started = time.monotonic()
                ok, frame = capture.read()
                read_finished = time.monotonic()
                if not ok or frame is None:
                    read_failures += 1
                    if read_failures >= 15:
                        raise RuntimeError("相机连续读取失败；请检查设备节点或占用情况")
                    time.sleep(0.05)
                    continue
                read_failures = 0
                if frame.shape[:2] != (self.height, self.width):
                    raise RuntimeError("相机帧尺寸与所选分辨率不符")

                detect_started = time.monotonic()
                frame_family, target_id = self._target
                if frame_family != family:
                    detector = create_detector(frame_family, refine_corners=self.refine_corners)
                    family = frame_family
                result = detect_apriltags_detailed(
                    frame, detector, target_id=target_id, family=family
                )
                detect_finished = time.monotonic()
                raw_frame = frame
                frame = result["frame"]

                # Do not add a second software queue behind the camera's own 30 fps.
                # Publish promptly so a temporary slow frame is visible to the watchdog.
                # V4L2 exposes no capture timestamp here. Conservatively include
                # read and detection latency instead of rejuvenating a slow frame.
                timestamp = read_started
                frame_interval = detect_finished - last_frame_at if last_frame_at else 0.0
                last_frame_at = detect_finished
                sequence += 1
                encoded, jpeg = cv2.imencode(
                    ".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 82]
                )
                if not encoded:
                    continue
                self._publish_frame(
                    {
                        "jpeg": jpeg.tobytes(),
                        "raw_frame": raw_frame,
                        "ids": result["ids"],
                        "tags": result["tags"],
                        "quality": result["quality"],
                        "family": family,
                        "target_id": target_id,
                        "width": int(frame.shape[1]),
                        "height": int(frame.shape[0]),
                        "timestamp": timestamp,
                        "sequence": sequence,
                        "fps": 1.0 / frame_interval if frame_interval > 0.0 else 0.0,
                        "capture_ms": (read_finished - read_started) * 1000.0,
                        "detect_ms": (detect_finished - detect_started) * 1000.0,
                    }
                )
        except Exception as exc:
            failed = True
            self._status("error", str(exc))
        finally:
            if capture is not None:
                capture.release()
            if not failed:
                self._status("stopped", "相机已关闭")
