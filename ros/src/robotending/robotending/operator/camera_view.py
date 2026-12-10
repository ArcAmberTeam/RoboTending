"""Read-only, tool-relative FOV estimate for the station's 640×480 camera.

The effective focal length is a Tag measurement, not a full lens calibration.
Bearings project the middle image row onto TCP XY; clockwise is positive and
TCP +X is forward. This display has no range scale or collision-safety meaning.
"""

import math
import json
from pathlib import Path

import numpy as np
from robotending_core.station_paths import state_directory
from robotending_core.vision.camera_calibration import save_json_atomic


def camera_view(focal, basis, offset=(0., 0., 0.)):
    if not math.isfinite(focal) or focal <= 0:
        return None
    basis = np.asarray(basis, dtype=float)
    if (basis.shape != (3, 3) or not np.all(np.isfinite(basis))
            or not np.allclose(basis.T @ basis, np.eye(3), atol=1e-5)
            or not math.isclose(float(np.linalg.det(basis)), 1., abs_tol=1e-5)):
        return None
    rays = [basis @ np.array([x / focal, 0., 1.]) for x in (-320., 320.)]
    # This forward display cannot describe a backwards or edge-on camera.
    if any(ray[0] <= 1e-6 for ray in rays):
        return None
    left, right = [math.degrees(math.atan2(-ray[1], ray[0])) for ray in rays]
    if not -89. < left < right < 89.:
        return None
    return {
        "frame": "gripper_tcp", "forwardAxis": "+X", "source": "measured-focal-estimate",
        "width": 640, "height": 480,
        "horizontalFovDeg": math.degrees(2 * math.atan(320 / focal)),
        "verticalFovDeg": math.degrees(2 * math.atan(240 / focal)),
        "leftBearingDeg": left, "rightBearingDeg": right,
        "originXmm": float(-offset[1] * 1000), "originYmm": float(offset[0] * 1000),
    }


class CameraViews:
    """Per-source display overrides; never alter PnP or motion calibration."""

    def __init__(self, estimate=None, path=None):
        self.estimate = estimate
        self.path = Path(path) if path is not None else state_directory() / "camera-views.json"

    def load(self):
        if not self.path.exists(): return {}
        data = json.loads(self.path.read_text())
        if not isinstance(data, dict): raise ValueError("相机视角配置格式无效")
        return data

    @staticmethod
    def key(configuration):
        return f"{configuration.camera_id}:{configuration.resolution.width}x{configuration.resolution.height}"

    def get(self, configuration):
        if configuration is None: return None
        profile = configuration.resolution
        original = (configuration.header.frame_id == "gripper_camera_optical_frame"
                    and (profile.width, profile.height) == (640, 480))
        angle = self.load().get(self.key(configuration))
        if angle is None: return self.estimate if original else None
        if type(angle) not in (float, int) or not math.isfinite(angle) or not 10 <= angle <= 170:
            raise ValueError("相机视角配置必须为 10°–170°")
        center = ((self.estimate["leftBearingDeg"] + self.estimate["rightBearingDeg"]) / 2
                  if original and self.estimate else 0.)
        return {"frame": "gripper_tcp", "forwardAxis": "+X", "source": "manual-display",
                "width": profile.width, "height": profile.height,
                "horizontalFovDeg": angle, "verticalFovDeg": None,
                "originXmm": self.estimate.get("originXmm", 0.) if original and self.estimate else 0.,
                "originYmm": self.estimate.get("originYmm", 0.) if original and self.estimate else 0.,
                "leftBearingDeg": center - angle / 2, "rightBearingDeg": center + angle / 2}

    def save(self, configuration, angle):
        if configuration is None or configuration.resolution.width <= 0:
            raise ValueError("摄像头尚未连接")
        if type(angle) not in (float, int) or not math.isfinite(angle) or not 10 <= angle <= 170:
            raise ValueError("可视角度必须为 10°–170°")
        values = self.load()
        values[self.key(configuration)] = angle
        save_json_atomic(self.path, values)
        return self.get(configuration)
