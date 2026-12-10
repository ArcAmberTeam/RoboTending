"""V4L2 capture-device inventory and saved selection, without starting a stream."""

from dataclasses import dataclass
import fcntl
import hashlib
import json
import os
from pathlib import Path
import struct
import tempfile
from .resolutions import supported_resolutions


DEFAULT_CAMERA = "/dev/v4l/by-id/usb-UGREEN_Camera_UGREEN_Camera_SN0001-video-index0"


def camera_frame_id(device, width=640, height=480):
    if device == DEFAULT_CAMERA and (width, height) == (640, 480):
        return "gripper_camera_optical_frame"
    return "camera_" + hashlib.sha256(f"{device}:{width}x{height}".encode()).hexdigest()[:12] + "_optical_frame"


def capture_device(path):
    descriptor = os.open(path, os.O_RDWR | os.O_NONBLOCK)
    try:
        data = bytearray(104)
        fcntl.ioctl(descriptor, 0x80685600, data)  # VIDIOC_QUERYCAP
        _, caps, device_caps = struct.unpack_from("III", data, 80)
        caps = device_caps if caps & 0x80000000 else caps
        return bool(caps & (0x1 | 0x1000))  # VIDEO_CAPTURE / VIDEO_CAPTURE_MPLANE
    finally:
        os.close(descriptor)


@dataclass(frozen=True)
class Camera:
    id: str
    name: str
    endpoint: str
    available: bool
    reason: str = ""


class Cameras:
    def __init__(self, path=None, *, sys_root=Path("/sys"), dev_root=Path("/dev"), probe=capture_device, modes=supported_resolutions):
        state = Path(os.environ.get("ROBOTENDING_STATE_DIR",
            str(Path(os.environ.get("XDG_STATE_HOME", str(Path.home() / ".local/state"))) / "robotending")))
        self.path = Path(path) if path is not None else state / "camera-selection.json"
        self.modes = modes
        self.sys, self.dev, self.probe = Path(sys_root), Path(dev_root), probe

    def devices(self):
        aliases = {}
        for alias in sorted((self.dev / "v4l/by-id").glob("*")):
            if alias.exists(): aliases.setdefault(alias.resolve(), alias)
        result = []
        for entry in sorted((self.sys / "class/video4linux").glob("video*")):
            device = self.dev / entry.name
            try:
                name = (entry / "name").read_text().strip()
                available, reason = True, ""
                if not self.probe(device): continue
            except PermissionError:
                # UVC metadata nodes are not selectable cameras.
                try:
                    if (entry / "index").read_text().strip() != "0": continue
                except OSError:
                    continue
                available, reason = False, "无摄像头访问权限"
            except OSError:
                continue
            endpoint = str(aliases.get(device.resolve(), device))
            result.append(Camera(endpoint, f"{name} · {entry.name}", endpoint, available, reason))
        return result

    def load(self):
        try:
            value = json.loads(self.path.read_text())["device"]
        except FileNotFoundError:
            return DEFAULT_CAMERA
        if not isinstance(value, str) or not value.startswith(str(self.dev) + "/"):
            raise ValueError("Invalid saved camera selection")
        return value

    def require(self, identifier):
        item = next((item for item in self.devices() if item.id == identifier), None)
        if item is None: raise ValueError("摄像头已拔出或不是视频采集设备，请刷新列表")
        if not item.available: raise ValueError(item.reason)
        return item

    def resolution(self, device, identifier=None):
        options = self.modes(device)
        if identifier is None:
            try:
                identifier = json.loads(self.path.read_text()).get("resolutions", {}).get(device)
            except FileNotFoundError:
                pass
            return next((item for item in options if item.id == identifier), options[0] if options else None)
        item = next((item for item in options if item.id == identifier), None)
        if item is None: raise ValueError("摄像头不支持所选分辨率，请刷新列表")
        return item

    def save(self, device, resolution=None):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        try:
            saved = json.loads(self.path.read_text())
        except FileNotFoundError:
            saved = {}
        saved["device"] = device.endpoint
        if resolution is not None:
            saved.setdefault("resolutions", {})[device.endpoint] = resolution.id
        name = None
        try:
            with tempfile.NamedTemporaryFile(mode="w", dir=self.path.parent, delete=False) as file:
                name = file.name
                json.dump(saved, file)
                file.flush()
                os.fsync(file.fileno())
            os.replace(name, self.path)
        finally:
            if name is not None: Path(name).unlink(missing_ok=True)
