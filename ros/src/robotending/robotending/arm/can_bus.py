"""Linux CAN inventory and persistent selection; never opens or configures a bus.

RealArm owns selection safety and the sole motorbridge connection. Filesystem
roots are injectable so inventory tests need neither ROS nor physical devices.
"""

from dataclasses import asdict, dataclass
import json
import os
from pathlib import Path
import tempfile


DEFAULT_PORT = "/dev/serial/by-id/usb-HDSC_CDC_Device_00000000050C-if00"


@dataclass(frozen=True)
class CanDevice:
    id: str
    name: str
    transport: str
    endpoint: str
    state: str
    available: bool
    reason: str = ""


class CanBus:
    def __init__(self, selection_path=None, *, sys_root=Path("/sys"), dev_root=Path("/dev"), access=os.access):
        state = Path(os.environ.get("ROBOTENDING_STATE_DIR",
            str(Path(os.environ.get("XDG_STATE_HOME", str(Path.home() / ".local/state"))) / "robotending")))
        self.path = Path(selection_path) if selection_path is not None else state / "can-selection.json"
        self.sys = Path(sys_root)
        self.dev = Path(dev_root)
        self.access = access

    def devices(self):
        devices = []
        for interface in sorted((self.sys / "class/net").glob("*")):
            try:
                if (interface / "type").read_text().strip() != "280":  # ARPHRD_CAN
                    continue
                up = bool(int((interface / "flags").read_text().strip(), 0) & 1)
            except (OSError, ValueError):
                continue  # Hot-unplug during enumeration.
            devices.append(CanDevice(f"socketcan:{interface.name}", interface.name,
                "socketcan", interface.name, "up" if up else "down", up,
                "" if up else "接口未启动"))
        aliases = {}
        for alias in sorted((self.dev / "serial/by-id").glob("*")):
            if alias.exists():
                aliases.setdefault(alias.resolve(), alias)
        for tty in sorted((self.sys / "class/tty").glob("*")):
            if not tty.name.startswith(("ttyACM", "ttyUSB")):
                continue
            # Only the known DM bridge USB identity is advertised as DM serial.
            # Other serial devices (including leader arms) are not CAN adapters.
            usb = (tty / "device").resolve()
            recognized = False
            for parent in (usb, *usb.parents):
                try:
                    recognized = ((parent / "idVendor").read_text().strip().lower(),
                                  (parent / "idProduct").read_text().strip().lower()) == ("2e88", "4603")
                    break
                except OSError:
                    continue
            device = self.dev / tty.name
            if not recognized or not device.exists():
                continue
            endpoint = str(aliases.get(device.resolve(), device))
            available = self.access(endpoint, os.R_OK | os.W_OK)
            devices.append(CanDevice(f"dm-serial:{endpoint}", f"{tty.name} · HDSC USB-CAN",
                "dm-serial", endpoint, "ready" if available else "permission_denied", available,
                "" if available else "无串口访问权限"))
        return devices

    def load(self, port=None):
        if port is not None:
            return "dm-serial", port  # Existing --port callers retain their behavior.
        try:
            selection = json.loads(self.path.read_text())
        except FileNotFoundError:
            return "dm-serial", DEFAULT_PORT
        transport, endpoint = selection["transport"], selection["endpoint"]
        if transport not in {"dm-serial", "socketcan"} or not isinstance(endpoint, str) or not endpoint:
            raise ValueError("Invalid saved CAN selection")
        return transport, endpoint

    def require(self, identifier):
        if not isinstance(identifier, str) or not 0 < len(identifier) <= 512:
            raise ValueError("请选择有效 CAN 接口")
        device = next((item for item in self.devices() if item.id == identifier), None)
        if device is None:
            raise ValueError("CAN 接口已拔出或不存在，请刷新列表")
        if not device.available:
            raise ValueError(device.reason)
        return device

    def save(self, device):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        name = None
        try:
            with tempfile.NamedTemporaryFile(mode="w", dir=self.path.parent, delete=False) as output:
                name = output.name
                json.dump(asdict(device), output)
                output.flush()
                os.fsync(output.fileno())
            os.replace(name, self.path)
        finally:
            if name is not None:
                Path(name).unlink(missing_ok=True)
