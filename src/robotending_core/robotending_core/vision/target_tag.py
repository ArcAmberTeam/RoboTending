"""Persistent target selection shared by the two local ROS domains."""

from dataclasses import asdict, dataclass
import json
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

from robotending_core.station_paths import state_directory
from robotending_core.vision.tag_families import TAG_FAMILY_MAX_IDS


TARGET_FILE = state_directory() / "target-tag.json"
TARGET_EDIT_MODES = {"hold", "disabled", "read_only", "fault"}


@dataclass(frozen=True)
class TargetTag:
    family: str = "25h9"
    target_id: int = 0

    def __post_init__(self):
        if not isinstance(self.family, str) or self.family not in TAG_FAMILY_MAX_IDS:
            raise ValueError("请选择 25h9 或 36h11。")
        maximum = TAG_FAMILY_MAX_IDS[self.family]
        if type(self.target_id) is not int or not -1 <= self.target_id <= maximum:
            raise ValueError(f"{self.family} 的 Tag ID 范围为 0–{maximum}。")

    def require_id(self):
        if self.target_id < 0:
            raise ValueError("请选择一个具体的 Tag ID。")
        return self


def load_target(default):
    try:
        data = json.loads(TARGET_FILE.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return default
    if not isinstance(data, dict):
        raise ValueError("目标 Tag 设置格式无效。")
    return TargetTag(data.get("family"), data.get("target_id")).require_id()


def save_target(target):
    target.require_id()
    TARGET_FILE.parent.mkdir(parents=True, exist_ok=True)
    temp = None
    try:
        with NamedTemporaryFile(mode="w", encoding="utf-8", dir=TARGET_FILE.parent, delete=False) as stream:
            temp = Path(stream.name)
            json.dump(asdict(target), stream)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        temp.replace(TARGET_FILE)
    finally:
        if temp is not None:
            temp.unlink(missing_ok=True)
