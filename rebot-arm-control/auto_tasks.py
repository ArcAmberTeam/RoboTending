"""Validated task definitions for the preparation-only automation layer.

This module deliberately contains no robot motion or CNC output. Automatic
motion remains unavailable until calibration, docking feedback and interlocks
are implemented and verified.
"""

from __future__ import annotations

import re
import uuid
from dataclasses import dataclass
from datetime import datetime


TASK_ACTIONS = {"取料": "PICK_FIXTURE", "送料": "DELIVER_FIXTURE"}
FIXTURE_IDS = {"fixture_A"}
STATION_IDS = {"cnc_fixture_01", "tray_01"}
APRILTAG_36H11_MAX_ID = 586

TASK_STAGES = {
    "PICK_FIXTURE": (
        ("command", "指令校验"),
        ("devices", "设备与互斥检查"),
        ("vision", "相机与 AprilTag 检查"),
        ("calibration", "手眼标定"),
        ("predock", "预对接"),
        ("hold", "机械臂保持确认"),
        ("cnc", "CNC 释放确认"),
        ("retreat", "脱离与撤退"),
    ),
    "DELIVER_FIXTURE": (
        ("command", "指令校验"),
        ("devices", "设备与夹具保持检查"),
        ("vision", "目标工位参考检查"),
        ("calibration", "工位位姿标定"),
        ("predock", "CNC 预放置"),
        ("cnc", "CNC 吸合确认"),
        ("hold", "机械臂解除保持"),
        ("retreat", "撤退与完成确认"),
    ),
}

PRECHECK_OVERRIDE_MODES = {
    "自动": "auto",
    "强制通过": "pass",
    "强制失败": "fail",
}


def resolve_precheck_override(
    status: str,
    detail: str,
    override: str,
    developer_enabled: bool,
) -> tuple[str, str, bool]:
    """Apply a display/preflight override without changing hardware interlocks."""
    mode = PRECHECK_OVERRIDE_MODES.get(override)
    if mode is None:
        raise ValueError(f"未知预检覆盖方式：{override}")
    if not developer_enabled or mode == "auto":
        return status, detail, False
    overridden_status = "通过" if mode == "pass" else "失败"
    return (
        overridden_status,
        f"开发者{override}；原结果：{status} · {detail}",
        True,
    )


@dataclass(frozen=True)
class TaskRequest:
    action: str
    fixture_id: str
    tag_id: int
    station_id: str
    command_id: str


def new_command_id() -> str:
    timestamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    return f"AUTO-{timestamp}-{uuid.uuid4().hex[:8]}"


def validate_request(
    action_label: str,
    fixture_id: str,
    tag_id: object,
    station_id: str,
    command_id: str,
) -> TaskRequest:
    errors = []
    action = TASK_ACTIONS.get(action_label.strip(), "")
    if not action:
        errors.append("未知任务类型")

    fixture_id = fixture_id.strip()
    if fixture_id not in FIXTURE_IDS:
        errors.append("夹具不在已配置白名单中")

    try:
        parsed_tag_id = int(str(tag_id).strip())
    except (TypeError, ValueError):
        parsed_tag_id = -1
        errors.append("AprilTag ID 必须是整数")
    if not 0 <= parsed_tag_id <= APRILTAG_36H11_MAX_ID:
        if "AprilTag ID 必须是整数" not in errors:
            errors.append("AprilTag 36h11 ID 必须在 0–586 之间")

    station_id = station_id.strip()
    if station_id not in STATION_IDS:
        errors.append("工位不在已配置白名单中")

    command_id = command_id.strip()
    if not re.fullmatch(r"[A-Za-z0-9._:-]{8,80}", command_id):
        errors.append("指令编号须为 8–80 位字母、数字或 . _ : -")

    if errors:
        raise ValueError("；".join(errors))
    return TaskRequest(action, fixture_id, parsed_tag_id, station_id, command_id)
