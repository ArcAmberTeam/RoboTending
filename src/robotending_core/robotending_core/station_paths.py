"""Resolve writable per-machine settings separately from installed resources."""

import os
from pathlib import Path


def legacy_workspace():
    configured = os.getenv("ROBOTENDING_LEGACY_WORKSPACE")
    if configured:
        workspace = Path(configured).expanduser()
        # Management also uses this variable to locate installed launchers.
        # An ament share directory contains resources, never writable settings.
        if workspace.name == "launchers" and (workspace.parent / "package.xml").is_file():
            return None
        return workspace
    # A checkout or a local colcon install may still have the deployed settings.
    for parent in Path(__file__).resolve().parents:
        old = parent / "rebotarm_ros2_mvp"
        if old.is_dir() and (parent / "ros/src/robotending/package.xml").is_file():
            return old
    old = Path.home() / "rebotarm_ros2_mvp"
    return old if old.is_dir() else None


def state_directory():
    configured = os.getenv("ROBOTENDING_STATE_DIR")
    if configured:
        return Path(configured).expanduser()
    default = Path(os.getenv("XDG_STATE_HOME", Path.home() / ".local/state")) / "robotending"
    return legacy_workspace() or default


def calibration_directory():
    configured = os.getenv("ROBOTENDING_CALIBRATION_DIR")
    if configured:
        return Path(configured).expanduser()
    if not os.getenv("ROBOTENDING_STATE_DIR"):
        legacy = legacy_workspace()
        if legacy:
            return legacy.parent / "rebot-arm-control/config"
    return state_directory() / "config"
