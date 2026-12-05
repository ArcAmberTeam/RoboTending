"""Configurable, read-only grasp-frame offsets and their Tk settings panel."""

from __future__ import annotations

import json
import math
from pathlib import Path
import tkinter as tk
from tkinter import ttk

import numpy as np

from robot_model import APP_DIR, compose_transform


CONFIG_PATH = APP_DIR / "tool_frames.json"
DEFAULT_XYZ_MM = (0.0, 0.0, 0.0)
DEFAULT_RPY_DEG = (0.0, 0.0, 0.0)


def validate_grasp_values(xyz_mm, rpy_deg) -> tuple[np.ndarray, np.ndarray]:
    xyz = np.asarray(tuple(float(value) for value in xyz_mm), dtype=np.float64)
    rpy = np.asarray(tuple(float(value) for value in rpy_deg), dtype=np.float64)
    if xyz.shape != (3,) or rpy.shape != (3,) or not np.all(np.isfinite(xyz)) or not np.all(np.isfinite(rpy)):
        raise ValueError("请输入完整的 3 个平移值和 3 个旋转值")
    if np.any(np.abs(xyz) > 500.0):
        raise ValueError("单个平移偏移不能超过 ±500 mm")
    if np.any(np.abs(rpy) > 180.0):
        raise ValueError("单个旋转偏移不能超过 ±180°")
    return xyz, rpy


def grasp_delta_from_values(xyz_mm, rpy_deg) -> np.ndarray:
    xyz, rpy = validate_grasp_values(xyz_mm, rpy_deg)
    return compose_transform(xyz=xyz / 1000.0, rpy=np.radians(rpy))


def load_grasp_delta(path: Path = CONFIG_PATH):
    if not path.exists():
        return np.eye(4), DEFAULT_XYZ_MM, DEFAULT_RPY_DEG
    data = json.loads(path.read_text(encoding="utf-8"))
    if data.get("version") != 1:
        raise ValueError("不支持的坐标系配置版本")
    xyz = data["grasp_delta"]["xyz_mm"]
    rpy = data["grasp_delta"]["rpy_deg"]
    return grasp_delta_from_values(xyz, rpy), tuple(xyz), tuple(rpy)


def save_grasp_delta(path: Path, xyz_mm, rpy_deg) -> None:
    xyz, rpy = validate_grasp_values(xyz_mm, rpy_deg)
    data = {
        "version": 1,
        "reference": "official_finger_geometry_center",
        "axes": "Z=approach, Y=closing, right-handed X",
        "grasp_delta": {"xyz_mm": xyz.tolist(), "rpy_deg": rpy.tolist()},
    }
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


class ToolFramePanel(ttk.Frame):
    def __init__(self, parent, viewer) -> None:
        super().__init__(parent, padding=18)
        self.viewer = viewer
        self.status_var = tk.StringVar()
        self.xyz_vars = [tk.StringVar(value=f"{value:.2f}") for value in DEFAULT_XYZ_MM]
        self.rpy_vars = [tk.StringVar(value=f"{value:.2f}") for value in DEFAULT_RPY_DEG]
        ttk.Label(self, text="末端接口与抓取坐标系", style="Section.TLabel").grid(
            row=0, column=0, columnspan=6, sticky="w", pady=(0, 10)
        )
        ttk.Label(
            self,
            text=(
                "END 来自官方 URDF end_link；CENTER 是官方夹爪网格的几何中点。"
                "GRASP = CENTER + 下方偏移。Z 为接近／离开方向，Y 为夹爪开合方向。"
            ),
            style="Muted.TLabel",
            wraplength=880,
        ).grid(row=1, column=0, columnspan=6, sticky="w", pady=(0, 18))

        for column, (label, var) in enumerate(zip(("X (mm)", "Y (mm)", "Z (mm)"), self.xyz_vars)):
            ttk.Label(self, text=label).grid(row=2, column=column * 2, sticky="w", padx=(0, 5))
            ttk.Entry(self, textvariable=var, width=12).grid(row=2, column=column * 2 + 1, sticky="w", padx=(0, 18))
        for column, (label, var) in enumerate(zip(("Roll (°)", "Pitch (°)", "Yaw (°)"), self.rpy_vars)):
            ttk.Label(self, text=label).grid(row=3, column=column * 2, sticky="w", padx=(0, 5), pady=(12, 0))
            ttk.Entry(self, textvariable=var, width=12).grid(row=3, column=column * 2 + 1, sticky="w", padx=(0, 18), pady=(12, 0))

        buttons = ttk.Frame(self)
        buttons.grid(row=4, column=0, columnspan=6, sticky="w", pady=20)
        ttk.Button(buttons, text="应用并保存", command=self.apply, style="Accent.TButton").pack(side="left")
        ttk.Button(buttons, text="恢复模型基准", command=self.reset).pack(side="left", padx=10)
        ttk.Label(
            self,
            text=(
                "注意：这里只改变三维显示中的抓取参考点，不会驱动机械臂。"
                "默认几何中心不等于实际夹具接触点；未完成现场标定前，不得直接用于机床自动抓取。"
            ),
            foreground="#9F1239",
            background="#FFF1F2",
            wraplength=880,
            padding=12,
        ).grid(row=5, column=0, columnspan=6, sticky="ew", pady=(0, 14))
        ttk.Label(self, textvariable=self.status_var, style="Muted.TLabel", wraplength=880).grid(
            row=6, column=0, columnspan=6, sticky="w"
        )
        if viewer is None:
            self.status_var.set("三维模型不可用，无法设置抓取坐标系。")
        else:
            try:
                delta, xyz, rpy = load_grasp_delta()
                for var, value in zip(self.xyz_vars, xyz):
                    var.set(f"{value:.2f}")
                for var, value in zip(self.rpy_vars, rpy):
                    var.set(f"{value:.2f}")
                viewer.set_grasp_delta(delta)
                self.status_var.set(f"配置已载入：{CONFIG_PATH}")
            except Exception as exc:
                self.status_var.set(f"配置读取失败，已使用模型基准：{exc}")

    def _values(self):
        return [float(var.get()) for var in self.xyz_vars], [float(var.get()) for var in self.rpy_vars]

    def apply(self) -> None:
        if self.viewer is None:
            return
        try:
            xyz, rpy = self._values()
            delta = grasp_delta_from_values(xyz, rpy)
            save_grasp_delta(CONFIG_PATH, xyz, rpy)
            self.viewer.set_grasp_delta(delta)
            self.status_var.set("抓取偏移已应用并保存；仅影响三维参考坐标系。")
        except Exception as exc:
            self.status_var.set(f"参数未应用：{exc}")

    def reset(self) -> None:
        for var, value in zip(self.xyz_vars, DEFAULT_XYZ_MM):
            var.set(f"{value:.2f}")
        for var, value in zip(self.rpy_vars, DEFAULT_RPY_DEG):
            var.set(f"{value:.2f}")
        self.apply()
