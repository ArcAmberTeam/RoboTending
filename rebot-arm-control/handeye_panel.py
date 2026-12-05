"""Hand-eye sample capture panel; it never commands robot or camera motion."""
from __future__ import annotations

import tkinter as tk
from tkinter import messagebox, ttk

from camera_calibration import (
    MIN_COMBINED_SAMPLES,
    REPORT_PATH,
    RobotModel,
    calibrate_from_samples,
    load_camera_calibration,
    load_handeye_samples,
    make_raw_sample,
    save_camera_calibration,
    save_handeye_samples,
    save_json_atomic,
)
from visual_servo import TagMeasurement


class HandeyeCalibrationPanel(ttk.Frame):
    def __init__(self, parent, app) -> None:
        super().__init__(parent, padding=12)
        self.app = app
        self.columnconfigure(0, weight=1)
        ttk.Label(self, text="夹爪相机手眼标定", style="Section.TLabel").grid(
            row=0, column=0, sticky="w", pady=(0, 8)
        )
        ttk.Label(
            self,
            text=(
                "固定 AprilTag，不再移动它。用现有遥操作缓慢改变整条机械臂的臂形，"
                "静止后逐点采集。建议 12–20 个样本，覆盖不同肩肘姿态、腕部旋转、"
                "距离和画面位置。采样与求解均不会命令机械臂运动。"
            ),
            wraplength=350, justify="left", style="Muted.TLabel",
        ).grid(row=1, column=0, sticky="ew", pady=(0, 10))
        ttk.Label(
            self,
            text=(
                "使用同一个已知边长的 Tag 联合估计内参和安装外参。"
                "四点 Tag 标定适合当前跟随验证；精密对接前仍建议用棋盘格复核内参。"
            ),
            wraplength=350, justify="left", foreground="#9A3412",
            background="#FFF7ED", padding=8,
        ).grid(row=2, column=0, sticky="ew", pady=(0, 10))
        self.status_var = tk.StringVar()
        ttk.Label(
            self, textvariable=self.status_var, wraplength=350, justify="left",
            style="Value.TLabel",
        ).grid(row=3, column=0, sticky="ew", pady=(0, 10))
        self.capture_button = ttk.Button(
            self, text="采集当前静止臂形", command=self.capture,
            style="Accent.TButton",
        )
        self.capture_button.grid(row=4, column=0, sticky="ew", pady=4)
        self.solve_button = ttk.Button(
            self, text=f"求解标定（至少 {MIN_COMBINED_SAMPLES} 点）", command=self.solve,
        )
        self.solve_button.grid(row=5, column=0, sticky="ew", pady=4)
        self.clear_button = ttk.Button(self, text="清空样本（保留已有标定）", command=self.clear)
        self.clear_button.grid(row=6, column=0, sticky="ew", pady=4)
        self.metrics_var = tk.StringVar(value="尚未求解。残差不合格时不会覆盖已有标定。")
        ttk.Label(
            self, textvariable=self.metrics_var, wraplength=350, justify="left",
            style="Muted.TLabel",
        ).grid(row=7, column=0, sticky="ew", pady=(8, 0))
        try:
            self.app.handeye_samples = load_handeye_samples()
        except Exception as exc:
            self.app.handeye_samples = []
            self.metrics_var.set(f"样本读取失败：{exc}")
        self.refresh()

    def refresh(self) -> None:
        count = len(self.app.handeye_samples)
        try:
            calibration = load_camera_calibration()
            if calibration is None:
                state = "尚无有效相机标定"
            elif calibration.validated:
                state = f"已有验证通过的标定（{calibration.method}）"
            else:
                state = "已有标定报告，但残差未通过"
        except Exception as exc:
            state = f"标定文件异常：{exc}"
        self.status_var.set(f"已采集 {count} / 建议至少 {MIN_COMBINED_SAMPLES} 点\n{state}")
        self.solve_button.configure(
            state="normal" if count >= MIN_COMBINED_SAMPLES else "disabled"
        )

    def capture(self) -> None:
        try:
            validator = getattr(self.app, "validate_handeye_capture", None)
            if validator is not None:
                validator()
            if self.app.state not in {"connected", "teleop"}:
                raise ValueError("请先连接设备；可在待机或遥操作中静止采样")
            if not self.app._camera_target_fresh():
                raise ValueError("没有匹配且实时的目标 AprilTag")
            if self.app.follower_motion_deg is None:
                raise ValueError("等待至少两帧关节反馈后再采样")
            if self.app.follower_motion_deg > 0.15:
                raise ValueError(
                    f"机械臂仍在运动（相邻反馈最大变化 {self.app.follower_motion_deg:.3f}°），请静止后再采样"
                )
            measurement = TagMeasurement.from_dict(self.app.camera_target)
            sample = make_raw_sample(
                self.app.latest_follower, measurement, float(self.app.servo_tag_size_var.get())
            )
            samples = load_handeye_samples() + [sample]
            save_handeye_samples(samples)
            self.app.handeye_samples = samples
            count = len(self.app.handeye_samples)
            self.metrics_var.set(f"样本 {count} 已保存。请换一个新臂形，静止后再采集下一点。")
            self.app._auto_log(f"手眼标定样本 {count} 已保存；未发送任何运动。")
            self.refresh()
        except Exception as exc:
            self.metrics_var.set(f"采样失败：{exc}")
            self.app._auto_log(f"手眼标定采样失败：{exc}")

    def solve(self) -> None:
        try:
            samples = load_handeye_samples()
            calibration = calibrate_from_samples(samples, RobotModel())
            metrics = calibration.metrics
            text = (
                f"重投影 {metrics['handeye_reprojection_rmse_px']:.3f} px；"
                f"固定 Tag 位置 {metrics['tag_base_translation_rms_mm']:.3f} mm / "
                f"{metrics['tag_base_rotation_rms_deg']:.3f}°；"
                f"AX=XB {metrics['ax_xb_translation_rms_mm']:.3f} mm / "
                f"{metrics['ax_xb_rotation_rms_deg']:.3f}°。"
            )
            save_json_atomic(REPORT_PATH, calibration.to_dict())
            if not calibration.validated:
                self.metrics_var.set("残差未通过，未覆盖正式标定。" + text)
                self.app._auto_log("手眼标定残差未通过；仅保存报告，未替换正式配置。")
                return
            save_camera_calibration(calibration)
            self.app.controller.send("reload_camera_calibration")
            self.app.handeye_samples = samples
            self.metrics_var.set("标定已验证并保存。" + text + " 下一步仅做固定 Tag 稳定性检查。")
            self.app._auto_log("手眼标定已保存并清除控制器缓存；" + text)
            self.refresh()
        except Exception as exc:
            self.metrics_var.set(f"求解失败：{exc}")
            self.app._auto_log(f"手眼标定求解失败：{exc}")

    def clear(self) -> None:
        if not messagebox.askyesno(
            "清空手眼样本", "只删除已采集样本，保留现有正式标定。是否继续？"
        ):
            return
        try:
            save_handeye_samples([])
            self.app.handeye_samples = []
            self.metrics_var.set("样本已清空；已有正式标定未修改。")
            self.refresh()
        except Exception as exc:
            self.metrics_var.set(f"清空失败：{exc}")
