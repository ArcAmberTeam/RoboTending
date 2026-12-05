#!/usr/bin/env python3
"""Dedicated hand-eye acquisition desktop, sharing the proven device lifecycle.

No automatic trajectory generation. The operator positions with the leader,
then captures a static sample. Both desktop entry points are mutually exclusive.
"""
from __future__ import annotations

import argparse
import time
import tkinter as tk
from collections import deque
from tkinter import filedialog, messagebox, scrolledtext, ttk

from app import RebotApp
from application_lock import ApplicationLock
from camera_calibration import load_handeye_samples, save_handeye_samples
from collection_quality import validate_static_capture
from handeye_panel import HandeyeCalibrationPanel
from visual_servo import ServoConfig


class CollectionApp(RebotApp):
    def __init__(self, root, smoke_test=False):
        self.capture_history = deque(maxlen=40)
        super().__init__(root, smoke_test=smoke_test)

    def _configure_window(self):
        super()._configure_window()
        self.root.title("机械臂手眼标定数据采集")

    def _build_ui(self):
        super()._build_ui()
        self.main_notebook.tab(0, text="1 设备与摆位")
        self.main_notebook.tab(1, text="2 采集与标定")
        self.main_notebook.select(1)
        header = self.root.winfo_children()[0]
        labels = [child for child in header.winfo_children() if isinstance(child, ttk.Label)]
        labels[0].configure(text="机械臂手眼标定数据采集")
        labels[1].configure(text="固定 50 mm 标签 → 遥操作摆位 → 静止采集 → 求解标定")

    def _build_automation(self, parent):
        parent.columnconfigure(1, weight=1)
        parent.rowconfigure(0, weight=1)
        left = ttk.Frame(parent)
        left.grid(row=0, column=0, sticky="ns", padx=(0, 12))
        settings = ttk.LabelFrame(left, text="相机与固定标签", padding=12)
        settings.pack(fill="x")
        self.auto_tag_var = tk.StringVar(value="0")
        self.camera_device_var = tk.StringVar(value="/dev/video0")
        self.tag_family_var = tk.StringVar(value="AprilTag 25h9（当前标签）")
        self.servo_tag_size_var = tk.DoubleVar(value=50.0)
        self.auto_track_status_var = tk.StringVar()
        fields = [
            ("相机节点", ttk.Entry(settings, textvariable=self.camera_device_var, width=25)),
            ("目标 ID", ttk.Entry(settings, textvariable=self.auto_tag_var, width=25)),
            ("编码家族", ttk.Combobox(settings, textvariable=self.tag_family_var, width=23,
                values=("AprilTag 25h9（当前标签）", "AprilTag 36h11（默认）"), state="readonly")),
            ("黑色编码边长 mm", ttk.Entry(settings, textvariable=self.servo_tag_size_var, width=25)),
        ]
        for row, (label, field) in enumerate(fields):
            ttk.Label(settings, text=label).grid(row=row, column=0, sticky="w", pady=4)
            field.grid(row=row, column=1, sticky="ew", padx=(10, 0))
        self.camera_open_button = ttk.Button(settings, text="打开相机", command=self.open_camera)
        self.camera_open_button.grid(row=4, column=0, sticky="ew", pady=(8, 0))
        self.camera_close_button = ttk.Button(settings, text="关闭相机", command=self.close_camera, state="disabled")
        self.camera_close_button.grid(row=4, column=1, sticky="ew", pady=(8, 0))
        ttk.Label(settings, text="修改 ID 或家族后，请关闭并重新打开相机。",
                  wraplength=365).grid(row=5, column=0, columnspan=2, pady=(8, 0))
        self.handeye_panel = HandeyeCalibrationPanel(left, self)
        self.handeye_panel.solve_button.configure(command=self.solve_calibration)
        ttk.Button(self.handeye_panel, text="导出样本副本", command=self.export_samples).grid(row=8, column=0, sticky="ew", pady=(8, 0))
        self.handeye_panel.pack(fill="both", expand=True, pady=(8, 0))
        right = ttk.Frame(parent)
        right.grid(row=0, column=1, sticky="nsew")
        right.columnconfigure(0, weight=1)
        right.rowconfigure(1, weight=1)
        ttk.Label(right, text="先在“设备与摆位”页连接并遥操作；保持 Leader 不动至少 1 秒，再采集。\n"
                  "注意：停止遥操作会回零。采样时只需保持 Leader 不动，无需按停止按钮。\n"
                  "覆盖肩肘臂形、多个腕部旋转方向、距离和画面位置。采集按钮不驱动机械臂。",
                  wraplength=730, justify="left").grid(row=0, column=0, sticky="ew", pady=(0, 10))
        self.camera_preview = tk.Label(right, text="相机尚未打开", bg="#0B1220", fg="white")
        self.camera_preview.grid(row=1, column=0, sticky="nsew")
        self.camera_status_var = tk.StringVar(value="相机未打开")
        self.camera_ids_var = tk.StringVar(value="检测 ID：—")
        for row, var in ((2, self.camera_status_var), (3, self.camera_ids_var)):
            ttk.Label(right, textvariable=var, wraplength=730).grid(row=row, column=0, sticky="ew", pady=4)
        self.auto_log = scrolledtext.ScrolledText(right, height=6, width=60, wrap="word", state="disabled")
        self.auto_log.grid(row=4, column=0, sticky="ew", pady=(8, 0))

    def _update_auto_start_state(self):
        # Acquisition has no visual-motion controls.
        pass

    def _get_servo_config(self):
        return ServoConfig.from_dict({"tag_size_mm": self.servo_tag_size_var.get()})

    def _camera_target_fresh(self):
        target = self.camera_target
        try:
            return bool(self.camera_stream and self.camera_stream.running and target
                and target["id"] == int(self.auto_tag_var.get())
                and target.get("family") == self._tag_family_key()
                and 0 <= time.monotonic() - float(target["timestamp"]) <= 0.65)
        except (TypeError, ValueError, KeyError):
            return False

    def solve_calibration(self):
        if self.state != "disconnected":
            self.handeye_panel.metrics_var.set("采集完成后，请在设备页正常回零并断开，再求解标定。求解期间界面可能短暂等待。")
            return
        self.handeye_panel.solve()

    def export_samples(self):
        path = filedialog.asksaveasfilename(parent=self.root, title="导出手眼样本副本", initialfile="handeye_samples_backup.json", defaultextension=".json", filetypes=[("JSON", "*.json")])
        if path:
            try:
                save_handeye_samples(load_handeye_samples(), path)
                self.handeye_panel.metrics_var.set(f"样本副本已保存：{path}")
            except Exception as exc:
                messagebox.showerror("导出失败", str(exc), parent=self.root)

    def on_auto_track_start(self):
        raise RuntimeError("采集程序不支持自动跟随")

    def _update_telemetry(self, event):
        super()._update_telemetry(event)
        stamp = event.get("observation_monotonic")
        if self.latest_follower and isinstance(stamp, (int, float)):
            self.capture_history.append((stamp, dict(self.latest_follower)))
        else:
            self.capture_history.clear()

    def _set_ui_state(self, state, message=""):
        if state != self.state:
            self.capture_history.clear()
        super()._set_ui_state(state, message)

    def validate_handeye_capture(self):
        if self.state not in {"connected", "teleop"}:
            raise ValueError("请先连接设备，再进行静止采集")
        samples = load_handeye_samples()
        measurement = self.camera_target or {}
        if measurement.get("family") != self._tag_family_key() or measurement.get("id") != int(self.auto_tag_var.get()):
            raise ValueError("标签设置已改变或没有匹配目标，请重新打开相机")
        for sample in samples:
            old = sample["measurement"]
            if any(old.get(key) != measurement.get(key) for key in ("id", "family", "image_width", "image_height")) or abs(sample["tag_size_mm"] - self.servo_tag_size_var.get()) > 0.001:
                raise ValueError("本组样本的标签、边长和分辨率必须一致；更换标签前请备份并清空旧样本")
        validate_static_capture(self.capture_history, measurement.get("timestamp", 0), time.monotonic(), samples)


def main():
    parser = argparse.ArgumentParser(description="手眼标定数据采集")
    parser.add_argument("--smoke-test", action="store_true")
    args = parser.parse_args()
    root = tk.Tk()
    root.withdraw()
    try:
        with ApplicationLock():
            root.deiconify()
            CollectionApp(root, smoke_test=args.smoke_test)
            root.mainloop()
    except RuntimeError as exc:
        messagebox.showerror("采集程序无法启动", str(exc), parent=root)
        root.destroy()


if __name__ == "__main__":
    main()
