#!/usr/bin/env python3
"""Native Tk desktop UI for B601-DM / reBot 102 teleoperation."""

from __future__ import annotations

import argparse
import io
import logging
import os
import queue
import time
import tkinter as tk
from datetime import datetime
from logging.handlers import RotatingFileHandler
from pathlib import Path
from tkinter import font as tkfont
from tkinter import messagebox, scrolledtext, ttk

from camera_overlay import CameraPreview, format_overlay
from controller import (
    DEFAULT_CENTER_SPEED, JOINTS, MAX_CENTER_SPEED, MIN_CENTER_SPEED, VISION_TIMEOUT_S,
    ArmController,
)
from tag_families import TAG_FAMILY_MAX_IDS
from telemetry_server import ReadOnlyTelemetryServer, TelemetryHub
from visual_servo import MAX_APPROACH_SPEED_DEG_S, MIN_APPROACH_TARGET_MM, SERVO_JOINTS


APRILTAG_LOG = logging.getLogger("rebot.apriltag")
APRILTAG_LOG.propagate = False
CENTER_AXIS_LABELS = {"双轴交替": "both", "仅水平": "horizontal", "仅垂直": "vertical"}
CENTER_JOINT_ORDERS = {
    "水平偏航 / 垂直俯仰": ("wrist_yaw", "wrist_flex"),
    "水平俯仰 / 垂直偏航": ("wrist_flex", "wrist_yaw"),
}
CENTER_AXIS_SIGNS = {"正向": 1, "反向": -1}


JOINT_NAMES = {
    "shoulder_pan": "肩部旋转",
    "shoulder_lift": "肩部俯仰",
    "elbow_flex": "肘部",
    "wrist_flex": "腕部俯仰",
    "wrist_yaw": "腕部偏航",
    "wrist_roll": "腕部旋转",
    "gripper": "夹爪",
}
DIRECTIONS = {
    "shoulder_pan": -1.0,
    "shoulder_lift": -1.0,
    "elbow_flex": 1.0,
    "wrist_flex": 1.0,
    "wrist_yaw": 1.0,
    "wrist_roll": -1.0,
    "gripper": -6.0,
}
STATE_TEXT = {
    "disconnected": "设备未连接",
    "connecting": "正在连接设备",
    "connected": "已连接 · 待机",
    "teleop": "遥操作运行中",
    "auto_track": "AprilTag 视觉跟随中",
    "overload": "过载锁定 · 等待确认回零",
    "homing": "正在回零／断开",
    "calibrating": "零位校准中",
    "error": "异常 · 已停止",
}
STATE_COLORS = {
    "disconnected": "#64748B",
    "connecting": "#D97706",
    "connected": "#15803D",
    "teleop": "#0369A1",
    "auto_track": "#7C3AED",
    "overload": "#B91C1C",
    "homing": "#D97706",
    "calibrating": "#7C3AED",
    "error": "#B91C1C",
}


class QueueLogHandler(logging.Handler):
    """Routes plug-in logs to the UI and coalesces repetitive clamp warnings."""

    def __init__(self, events: queue.Queue) -> None:
        super().__init__()
        self.events = events
        self.clamp_count = 0

    def emit(self, record: logging.LogRecord) -> None:
        try:
            message = record.getMessage()
            if "Relative goal position magnitude had to be clamped" in message:
                self.clamp_count += 1
                if self.clamp_count != 1 and self.clamp_count % 100 != 0:
                    return
                message = f"单步限幅保护运行中（累计 {self.clamp_count} 次）"
            else:
                message = self.format(record)
            self.events.put({"type": "log", "level": record.levelname, "message": message})
        except Exception:
            self.handleError(record)


class CalibrationDialog:
    def __init__(self, app: "RebotApp") -> None:
        self.app = app
        self.window = tk.Toplevel(app.root)
        self.window.title("重新设置零位")
        self.window.geometry("560x410")
        self.window.resizable(False, False)
        self.window.transient(app.root)
        self.window.configure(bg="#F1F5F9")
        self.window.protocol("WM_DELETE_WINDOW", self.cancel)
        self.active = False

        outer = ttk.Frame(self.window, padding=22)
        outer.pack(fill="both", expand=True)
        ttk.Label(outer, text="零位校准向导", style="Section.TLabel").pack(anchor="w")
        ttk.Label(
            outer,
            text="此功能会覆盖所选设备的零位校准；仅自动回零时请关闭本窗口。",
            style="Muted.TLabel",
            wraplength=500,
        ).pack(anchor="w", pady=(4, 18))

        choice = ttk.Frame(outer)
        choice.pack(fill="x")
        ttk.Label(choice, text="校准设备").pack(side="left")
        self.device_var = tk.StringVar(value="follower")
        self.device_combo = ttk.Combobox(
            choice,
            state="readonly",
            width=30,
            textvariable=self.device_var,
            values=("follower", "leader"),
        )
        self.device_combo.pack(side="right")
        self.device_combo.current(0)

        self.instructions = tk.Text(
            outer,
            height=10,
            wrap="word",
            relief="flat",
            bg="#FFFFFF",
            fg="#1E293B",
            padx=14,
            pady=12,
        )
        self.instructions.pack(fill="both", expand=True, pady=18)
        self.instructions.insert(
            "1.0",
            "1. 确认周围无障碍，设备可以安全失能。\n\n"
            "2. 点击“进入手动摆位”。\n\n"
            "3. 将机械臂摆到所需零位并闭合夹爪，再保存新零位。\n\n"
            "取消不会修改原校准文件。",
        )
        self.instructions.configure(state="disabled")

        buttons = ttk.Frame(outer)
        buttons.pack(fill="x")
        self.cancel_button = ttk.Button(buttons, text="取消", command=self.cancel)
        self.cancel_button.pack(side="left")
        self.apply_button = ttk.Button(
            buttons, text="将当前位置保存为零位", command=self.apply, state="disabled"
        )
        self.apply_button.pack(side="right")
        self.prepare_button = ttk.Button(
            buttons, text="进入手动摆位", command=self.prepare, style="Accent.TButton"
        )
        self.prepare_button.pack(side="right", padx=(0, 8))
        self.window.grab_set()

    def _set_instructions(self, text: str) -> None:
        self.instructions.configure(state="normal")
        self.instructions.delete("1.0", "end")
        self.instructions.insert("1.0", text)
        self.instructions.configure(state="disabled")

    def prepare(self) -> None:
        if not messagebox.askokcancel(
            "确认进入校准",
            "进入后请按提示手动摆臂。保存时会覆盖对应零位校准。\n\n"
            "确认底座固定、周围无障碍，并且可以随时切断 24 V。",
            parent=self.window,
        ):
            return
        self.active = True
        self.prepare_button.configure(state="disabled")
        self.device_combo.configure(state="disabled")
        self._set_instructions("正在连接校准设备，请稍候……")
        self.app.controller.send(
            "calibrate", kind=self.device_var.get(), ports=self.app.get_ports()
        )

    def apply(self) -> None:
        if not messagebox.askyesno(
            "确认覆盖零位",
            "确定把当前实际姿态保存为新的零位吗？\n\n"
            "Follower 必须同时处于所需臂姿和夹爪闭合位置。",
            parent=self.window,
        ):
            return
        self.apply_button.configure(state="disabled")
        self.cancel_button.configure(state="disabled")
        self.app.controller.send("calibration_apply")

    def cancel(self) -> None:
        if self.active:
            self.app.controller.send("calibration_cancel")
        self.close()

    def close(self) -> None:
        if self.window.winfo_exists():
            try:
                self.window.grab_release()
            except tk.TclError:
                pass
            self.window.destroy()
        if self.app.calibration_dialog is self:
            self.app.calibration_dialog = None

    def handle(self, event: dict) -> None:
        event_type = event["type"]
        if event_type == "calibration_ready":
            kind = event["kind"]
            device_text = "Follower（B601-DM）" if kind == "follower" else "Leader（reBot 102）"
            self._set_instructions(
                f"{device_text} 已进入手动摆位状态。\n\n"
                "现在将机械臂摆到所需零位，并闭合夹爪。\n\n"
                "摆好后点击“将当前位置保存为零位”。保存前请勿点击开始遥操作。"
            )
            self.apply_button.configure(state="normal")
        elif event_type == "calibration_progress":
            self._set_instructions(event["message"] + "，请勿移动设备。")
        elif event_type == "calibration_done":
            if event.get("ok"):
                messagebox.showinfo("校准完成", event["message"], parent=self.window)
            elif not event.get("cancelled"):
                messagebox.showerror("校准失败", event["message"], parent=self.window)
            self.close()


class RebotApp:
    def __init__(self, root: tk.Tk, smoke_test: bool = False) -> None:
        self.root = root
        self.smoke_test = smoke_test
        self.events: queue.Queue = queue.Queue()
        self.controller = ArmController(self.events)
        self.state = "disconnected"
        self.safety_acknowledged = False
        self.closing = False
        self.calibration_dialog: CalibrationDialog | None = None
        self.camera_stream = None
        self.camera_photo = None
        self.camera_state = "stopped"
        self.camera_detected_ids: list[int] = []
        self.camera_tags: list[dict] = []
        self.camera_target: dict | None = None
        self.camera_last_frame_at = 0.0
        self.camera_last_preview_at = 0.0
        self.latest_follower: dict[str, float] = {}
        self.follower_motion_deg: float | None = None
        self.handeye_samples: list[dict] = []
        self.auto_last_phase = ""
        self.auto_stop_notice = ""
        self.camera_motion_status: dict | None = None

        self._configure_window()
        self._configure_styles()
        self._build_ui()
        self._build_logging()
        self.telemetry_hub = TelemetryHub()
        self.telemetry_server = ReadOnlyTelemetryServer(self.telemetry_hub)
        self.controller.start()
        if not self.telemetry_server.start():
            self._append_log(f"只读遥测服务未启动：{self.telemetry_server.error}", "WARNING")
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.after(50, self._process_events)
        self.root.after(30, self._poll_camera)
        self._set_ui_state("disconnected")
        if smoke_test:
            self.root.after(6000, self.on_close)

    def _configure_window(self) -> None:
        self.root.title("玄珀智能Arcanyx 机械臂控制台")
        self.root.geometry("1360x900")
        self.root.minsize(1200, 820)
        self.root.configure(bg="#EAF0F6")

    def _configure_styles(self) -> None:
        style = ttk.Style(self.root)
        style.theme_use("clam")
        families = set(tkfont.families(self.root))
        # Conda Tk on this Jetson uses X11 core fonts rather than fontconfig.
        # Prefer a genuinely available CJK family instead of falling back to
        # the built-in "fixed" font, which is not a reliable Chinese UI font.
        family = next(
            (
                candidate
                for candidate in ("Noto Sans CJK SC", "song ti", "fangsong ti", "mincho", "DejaVu Sans")
                if candidate in families
            ),
            "Helvetica",
        )
        for name in ("TkDefaultFont", "TkTextFont", "TkMenuFont"): 
            tkfont.nametofont(name).configure(family=family, size=10)

        style.configure(".", background="#F8FAFC", foreground="#172033")
        style.configure("TFrame", background="#F8FAFC")
        style.configure("Header.TFrame", background="#102A43")
        style.configure("TLabel", background="#F8FAFC", foreground="#172033")
        style.configure("Muted.TLabel", foreground="#64748B")
        style.configure("Section.TLabel", font=(family, 12, "bold"), foreground="#0F2B46")
        style.configure("Header.TLabel", background="#102A43", foreground="#FFFFFF", font=(family, 20, "bold"))
        style.configure("HeaderSub.TLabel", background="#102A43", foreground="#BFD7EA", font=(family, 10))
        style.configure("HeaderStatus.TLabel", background="#102A43", foreground="#FFFFFF", font=(family, 11, "bold"))
        style.configure("TLabelframe", background="#F8FAFC", bordercolor="#D5DEE8")
        style.configure("TLabelframe.Label", background="#F8FAFC", foreground="#0F2B46", font=(family, 11, "bold"))
        style.configure("TButton", padding=(12, 7), borderwidth=0)
        style.configure("Accent.TButton", background="#0E7490", foreground="#FFFFFF")
        style.map("Accent.TButton", background=[("active", "#155E75"), ("disabled", "#CBD5E1")])
        style.configure("Stop.TButton", background="#B45309", foreground="#FFFFFF")
        style.map("Stop.TButton", background=[("active", "#92400E"), ("disabled", "#CBD5E1")])
        style.configure("Emergency.TButton", background="#B91C1C", foreground="#FFFFFF", font=(family, 11, "bold"))
        style.map("Emergency.TButton", background=[("active", "#991B1B"), ("disabled", "#CBD5E1")])
        style.configure("Treeview", rowheight=30, background="#FFFFFF", fieldbackground="#FFFFFF")
        style.configure("Treeview.Heading", font=(family, 10, "bold"), padding=6)
        style.configure("Value.TLabel", foreground="#0E7490", font=(family, 11, "bold"))

    def _build_logging(self) -> None:
        self.log_handler = QueueLogHandler(self.events)
        self.log_handler.setFormatter(logging.Formatter("%(name)s: %(message)s"))
        logger = logging.getLogger()
        logger.setLevel(logging.INFO)
        logger.addHandler(self.log_handler)

    def _build_ui(self) -> None:
        header = ttk.Frame(self.root, style="Header.TFrame", padding=(24, 16))
        header.pack(fill="x")
        header.configure(style="Header.TFrame")
        ttk.Label(header, text="玄珀智能Arcanyx 机械臂控制台", style="Header.TLabel").pack(anchor="w")
        ttk.Label(
            header,
            text="reBot Arm 102 Leader  ×  B601-DM Follower",
            style="HeaderSub.TLabel",
        ).pack(anchor="w", pady=(2, 0))
        self.status_var = tk.StringVar(value="设备未连接")
        self.status_label = ttk.Label(header, textvariable=self.status_var, style="HeaderStatus.TLabel")
        self.status_label.place(relx=1.0, rely=0.5, anchor="e", x=-24)

        self.main_notebook = ttk.Notebook(self.root)
        self.main_notebook.pack(fill="both", expand=True)
        body = ttk.Frame(self.main_notebook, padding=16)
        auto_page = ttk.Frame(self.main_notebook, padding=16)
        self.main_notebook.add(body, text="手动遥操作")
        self.main_notebook.add(auto_page, text="AprilTag 对中")
        body.columnconfigure(1, weight=1)
        body.rowconfigure(0, weight=1)

        left = ttk.Frame(body)
        left.grid(row=0, column=0, sticky="ns", padx=(0, 14))
        left.rowconfigure(0, weight=1)
        left.columnconfigure(0, weight=1)
        self.left_canvas = tk.Canvas(
            left,
            width=410,
            bg="#F8FAFC",
            bd=0,
            highlightthickness=0,
            yscrollincrement=24,
        )
        left_scrollbar = ttk.Scrollbar(left, orient="vertical", command=self.left_canvas.yview)
        self.left_canvas.grid(row=0, column=0, sticky="nsew", padx=(0, 6))
        left_scrollbar.grid(row=0, column=1, sticky="ns")
        self.left_canvas.configure(yscrollcommand=left_scrollbar.set)
        left_content = ttk.Frame(self.left_canvas)
        self.left_window = self.left_canvas.create_window(
            (0, 0), window=left_content, anchor="nw"
        )
        left_content.bind("<Configure>", self._on_left_content_configure)
        self.left_canvas.bind("<Configure>", self._on_left_canvas_configure)

        right = ttk.Frame(body)
        right.grid(row=0, column=1, sticky="nsew")
        right.rowconfigure(1, weight=1)
        right.columnconfigure(0, weight=1)

        self._build_devices(left_content)
        self._build_parameters(left_content)
        self._build_operations(left_content)
        self._bind_left_scroll(self.left_canvas)
        self._build_telemetry(right)
        self.viewer = None
        self._build_viewer(right)
        self._build_log(right)
        self._build_automation(auto_page)

        safety = tk.Label(
            self.root,
            text="安全提示：启动前固定底座并清空工作区。软件失能不能替代硬件急停；失控时立即切断 Follower 的 24 V，勿用手阻挡。",
            bg="#FFF1F2",
            fg="#9F1239",
            anchor="w",
            padx=16,
            pady=9,
        )
        safety.pack(fill="x", side="bottom")

    def _build_automation(self, parent: ttk.Frame) -> None:
        parent.columnconfigure(1, weight=1)
        parent.rowconfigure(0, weight=1)
        settings = ttk.LabelFrame(parent, text="  AprilTag 对中  ", padding=12)
        settings.grid(row=0, column=0, sticky="ns", padx=(0, 14))
        settings.columnconfigure(1, weight=1)
        self.camera_device_var = tk.StringVar(value="/dev/video0")
        self.tag_family_var = tk.StringVar(value="AprilTag 25h9")
        self.auto_tag_var = tk.StringVar(value="0")
        self.tag_family_combo = ttk.Combobox(
            settings, textvariable=self.tag_family_var,
            values=("AprilTag 25h9", "AprilTag 36h11"), state="readonly", width=13,
        )
        fields = (
            ("相机设备", ttk.Combobox(settings, textvariable=self.camera_device_var,
                                      values=("/dev/video0", "/dev/video1"), width=13)),
            ("标签家族", self.tag_family_combo),
            ("目标 ID", ttk.Spinbox(settings, from_=0, to=586, textvariable=self.auto_tag_var, width=13)),
        )
        for row, (label, widget) in enumerate(fields):
            ttk.Label(settings, text=label).grid(row=row, column=0, sticky="w", pady=5)
            widget.grid(row=row, column=1, sticky="ew", padx=(12, 0), pady=5)
        self.tag_family_combo.bind("<<ComboboxSelected>>", self.on_tag_family_change)
        self.auto_tag_var.trace_add("write", self._on_target_id_change)
        axis_settings = ttk.Frame(settings)
        axis_settings.grid(row=3, column=0, columnspan=2, sticky="ew")
        axis_settings.columnconfigure(1, weight=1)
        self.center_axes_var = tk.StringVar(value="双轴交替")
        self.center_joint_order_var = tk.StringVar(value="水平偏航 / 垂直俯仰")
        self.center_horizontal_sign_var = tk.StringVar(value="正向")
        self.center_vertical_sign_var = tk.StringVar(value="正向")
        self.center_axis_controls = []
        for row, (label, variable, choices) in enumerate((
            ("调整轴", self.center_axes_var, CENTER_AXIS_LABELS),
            ("关节对应", self.center_joint_order_var, CENTER_JOINT_ORDERS),
            ("水平方向", self.center_horizontal_sign_var, CENTER_AXIS_SIGNS),
            ("垂直方向", self.center_vertical_sign_var, CENTER_AXIS_SIGNS),
        )):
            ttk.Label(axis_settings, text=label).grid(row=row, column=0, sticky="w", pady=3)
            choice = ttk.Combobox(
                axis_settings, textvariable=variable, values=tuple(choices), state="readonly", width=19,
            )
            choice.grid(row=row, column=1, sticky="ew", padx=(12, 0), pady=3)
            self.center_axis_controls.append(choice)
        self.approach_var = tk.BooleanVar(value=False)
        self.approach_toggle = ttk.Checkbutton(
            axis_settings, text="六轴整臂 IK 跟踪", variable=self.approach_var,
            command=self._update_auto_start_state,
        )
        self.approach_toggle.grid(row=4, column=0, columnspan=2, sticky="w", pady=(6, 1))
        self.approach_tag_size_var = tk.StringVar(value="50")
        self.approach_target_var = tk.StringVar(value="250")
        self.approach_fields = []
        for row, (label, variable) in enumerate((
            ("Tag 黑框边长 (mm)", self.approach_tag_size_var),
            ("镜头距 Tag (mm)", self.approach_target_var),
        ), 5):
            ttk.Label(axis_settings, text=label).grid(row=row, column=0, sticky="w", pady=2)
            entry = ttk.Entry(axis_settings, textvariable=variable, width=10, state="disabled")
            entry.grid(row=row, column=1, sticky="ew", padx=(12, 0), pady=2)
            self.approach_fields.append(entry)
        ttk.Label(
            settings, wraplength=300, justify="left", style="Muted.TLabel",
            text="先单独校验水平和垂直。若所选轴的像素偏差变大，停止后切换该轴方向。"
                 "若主要改变了另一轴，交换关节对应。",
        ).grid(row=4, column=0, columnspan=2, sticky="w", pady=(3, 8))
        self.center_speed_var = tk.DoubleVar(value=DEFAULT_CENTER_SPEED)
        self.center_speed_label = tk.StringVar(value=f"{DEFAULT_CENTER_SPEED:.1f} °/s")
        ttk.Label(settings, text="追踪速度").grid(row=5, column=0, sticky="w")
        ttk.Label(settings, textvariable=self.center_speed_label, style="Value.TLabel").grid(
            row=5, column=1, sticky="e",
        )
        self.center_speed_scale = ttk.Scale(
            settings, from_=MIN_CENTER_SPEED, to=MAX_CENTER_SPEED,
            variable=self.center_speed_var, command=self._on_center_speed_change,
        )
        self.center_speed_scale.grid(row=6, column=0, columnspan=2, sticky="ew", pady=(2, 9))
        self.camera_open_button = ttk.Button(settings, text="打开相机并识别", command=self.open_camera)
        self.camera_open_button.grid(row=7, column=0, sticky="ew", padx=(0, 4))
        self.camera_close_button = ttk.Button(settings, text="关闭相机", command=self.close_camera, state="disabled")
        self.camera_close_button.grid(row=7, column=1, sticky="ew", padx=(4, 0))
        self.auto_track_start_button = ttk.Button(
            settings, text="启动 IK 对中", command=self.on_auto_track_start, style="Accent.TButton", state="disabled",
        )
        self.auto_track_start_button.grid(row=8, column=0, columnspan=2, sticky="ew", pady=(12, 4))
        self.auto_track_stop_button = ttk.Button(
            settings, text="停止对中并保持", command=self.on_auto_track_stop, style="Stop.TButton", state="disabled",
        )
        self.auto_track_stop_button.grid(row=9, column=0, columnspan=2, sticky="ew")
        self.auto_track_status_var = tk.StringVar(value="连接机械臂后可启动单轴对中并等待标签。")
        ttk.Label(
            settings, textvariable=self.auto_track_status_var, style="Muted.TLabel", wraplength=300, justify="left",
        ).grid(row=10, column=0, columnspan=2, sticky="w", pady=(8, 5))
        self.auto_log = scrolledtext.ScrolledText(settings, height=7, width=36, wrap="word", state="disabled")
        self.auto_log.grid(row=11, column=0, columnspan=2, sticky="ew")

        preview = ttk.LabelFrame(parent, text="  相机画面  ", padding=10)
        preview.grid(row=0, column=1, sticky="nsew")
        preview.columnconfigure(0, weight=1)
        preview.rowconfigure(0, weight=1)
        self.camera_preview = CameraPreview(preview)
        self.camera_preview.grid(row=0, column=0, sticky="nsew")
        self.camera_status_var = tk.StringVar(value="相机未打开")
        self.camera_ids_var = tk.StringVar(value="检测 ID：—")
        for row, variable in enumerate((self.camera_status_var, self.camera_ids_var), 1):
            ttk.Label(preview, textvariable=variable, wraplength=660).grid(
                row=row, column=0, sticky="w", pady=(5, 0)
            )

    def _tag_family_key(self) -> str:
        return "25h9" if self.tag_family_var.get().startswith("AprilTag 25h9") else "36h11"

    def _on_center_speed_change(self, _value: str) -> None:
        speed = round(self.center_speed_var.get(), 1)
        label = f"{speed:.1f} °/s"
        if self.center_speed_label.get() == label:
            return
        self.center_speed_label.set(label)
        self.controller.send("center_speed", speed_deg_s=speed)

    def _center_axis_payload(self) -> dict:
        horizontal, vertical = CENTER_JOINT_ORDERS[self.center_joint_order_var.get()]
        return {
            "center_axes": CENTER_AXIS_LABELS[self.center_axes_var.get()],
            "horizontal_joint": horizontal,
            "vertical_joint": vertical,
            "horizontal_sign": CENTER_AXIS_SIGNS[self.center_horizontal_sign_var.get()],
            "vertical_sign": CENTER_AXIS_SIGNS[self.center_vertical_sign_var.get()],
        }

    def on_tag_family_change(self, _event=None) -> None:
        was_open = self.camera_stream is not None
        self.close_camera(log=False)
        try:
            tag_id = int(self.auto_tag_var.get())
        except (TypeError, ValueError):
            tag_id = -1
        if not 0 <= tag_id <= TAG_FAMILY_MAX_IDS[self._tag_family_key()]:
            self.auto_tag_var.set("0")
        if was_open:
            self.open_camera()

    def _on_target_id_change(self, *_args) -> None:
        self.camera_target = None
        self.camera_motion_status = None
        try:
            tag_id = int(self.auto_tag_var.get())
        except (TypeError, ValueError):
            tag_id = None
        if self.camera_stream is not None:
            self.camera_stream.target_id = tag_id
        self.controller.send("auto_stop")
        self._update_auto_start_state()

    def _selected_tag_id(self) -> int:
        family = self._tag_family_key()
        maximum_id = TAG_FAMILY_MAX_IDS[family]
        try:
            tag_id = int(self.auto_tag_var.get())
        except (TypeError, ValueError):
            tag_id = -1
        if not 0 <= tag_id <= maximum_id:
            raise ValueError(f"AprilTag {family} ID 必须在 0–{maximum_id} 之间")
        return tag_id

    def _update_auto_start_state(self) -> None:
        if not hasattr(self, "auto_track_start_button"):
            return
        enabled = self.state == "connected"
        if enabled:
            try:
                self._selected_tag_id()
            except ValueError:
                enabled = False
        self.auto_track_start_button.configure(state="normal" if enabled else "disabled")
        tracking = self.state == "auto_track"
        self.auto_track_stop_button.configure(state="normal" if tracking else "disabled")
        for choice in self.center_axis_controls:
            choice.configure(state="disabled" if tracking else "readonly")
        approach = self.approach_var.get()
        self.approach_toggle.configure(state="disabled" if tracking else "normal")
        for entry in self.approach_fields:
            entry.configure(state="normal" if approach and not tracking else "disabled")
        speed_cap = MAX_APPROACH_SPEED_DEG_S if approach else MAX_CENTER_SPEED
        if float(self.center_speed_scale.cget("to")) != speed_cap:
            self.center_speed_scale.configure(to=speed_cap)
            self.center_speed_scale.set(min(self.center_speed_var.get(), speed_cap))

    def open_camera(self, retry_stream=None) -> None:
        if self.camera_stream is not None and self.camera_stream.running:
            self._auto_log("相机已经打开。")
            return
        try:
            from vision_camera import CameraStream

            if retry_stream is None:
                family = self._tag_family_key()
                target_id = self._selected_tag_id()
                device = self.camera_device_var.get()
            else:
                family, target_id, device = retry_stream.family, retry_stream.target_id, retry_stream.device
            self.close_camera(log=False, stop_tracking=retry_stream is None)
            stream = CameraStream(device, target_id=target_id, family=family)
            self.camera_stream = stream
            self.camera_state = "opening"
            self.camera_open_button.configure(state="disabled")
            self.camera_close_button.configure(state="normal")
            self.camera_status_var.set("正在打开相机……")
            self._clear_camera_preview("正在打开相机……")
            stream.start()
            self._auto_log(f"正在打开 {device}；{family} 目标 ID {target_id}。")
        except Exception as exc:
            self.camera_state = "error"
            self.camera_status_var.set(f"相机启动失败：{exc}")
            self.camera_open_button.configure(state="normal")
            self.camera_close_button.configure(state="disabled")
            self._auto_log(f"相机启动失败：{exc}")

    def close_camera(self, log: bool = True, *, stop_tracking: bool = True) -> None:
        if stop_tracking:
            self.controller.send("auto_stop")
        self.controller.send("vision_target", target=None)
        stream = self.camera_stream
        self.camera_stream = None
        if stream is not None:
            stream.stop()
        self.camera_state = "stopped"
        self.camera_detected_ids = []
        self.camera_tags = []
        self.camera_target = None
        self.camera_last_frame_at = 0.0
        self.camera_photo = None
        self.camera_motion_status = None
        if hasattr(self, "camera_preview"):
            self._clear_camera_preview("相机尚未打开\n绿色标记为当前目标；十字为画面中心")
            self.camera_status_var.set("相机已关闭")
            self.camera_ids_var.set("检测 ID：—")
            self.camera_open_button.configure(state="normal")
            self.camera_close_button.configure(state="disabled")
        self._update_auto_start_state()
        if log:
            self._auto_log("相机已关闭。")

    def _retry_camera(self, failed_stream) -> None:
        # Closing the camera or opening another stream cancels this retry.
        if not self.closing and self.camera_stream is failed_stream:
            if failed_stream.running:
                self.root.after(2000, lambda: self._retry_camera(failed_stream))
            else:
                self.open_camera(retry_stream=failed_stream)

    def _clear_camera_preview(self, text: str) -> None:
        if isinstance(self.camera_preview, CameraPreview):
            self.camera_preview.clear(text)
        else:
            self.camera_preview.configure(image="", text=text)

    def _refresh_camera_overlay(self) -> None:
        try:
            tag_size_mm = float(self.approach_tag_size_var.get())
        except ValueError:
            tag_size_mm = 0.0
        self.camera_preview.show_overlay(format_overlay(
            self.camera_motion_status, self.camera_target, tracking=self.state == "auto_track",
            now=time.monotonic(), max_age=VISION_TIMEOUT_S,
            tag_size_mm=tag_size_mm if 10 <= tag_size_mm <= 300 else None,
        ))

    def _poll_camera(self) -> None:
        stream = self.camera_stream
        if stream is not None:
            try:
                while True:
                    status = stream.statuses.get_nowait()
                    self.camera_state = status["state"]
                    self.camera_status_var.set(status["message"])
                    if status["state"] == "error":
                        self.camera_target = None
                        self.camera_last_frame_at = 0.0
                        self.camera_ids_var.set("检测 ID：—")
                        self.controller.send("vision_target", target=None)
                        self.camera_open_button.configure(state="disabled")
                        self.camera_close_button.configure(state="normal")
                        self._auto_log(status["message"] + "；2 秒后重试。")
                        self.camera_status_var.set(status["message"] + "；2 秒后重试")
                        self.root.after(2000, lambda failed=stream: self._retry_camera(failed))
            except queue.Empty:
                pass

            latest = None
            if self.camera_state != "error":
                try:
                    while True:
                        latest = stream.frames.get_nowait()
                except queue.Empty:
                    pass
            if latest is not None:
                try:
                    # Preview rendering is capped at 15 fps; measurements are
                    # still forwarded for every decoded frame without throttling.
                    now = time.monotonic()
                    if now - self.camera_last_preview_at >= 1.0 / 15.0:
                        from PIL import Image, ImageTk

                        image = Image.open(io.BytesIO(latest["jpeg"]))
                        width = max(320, self.camera_preview.winfo_width())
                        height = max(220, self.camera_preview.winfo_height())
                        image.thumbnail((width, height))
                        self.camera_photo = ImageTk.PhotoImage(image)
                        if isinstance(self.camera_preview, CameraPreview):
                            self.camera_preview.show_frame(self.camera_photo)
                        else:
                            self.camera_preview.configure(image=self.camera_photo, text="")
                        self.camera_last_preview_at = now
                    self.camera_detected_ids = latest["ids"]
                    self.camera_tags = latest.get("tags", [])
                    self.camera_last_frame_at = latest["timestamp"]
                    try:
                        target_id = int(self.auto_tag_var.get())
                    except (TypeError, ValueError):
                        target_id = -1
                    matches = [tag for tag in self.camera_tags if tag["id"] == target_id]
                    target = dict(matches[0]) if len(matches) == 1 else None
                    if target is not None:
                        target["timestamp"] = latest["timestamp"]
                    self.camera_target = target
                    self.controller.send("vision_target", target=target)
                    ids_text = ", ".join(str(value) for value in latest["ids"]) if latest["ids"] else "—"
                    if target is None:
                        if len(matches) > 1:
                            detail = f"画面有多个目标 ID {target_id}，无法确定跟踪对象"
                        elif self.camera_tags:
                            detail = f"检测到 ID {ids_text}，但不是目标 {target_id}"
                        else:
                            detail = "没有识别到目标；检查编码家族、白色静区和焦距"
                        self.camera_ids_var.set(f"检测 ID：{ids_text} · {detail}")
                        if self.state != "auto_track" and not self.auto_stop_notice:
                            self.auto_track_status_var.set(detail)
                    else:
                        x, y = target["center"]
                        offset_x = x - latest["width"] / 2
                        offset_y = y - latest["height"] / 2
                        self.camera_ids_var.set(
                            f"{target['family']} 目标 {target_id} · 偏离中心 ({offset_x:+.0f}, {offset_y:+.0f}) px"
                        )
                        if self.state != "auto_track" and not self.auto_stop_notice:
                            self.auto_track_status_var.set(f"有效目标中心 ({x:.1f}, {y:.1f})")
                    quality = latest.get("quality", {})
                    age_ms = max(0.0, (time.monotonic() - latest["timestamp"]) * 1000.0)
                    self.camera_status_var.set(
                        f"{latest['width']}×{latest['height']} · {latest.get('family', self._tag_family_key())} · "
                        f"{latest.get('fps', 0.0):.1f} fps · 帧龄 {age_ms:.0f} ms · "
                        f"读取 {latest.get('capture_ms', 0.0):.1f} ms · 识别 {latest.get('detect_ms', 0.0):.1f} ms · "
                        f"清晰度 {quality.get('focus_score', 0.0):.0f}"
                    )
                    self._update_auto_start_state()
                except Exception as exc:
                    self.camera_status_var.set(f"画面解码失败：{exc}")
            if self.camera_last_frame_at > 0.0:
                age_ms = max(0.0, (time.monotonic() - self.camera_last_frame_at) * 1000.0)
                if age_ms > VISION_TIMEOUT_S * 1000:
                    self.camera_status_var.set(
                        f"画面未更新 · 帧龄 {age_ms:.0f} ms（等待新帧）"
                    )
                    self._update_auto_start_state()
            if isinstance(self.camera_preview, CameraPreview):
                self._refresh_camera_overlay()
        if self.root.winfo_exists():
            self.root.after(30, self._poll_camera)

    def on_auto_track_start(self) -> None:
        if self.state != "connected":
            messagebox.showerror("无法启动 IK 对中", "设备需要处于已连接待机状态。")
            return
        family = self._tag_family_key()
        try:
            tag_id = self._selected_tag_id()
        except ValueError as exc:
            messagebox.showerror("无法启动 IK 对中", str(exc))
            return
        speed = round(self.center_speed_var.get(), 1)
        axes = self._center_axis_payload()
        mode_name = self.center_axes_var.get()
        approach_options = {}
        approach_detail = ""
        if self.approach_var.get():
            if axes["center_axes"] != "both":
                messagebox.showerror("无法启动整臂跟踪", "请选择双轴交替，使用已验证的水平、垂直映射。")
                return
            try:
                tag_size_mm = float(self.approach_tag_size_var.get())
                target_mm = float(self.approach_target_var.get())
                if not 10 <= tag_size_mm <= 300 or not MIN_APPROACH_TARGET_MM <= target_mm <= 800:
                    raise ValueError()
            except ValueError:
                messagebox.showerror(
                    "无法启动接近",
                    f"请输入有效黑框边长（10–300 mm）和目标距离（{MIN_APPROACH_TARGET_MM:g}–800 mm）。",
                )
                return
            speed = min(speed, MAX_APPROACH_SPEED_DEG_S)
            approach_options = {"approach": True, "tag_size_mm": tag_size_mm, "target_distance_mm": target_mm}
            approach_detail = (
                f"六个关节共同调整末端位置和镜头朝向。Tag 黑框边长 {tag_size_mm:g} mm，"
                f"镜头目标距离 {target_mm:g} mm。\n"
                "请确认两轴方向已验证，且全臂运动空间畅通。\n"
            )
        if not messagebox.askokcancel(
            "启动整臂 IK 跟踪" if approach_options else "启动机械臂单轴对中",
            f"目标 {family} ID {tag_id}，模式：{mode_name}。\n"
            f"水平：{JOINT_NAMES[axes['horizontal_joint']]}，{self.center_horizontal_sign_var.get()}。\n"
            f"垂直：{JOINT_NAMES[axes['vertical_joint']]}，{self.center_vertical_sign_var.get()}。\n"
            f"{approach_detail}"
            f"当前关节速度上限 {speed:.1f}°/s，单关节行程 ±12°。\n"
            "未识别到目标时保持姿态，识别到指定标签后自动开始或继续对中。",
        ):
            return
        if self.camera_stream is None:
            self.open_camera()
            if self.camera_stream is None:
                return
        self.auto_stop_notice = ""
        self.camera_motion_status = None
        APRILTAG_LOG.info("start family=%s id=%d axes=%s speed=%.1f approach=%s",
                          family, tag_id, axes, speed, approach_options)
        self.controller.send(
            "center_start", confirmed=True, tag_id=tag_id,
            family=family, speed_deg_s=speed, **axes, **approach_options,
        )
        self.auto_track_status_var.set("等待控制器确认对中请求……")

    def on_auto_track_stop(self) -> None:
        self.camera_motion_status = None
        self.controller.send("auto_stop")
        self.auto_track_status_var.set("已请求停止并保持，等待控制器确认……")

    def _handle_auto_status(self, event: dict) -> None:
        self.camera_motion_status = event
        phase = event.get("phase", "unknown")
        message = event.get("message", "")
        self.telemetry_hub.publish_auto_status(event)
        terminal = {
            "complete", "too_close", "unreliable",
            "lost", "limit", "error", "blocked", "decoded", "overload", "stopped", "approach_blocked",
        }
        if phase in terminal:
            self.auto_stop_notice = f"已停止／未启动 [{phase}]：{message}"
        distance = event.get("distance_mm")
        suffix = f" · 估算距离 {distance:.0f} mm" if distance is not None else ""
        solver_ms = event.get("solver_ms")
        timing = f" · 求解 {solver_ms:.1f} ms" if solver_ms is not None else ""
        vision_age_ms = event.get("vision_age_ms")
        if vision_age_ms is not None:
            timing += f" · 帧龄 {vision_age_ms:.0f} ms"
        self.auto_track_status_var.set(f"{phase}：{message}{suffix}{timing}")
        if phase != self.auto_last_phase:
            APRILTAG_LOG.info("phase=%s %s%s", phase, message, timing)
            self._auto_log(f"视觉跟随 [{phase}]：{message}{timing}")
            self.auto_last_phase = phase
        self._update_auto_start_state()

    def _auto_log(self, message: str) -> None:
        if not hasattr(self, "auto_log"):
            return
        timestamp = datetime.now().strftime("%H:%M:%S")
        self.auto_log.configure(state="normal")
        self.auto_log.insert("end", f"[{timestamp}] {message}\n")
        if int(self.auto_log.index("end-1c").split(".")[0]) > 200:
            self.auto_log.delete("1.0", "20.0")
        self.auto_log.see("end")
        self.auto_log.configure(state="disabled")

    def _on_left_content_configure(self, _event: tk.Event) -> None:
        bounds = self.left_canvas.bbox("all")
        if bounds is not None:
            self.left_canvas.configure(scrollregion=bounds)

    def _on_left_canvas_configure(self, event: tk.Event) -> None:
        self.left_canvas.itemconfigure(self.left_window, width=event.width)

    def _bind_left_scroll(self, widget: tk.Widget) -> None:
        for sequence in ("<Button-4>", "<Button-5>", "<MouseWheel>"):
            widget.bind(sequence, self._on_left_mousewheel, add="+")
        for child in widget.winfo_children():
            self._bind_left_scroll(child)

    def _on_left_mousewheel(self, event: tk.Event) -> str:
        button = getattr(event, "num", None)
        if button == 4:
            steps = -1
        elif button == 5:
            steps = 1
        else:
            delta = getattr(event, "delta", 0)
            if delta == 0:
                return "break"
            steps = -1 if delta > 0 else 1
        self.left_canvas.yview_scroll(steps, "units")
        return "break"

    def _build_devices(self, parent: ttk.Frame) -> None:
        frame = ttk.LabelFrame(parent, text="  设备连接  ", padding=12)
        frame.pack(fill="x", pady=(0, 10))
        frame.columnconfigure(1, weight=1)
        self.leader_port = tk.StringVar(value="/dev/ttyUSB0")
        self.follower_port = tk.StringVar(value="/dev/ttyACM0")
        ttk.Label(frame, text="Leader").grid(row=0, column=0, sticky="w", pady=4)
        self.leader_entry = ttk.Entry(frame, textvariable=self.leader_port, width=24)
        self.leader_entry.grid(row=0, column=1, sticky="ew", padx=(12, 0), pady=4)
        ttk.Label(frame, text="Follower").grid(row=1, column=0, sticky="w", pady=4)
        self.follower_entry = ttk.Entry(frame, textvariable=self.follower_port, width=24)
        self.follower_entry.grid(row=1, column=1, sticky="ew", padx=(12, 0), pady=4)
        ttk.Label(
            frame,
            text="连接前请闭合 Follower 夹爪；连接本身不会开始遥操作。",
            style="Muted.TLabel",
            wraplength=315,
        ).grid(row=2, column=0, columnspan=2, sticky="w", pady=(5, 10))
        buttons = ttk.Frame(frame)
        buttons.grid(row=3, column=0, columnspan=2, sticky="ew")
        buttons.columnconfigure(0, weight=1)
        buttons.columnconfigure(1, weight=1)
        self.connect_button = ttk.Button(buttons, text="连接设备", command=self.on_connect, style="Accent.TButton")
        self.connect_button.grid(row=0, column=0, sticky="ew")
        self.disconnect_button = ttk.Button(buttons, text="回零并断开", command=self.on_disconnect, state="disabled")
        self.disconnect_button.grid(row=0, column=1, sticky="ew", padx=(8, 0))

    def _build_parameters(self, parent: ttk.Frame) -> None:
        frame = ttk.LabelFrame(parent, text="  运动控制  ", padding=12)
        frame.pack(fill="x", pady=(0, 10))
        self.control_mode_var = tk.StringVar(value="standard")
        self.speed_var = tk.DoubleVar(value=15.0)
        self.fps_var = tk.DoubleVar(value=50.0)
        self.relative_var = tk.DoubleVar(value=1.0)
        self.filter_alpha_var = tk.DoubleVar(value=0.35)
        self.drive_speed_var = tk.DoubleVar(value=150.0)
        self.torque_limit_var = tk.DoubleVar(value=12.0)
        self.speed_label = tk.StringVar(value="15.0 °/s")
        self.fps_label = tk.StringVar(value="50 Hz")
        self.relative_label = tk.StringVar(value="1.0 °")
        self.filter_alpha_label = tk.StringVar(value="0.35")
        self.drive_speed_label = tk.StringVar(value="150 °/s")
        self.torque_limit_label = tk.StringVar(value="12.0 Nm")
        self.limit_var = tk.StringVar()

        ttk.Label(frame, text="控制模式").grid(row=0, column=0, sticky="w", pady=(0, 7))
        modes = ttk.Frame(frame)
        modes.grid(row=0, column=1, sticky="e", pady=(0, 7))
        self.standard_mode_button = ttk.Radiobutton(
            modes, text="限速", value="standard", variable=self.control_mode_var,
            command=self.on_control_mode_change,
        )
        self.standard_mode_button.pack(side="left")
        self.equal_mode_button = ttk.Radiobutton(
            modes, text="等量滤波", value="equal", variable=self.control_mode_var,
            command=self.on_control_mode_change,
        )
        self.equal_mode_button.pack(side="left", padx=(6, 0))
        self.direct_mode_button = ttk.Radiobutton(
            modes, text="无滤波1:1", value="direct", variable=self.control_mode_var,
            command=self.on_control_mode_change,
        )
        self.direct_mode_button.pack(side="left", padx=(6, 0))

        self.speed_scale = self._add_scale(frame, 1, "关节速度", self.speed_var, self.speed_label, 5.0, 60.0)
        self.fps_scale = self._add_scale(frame, 3, "控制频率", self.fps_var, self.fps_label, 10.0, 60.0)
        self.relative_scale = self._add_scale(frame, 5, "单步限幅", self.relative_var, self.relative_label, 0.1, 6.0)
        self.filter_scale = self._add_scale(
            frame, 7, "滤波响应（越大越直接）", self.filter_alpha_var,
            self.filter_alpha_label, 0.05, 1.0,
        )
        self.drive_speed_scale = self._add_scale(
            frame, 9, "驱动速度（等量／无滤波）", self.drive_speed_var,
            self.drive_speed_label, 30.0, 210.0,
        )
        self.torque_limit_scale = self._add_scale(
            frame, 11, "扭矩上限（原始／滤波）", self.torque_limit_var,
            self.torque_limit_label, 1.0, 20.0,
        )
        ttk.Label(
            frame,
            textvariable=self.limit_var,
            style="Muted.TLabel",
            wraplength=350,
        ).grid(row=13, column=0, columnspan=2, sticky="w", pady=(0, 4))

        presets = ttk.Frame(frame)
        presets.grid(row=14, column=0, columnspan=2, sticky="ew", pady=(4, 0))
        ttk.Label(presets, text="速度预设", style="Muted.TLabel").pack(side="left")
        self.preset_buttons = []
        for text, value in (("10", 10.0), ("15", 15.0), ("30", 30.0)):
            button = ttk.Button(presets, text=text, width=4, command=lambda v=value: self.set_speed(v))
            button.pack(side="right", padx=2)
            self.preset_buttons.append(button)
        self._update_parameter_labels()

    def _add_scale(self, parent, row, title, variable, label, minimum, maximum):
        ttk.Label(parent, text=title).grid(row=row, column=0, sticky="w")
        ttk.Label(parent, textvariable=label, style="Value.TLabel").grid(row=row, column=1, sticky="e")
        scale = ttk.Scale(parent, from_=minimum, to=maximum, variable=variable)
        scale.grid(row=row + 1, column=0, columnspan=2, sticky="ew", pady=(2, 6))
        scale.configure(command=lambda _value: self._update_parameter_labels())
        scale.bind("<ButtonRelease-1>", lambda _event: self.send_params())
        scale.bind("<KeyRelease>", lambda _event: self.send_params())
        return scale

    def _build_operations(self, parent: ttk.Frame) -> None:
        frame = ttk.LabelFrame(parent, text="  运行与零位  ", padding=12)
        frame.pack(fill="x")
        self.start_button = ttk.Button(frame, text="开始遥操作", command=self.on_start, style="Accent.TButton", state="disabled")
        self.start_button.pack(fill="x", pady=(0, 8))
        self.stop_button = ttk.Button(frame, text="停止遥操作并回零", command=self.on_stop, style="Stop.TButton", state="disabled")
        self.stop_button.pack(fill="x", pady=(0, 8))
        self.home_button = ttk.Button(frame, text="自动回零（待机时）", command=self.on_home, state="disabled")
        self.home_button.pack(fill="x", pady=(0, 8))
        self.emergency_button = ttk.Button(frame, text="软件紧急失能", command=self.on_emergency, style="Emergency.TButton")
        self.emergency_button.pack(fill="x", pady=(0, 8))
        self.calibrate_button = ttk.Button(frame, text="重新设置零位（校准向导）", command=self.open_calibration)
        self.calibrate_button.pack(fill="x")

    def _build_telemetry(self, parent: ttk.Frame) -> None:
        frame = ttk.LabelFrame(parent, text="  实时关节反馈  ", padding=10)
        frame.grid(row=0, column=0, sticky="ew", pady=(0, 10))
        columns = ("leader", "follower", "delta", "torque", "load")
        self.tree = ttk.Treeview(frame, columns=columns, show="tree headings", height=7, selectmode="none")
        self.tree.heading("#0", text="关节")
        self.tree.heading("leader", text="Leader 输入 (°)")
        self.tree.heading("follower", text="Follower 反馈 (°)")
        self.tree.heading("delta", text="跟随偏差 (°)")
        self.tree.heading("torque", text="滤波力矩 (Nm)")
        self.tree.heading("load", text="负载偏差 (Nm)")
        self.tree.column("#0", width=145, anchor="w")
        widths = {"leader": 115, "follower": 135, "delta": 110, "torque": 120, "load": 125}
        for column in columns:
            self.tree.column(column, width=widths[column], anchor="center")
        self.tree.pack(fill="x")
        self.tree.tag_configure("warn", background="#FFF7ED")
        for joint in JOINTS:
            self.tree.insert(
                "", "end", iid=joint, text=f"{JOINT_NAMES[joint]}  {joint}",
                values=("—", "—", "—", "—", "—"),
            )

        self.baseline_collecting = False
        self.baseline_available = False
        self.baseline_status_var = tk.StringVar(
            value="未记录基线；连接后保持 Follower 空载、静止，再开始 3 秒采样。"
        )
        baseline_controls = ttk.Frame(frame)
        baseline_controls.pack(fill="x", pady=(7, 0))
        self.baseline_button = ttk.Button(
            baseline_controls, text="记录空载基线（3 秒）",
            command=self.on_baseline_button, state="disabled",
        )
        self.baseline_button.pack(side="left")
        self.clear_baseline_button = ttk.Button(
            baseline_controls, text="清除基线", command=self.on_clear_baseline, state="disabled"
        )
        self.clear_baseline_button.pack(side="left", padx=(8, 0))
        ttk.Label(
            frame, textvariable=self.baseline_status_var, style="Muted.TLabel", wraplength=720
        ).pack(anchor="w", pady=(4, 0))

        self.loop_var = tk.StringVar(value="等待设备连接")
        self.timing_var = tk.StringVar(value="控制周期各阶段耗时将在此显示")
        ttk.Label(frame, textvariable=self.loop_var, style="Muted.TLabel").pack(anchor="w", pady=(7, 0))
        ttk.Label(frame, textvariable=self.timing_var, style="Muted.TLabel").pack(anchor="w", pady=(2, 0))

    def _build_viewer(self, parent: ttk.Frame) -> None:
        self.right_notebook = ttk.Notebook(parent)
        self.right_notebook.grid(row=1, column=0, sticky="nsew")
        frame = ttk.Frame(self.right_notebook, padding=10)
        self.right_notebook.add(frame, text="B601-DM 三维数字孪生")
        frame.rowconfigure(0, weight=1)
        frame.columnconfigure(0, weight=1)
        try:
            from robot_viewer import RobotViewer

            self.viewer = RobotViewer(frame)
            self.viewer.grid(row=0, column=0, sticky="nsew")
        except Exception as exc:
            self.viewer = None
            ttk.Label(
                frame,
                text=f"三维显示未能启动：{exc}\n原设备连接、遥操作和校准功能不受影响。",
                style="Muted.TLabel",
                wraplength=720,
                justify="center",
            ).grid(row=0, column=0, sticky="nsew")

    def _build_log(self, parent: ttk.Frame) -> None:
        frame = ttk.Frame(self.right_notebook, padding=8)
        self.right_notebook.add(frame, text="运行日志")
        frame.rowconfigure(0, weight=1)
        frame.columnconfigure(0, weight=1)
        self.log_text = scrolledtext.ScrolledText(
            frame,
            height=12,
            wrap="word",
            state="disabled",
            bg="#0F172A",
            fg="#D8E4EF",
            insertbackground="#FFFFFF",
            relief="flat",
            padx=10,
            pady=8,
        )
        self.log_text.grid(row=0, column=0, sticky="nsew")
        self.log_text.tag_configure("WARNING", foreground="#FBBF24")
        self.log_text.tag_configure("ERROR", foreground="#FB7185")
        self.log_text.tag_configure("INFO", foreground="#D8E4EF")
        self.log_text.tag_configure("OK", foreground="#6EE7B7")

    def _update_parameter_labels(self) -> None:
        speed = self.speed_var.get()
        fps = self.fps_var.get()
        relative = self.relative_var.get()
        filter_alpha = self.filter_alpha_var.get()
        drive_speed = self.drive_speed_var.get()
        torque_limit = self.torque_limit_var.get()
        self.speed_label.set(f"{speed:.1f} °/s")
        self.fps_label.set(f"{fps:.0f} Hz")
        self.relative_label.set(f"{relative:.1f} °")
        self.filter_alpha_label.set(f"{filter_alpha:.2f}")
        self.drive_speed_label.set(f"{drive_speed:.1f} °/s")
        self.torque_limit_label.set(f"{torque_limit:.1f} Nm")
        mode = self.control_mode_var.get()
        if mode == "equal":
            self.limit_var.set(
                "等量滤波：复制舵机目标，仅低通滤波；"
                "不应用关节速度和单步限幅，保留机械限位与温度保护。"
            )
        elif mode == "direct":
            self.limit_var.set(
                "无滤波 1:1：逐帧原样转发舵机目标；"
                "不应用滤波、关节速度和单步限幅，保留机械限位与温度保护。"
            )
        else:
            self.limit_var.set(
                f"理论跟随上限：{min(speed, fps * relative):.1f} °/s；"
                "单步过小时自动提高，较大限幅保留。"
            )
        self._update_control_widgets()

    def _update_control_widgets(self) -> None:
        mode = self.control_mode_var.get()
        direct_drive = mode in {"equal", "direct"}
        standard_state = "disabled" if direct_drive else "normal"
        for widget in (self.speed_scale, self.relative_scale, *self.preset_buttons):
            widget.configure(state=standard_state)
        self.filter_scale.configure(state="normal" if mode == "equal" else "disabled")
        self.drive_speed_scale.configure(state="normal" if direct_drive else "disabled")
        mode_state = (
            "disabled"
            if self.state in {"connecting", "teleop", "auto_track", "overload", "homing", "calibrating"}
            else "normal"
        )
        self.standard_mode_button.configure(state=mode_state)
        self.equal_mode_button.configure(state=mode_state)
        self.direct_mode_button.configure(state=mode_state)

    def on_control_mode_change(self) -> None:
        self.send_params()

    def set_speed(self, value: float) -> None:
        self.speed_var.set(value)
        self._update_parameter_labels()
        self.send_params()

    def send_params(self) -> None:
        self._update_parameter_labels()
        self.controller.send(
            "params",
            speed=round(self.speed_var.get(), 1),
            fps=round(self.fps_var.get()),
            max_relative=round(self.relative_var.get(), 1),
            control_mode=self.control_mode_var.get(),
            filter_alpha=round(self.filter_alpha_var.get(), 2),
            drive_speed=round(self.drive_speed_var.get(), 1),
            torque_limit=round(self.torque_limit_var.get(), 1),
        )

    def get_ports(self) -> dict[str, str]:
        return {"leader": self.leader_port.get().strip(), "follower": self.follower_port.get().strip()}

    def on_connect(self) -> None:
        ports = self.get_ports()
        missing = [path for path in ports.values() if not os.path.exists(path)]
        if missing:
            messagebox.showerror("接口不存在", "未找到：\n" + "\n".join(missing) + "\n\n请检查 USB 连接或修改接口路径。")
            return
        denied = [path for path in ports.values() if not os.access(path, os.R_OK | os.W_OK)]
        if denied:
            messagebox.showerror(
                "串口权限不足",
                "当前桌面进程没有以下接口的读写权限：\n"
                + "\n".join(denied)
                + "\n\n请关闭程序并重新从桌面启动。若仍失败，请注销 Jetson 桌面会话后重新登录，使 dialout 用户组生效。",
            )
            return
        self.send_params()
        self.controller.send("connect", ports=ports)

    def on_start(self) -> None:
        if not self.safety_acknowledged:
            confirmed = messagebox.askokcancel(
                "启动前安全检查",
                "启动后 Follower 将跟随 Leader 运动。\n\n"
                "请确认：\n"
                "• 两臂底座固定，周围无障碍和人员\n"
                "• 两臂处于正确零位，Follower 夹爪已闭合\n"
                "• 可以先小幅度移动 Leader 验证\n"
                "• 可以立即切断 Follower 的 24 V 电源\n\n"
                "确认开始吗？",
            )
            if not confirmed:
                return
            self.safety_acknowledged = True
        self.controller.send("start")

    def on_stop(self) -> None:
        self.controller.send("stop")

    def on_home(self) -> None:
        if self.state == "overload":
            self.confirm_overload_home()
            return
        if messagebox.askyesno("确认自动回零", "回零会驱动机械臂运动。确认周围安全并继续吗？"):
            self.controller.send("home")

    def confirm_overload_home(self) -> None:
        if self.state != "overload":
            return
        confirmed = messagebox.askyesno(
            "确认过载后回零",
            "机械臂已过载锁定并保持当前姿态，Leader 动作已被阻断。\n\n"
            "回零会驱动机械臂运动。确认障碍已排除、现场安全并立即回零吗？",
        )
        if confirmed:
            self.controller.send("overload_home")

    def on_disconnect(self) -> None:
        if messagebox.askyesno("回零并断开", "断开前会执行自动回零。确认周围安全并继续吗？"):
            self.controller.send("disconnect")

    def on_emergency(self) -> None:
        self.controller.send("emergency")

    def on_baseline_button(self) -> None:
        command = "torque_baseline_cancel" if self.baseline_collecting else "torque_baseline_start"
        self.controller.send(command)

    def on_clear_baseline(self) -> None:
        self.controller.send("torque_baseline_clear")

    def open_calibration(self) -> None:
        if self.state not in {"disconnected", "error"}:
            return
        if self.calibration_dialog is None:
            self.calibration_dialog = CalibrationDialog(self)

    def _process_events(self) -> None:
        try:
            while True:
                event = self.events.get_nowait()
                event_type = event["type"]
                if event_type == "state":
                    self.telemetry_hub.publish_state(event["state"], event.get("message", ""))
                    self._set_ui_state(event["state"], event.get("message", ""))
                elif event_type == "telemetry":
                    self.telemetry_hub.publish_telemetry(event)
                    self._update_telemetry(event)
                elif event_type == "log":
                    self._append_log(event["message"], event.get("level", "INFO"))
                elif event_type == "params":
                    self.speed_var.set(event["speed"])
                    self.fps_var.set(event["fps"])
                    self.relative_var.set(event["max_relative"])
                    self.control_mode_var.set(event["control_mode"])
                    self.filter_alpha_var.set(event["filter_alpha"])
                    self.drive_speed_var.set(event["drive_speed"])
                    self.torque_limit_var.set(event["torque_limit"])
                    self._update_parameter_labels()
                elif event_type == "auto_status":
                    self._handle_auto_status(event)
                elif event_type.startswith("calibration_"):
                    if self.calibration_dialog is not None:
                        self.calibration_dialog.handle(event)
                elif event_type == "operation_error":
                    self._append_log(event["message"], "ERROR")
        except queue.Empty:
            pass
        if self.root.winfo_exists():
            self.root.after(50, self._process_events)

    def _set_ui_state(self, state: str, message: str = "") -> None:
        previous = self.state
        self.state = state
        self.status_var.set(STATE_TEXT.get(state, state))
        self.status_label.configure(foreground=STATE_COLORS.get(state, "#FFFFFF"))
        if message:
            level = "ERROR" if state == "error" else "WARNING" if state == "overload" else "INFO"
            self._append_log(message, level)

        connected = state in {"connected", "teleop", "auto_track", "overload", "homing"}
        can_start = state == "connected" and not self.baseline_collecting
        can_edit = state in {"disconnected", "error"}
        self.connect_button.configure(state="normal" if can_edit else "disabled")
        self.disconnect_button.configure(
            state="normal" if connected and state != "auto_track" else "disabled"
        )
        self.start_button.configure(state="normal" if can_start else "disabled")
        self.stop_button.configure(state="normal" if state == "teleop" else "disabled")
        self.calibrate_button.configure(state="normal" if can_edit else "disabled")
        entry_state = "normal" if can_edit else "disabled"
        self.leader_entry.configure(state=entry_state)
        self.follower_entry.configure(state=entry_state)
        self.emergency_button.configure(state="disabled" if can_edit else "normal")
        self._update_control_widgets()
        if state in {"disconnected", "error"}:
            self.baseline_collecting = False
            self.baseline_available = False
            self.baseline_status_var.set(
                "未记录基线；连接后保持 Follower 空载、静止，再开始 3 秒采样。"
            )
            if self.viewer is not None:
                self.viewer.set_observation(None)
        self._update_baseline_controls()
        self._update_auto_start_state()

        if state == "error" and message and previous != "error" and not self.smoke_test:
            self.root.after(50, lambda: messagebox.showerror("控制已停止", message))
        if state == "overload" and previous != "overload" and not self.smoke_test:
            self.root.after(50, self.confirm_overload_home)

    def _update_baseline_controls(self, torque: dict | None = None) -> None:
        if torque is not None:
            self.baseline_collecting = bool(torque.get("collecting", False))
            self.baseline_available = bool(torque.get("available", False))
            if self.baseline_collecting:
                duration = float(torque.get("duration", 3.0))
                elapsed = float(torque.get("progress", 0.0)) * duration
                self.baseline_status_var.set(
                    f"正在记录空载基线 {elapsed:.1f}/{duration:.1f} 秒；"
                    "请保持 Follower 静止、无外部接触。"
                )
            elif torque.get("error"):
                self.baseline_status_var.set(str(torque["error"]))
            elif self.baseline_available:
                self.baseline_status_var.set(
                    "空载基线已记录；负载偏差＝滤波力矩－基线，仅作当前姿态附近的相对比较。"
                )
            else:
                self.baseline_status_var.set(
                    "未记录基线；保持 Follower 空载、静止，再开始 3 秒采样。"
                )

        can_record = self.state == "connected"
        self.baseline_button.configure(state="normal" if can_record else "disabled")
        self.baseline_button.configure(
            text="取消基线记录" if self.baseline_collecting else "记录空载基线（3 秒）"
        )
        can_clear = can_record and self.baseline_available and not self.baseline_collecting
        self.clear_baseline_button.configure(state="normal" if can_clear else "disabled")
        can_start = can_record and not self.baseline_collecting
        self.start_button.configure(state="normal" if can_start else "disabled")
        overload = self.state == "overload"
        self.home_button.configure(
            state="normal" if overload or can_start else "disabled",
            text="确认回零" if overload else "自动回零（待机时）",
        )

    def _update_telemetry(self, event: dict) -> None:
        leader = event.get("leader", {})
        follower = event.get("follower", {})
        try:
            current = {f"{joint}.pos": float(follower[f"{joint}.pos"]) for joint in SERVO_JOINTS}
            if self.latest_follower:
                self.follower_motion_deg = max(
                    abs(value - float(self.latest_follower[key])) for key, value in current.items()
                )
            else:
                self.follower_motion_deg = None
            self.latest_follower = current
        except (KeyError, TypeError, ValueError):
            self.latest_follower = {}
            self.follower_motion_deg = None
        torque = event.get("torque") or {}
        filtered_torque = torque.get("filtered") or {}
        torque_load = torque.get("load") or {}
        self._update_baseline_controls(torque)
        if self.viewer is not None:
            self.viewer.set_observation(follower)
        for joint in JOINTS:
            leader_value = leader.get(f"{joint}.pos")
            motor_value = follower.get(f"{joint}.pos")
            if leader_value is None and motor_value is None:
                continue
            direction = DIRECTIONS.get(joint, 1.0) or 1.0
            follower_value = motor_value / direction if motor_value is not None else None
            delta = follower_value - leader_value if follower_value is not None and leader_value is not None else None
            torque_value = filtered_torque.get(joint)
            load_value = torque_load.get(joint)
            self.tree.item(
                joint,
                values=(
                    f"{leader_value:.1f}" if leader_value is not None else "—",
                    f"{follower_value:.1f}" if follower_value is not None else "—",
                    f"{delta:+.1f}" if delta is not None else "—",
                    f"{torque_value:+.2f}" if torque_value is not None else "—",
                    f"{load_value:+.2f}" if load_value is not None else "—",
                ),
                tags=("warn",) if delta is not None and abs(delta) > 10.0 else (),
            )
        if event.get("automatic"):
            mode = "AprilTag 视觉跟随中"
        else:
            mode = "遥操作中" if event.get("controlling") else "监测中（未发送动作）"
        self.loop_var.set(
            f"{mode} · 实测 {event.get('fps', 0.0):.1f} Hz · "
            f"周期 {event.get('total_ms', 0.0):.1f} ms"
        )
        self.timing_var.set(
            f"Leader {event.get('leader_ms', 0.0):.1f} ms · "
            f"Follower 反馈 {event.get('observe_ms', 0.0):.1f} ms · "
            f"动作下发 {event.get('send_ms', 0.0):.1f} ms"
        )

    def _append_log(self, message: str, level: str = "INFO") -> None:
        if not hasattr(self, "log_text"):
            return
        timestamp = datetime.now().strftime("%H:%M:%S")
        self.log_text.configure(state="normal")
        self.log_text.insert("end", f"[{timestamp}] {message}\n", level if level in {"INFO", "WARNING", "ERROR", "OK"} else "INFO")
        if int(self.log_text.index("end-1c").split(".")[0]) > 900:
            self.log_text.delete("1.0", "100.0")
        self.log_text.see("end")
        self.log_text.configure(state="disabled")

    def on_close(self) -> None:
        if self.closing:
            return
        if not self.smoke_test and self.state not in {"disconnected", "error"}:
            if not messagebox.askyesno(
                "退出控制台",
                "退出会停止所有运动、回零并断开设备。\n\n"
                "若正在校准，将取消校准且不保存。确认退出吗？",
            ):
                return
        self.closing = True
        if self.calibration_dialog is not None:
            self.calibration_dialog.close()
        self._append_log("正在安全关闭控制台……", "INFO")
        self.close_camera(log=False)
        self.telemetry_server.stop()
        self.controller.send("shutdown")
        self._wait_for_shutdown()

    def _wait_for_shutdown(self) -> None:
        if self.controller.thread.is_alive():
            self.root.after(100, self._wait_for_shutdown)
            return
        logging.getLogger().removeHandler(self.log_handler)
        if self.smoke_test:
            print("GUI_SMOKE_OK", flush=True)
        self.root.destroy()


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--smoke-test", action="store_true", help="Open and close the UI without hardware access")
    args = parser.parse_args()
    root = tk.Tk()
    from application_lock import ApplicationLock
    try:
        with ApplicationLock():
            if not args.smoke_test:
                try:
                    log_path = Path.home() / ".local" / "state" / "rebot-arm-control" / "apriltag.log"
                    log_path.parent.mkdir(parents=True, exist_ok=True)
                    log_handler = RotatingFileHandler(log_path, maxBytes=128 * 1024, backupCount=2, encoding="utf-8")
                    log_handler.setFormatter(logging.Formatter("%(asctime)s %(message)s"))
                    APRILTAG_LOG.setLevel(logging.INFO)
                    APRILTAG_LOG.addHandler(log_handler)
                except OSError as exc:
                    logging.getLogger(__name__).warning("AprilTag 日志未启用：%s", exc)
            RebotApp(root, smoke_test=args.smoke_test)
            root.mainloop()
    except RuntimeError as exc:
        root.withdraw()
        messagebox.showerror("程序已打开", str(exc), parent=root)
        root.destroy()


if __name__ == "__main__":
    main()
