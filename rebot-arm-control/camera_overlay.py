"""Read-only motion and range annotations for the camera preview."""

import tkinter as tk

from visual_servo import MIN_RELIABLE_TAG_PX, ServoConfig


ARROWS = {
    "left": (-1, 0, "向左"), "right": (1, 0, "向右"),
    "up": (0, -1, "向上"), "down": (0, 1, "向下"),
}


def format_overlay(status, target, *, tracking, now, max_age, tag_size_mm=None):
    """Use a plan only while its original target and image are still current."""
    target_fresh = target is not None and 0 <= now - target["timestamp"] <= max_age
    status = status or {}
    stamp = status.get("measurement_timestamp")
    matched = (
        target_fresh and stamp is not None
        and stamp <= target["timestamp"] and 0 <= now - stamp <= max_age
        and (status.get("tag_family"), status.get("tag_id")) == (target["family"], target["id"])
    )
    direction = None
    plan = "预计动作：未启动"
    if tracking:
        if not target_fresh:
            plan = "预计动作：保持 · 等待有效 Tag"
        elif matched and status.get("motion_vector_mm") is not None and status.get("phase") in {"align", "whole_arm"}:
            right, down, forward = status["motion_vector_mm"]
            lateral = (right**2 + down**2)**0.5
            if lateral > 0.05:
                direction = (right / lateral, down / lateral)
            elif forward > 0.05:
                direction = "forward"
            elif forward < -0.05:
                direction = "backward"
            plan = f"预计末端步长：右 {right:+.2f} · 下 {down:+.2f} · 前 {forward:+.2f} mm"
        elif matched and status.get("phase") in {"align", "approach"} and status.get("motion_amount") is not None:
            direction = status.get("motion_direction")
            amount = status["motion_amount"]
            if direction in ARROWS:
                plan = f"预计动作：镜头{ARROWS[direction][2]}对中 · 腕转 {amount:.2f}°"
            elif direction == "forward":
                plan = f"预计动作：沿夹爪前方接近 {amount:.2f} mm"
        elif status.get("phase") in {"holding", "waiting_range", "waiting_feedback", "waiting_tag"}:
            plan = f"预计动作：保持 · {status['message']}"
        else:
            plan = "预计动作：等待最新指令"
    elif status.get("phase") in {"stopped", "limit", "too_close", "approach_blocked", "overload", "error"}:
        plan = f"预计动作：已停止 · {status['message']}"

    distance = status.get("distance_mm") if matched else None
    if distance is not None:
        range_text = f"镜头→Tag：≈ {distance:.0f} mm（四角估算）"
    elif target_fresh and tag_size_mm is not None and target["size_px"] >= MIN_RELIABLE_TAG_PX:
        distance = ServoConfig.focal_length_px * tag_size_mm / target["size_px"]
        range_text = f"镜头→Tag：≈ {distance:.0f} mm（像素粗估）"
    else:
        range_text = "镜头→Tag：—"
    goal = status.get("target_distance_mm")
    if tracking and goal is not None:
        range_text += f"  ·  目标 {goal:g} mm"
    return plan, range_text, direction


class CameraPreview(tk.Canvas):
    def __init__(self, parent):
        super().__init__(parent, width=640, height=320, bg="#0B1220", borderwidth=0, highlightthickness=0)
        self.picture = self.create_image(0, 0)
        self.placeholder = self.create_text(0, 0, fill="#CBD5E1", justify="center")
        self.overlay = None
        self.bind("<Configure>", self._layout)
        self.clear("相机尚未打开")

    def clear(self, text):
        self.itemconfigure(self.picture, image="")
        self.itemconfigure(self.placeholder, text=text)
        self.show_overlay(None)

    def show_frame(self, photo):
        self.itemconfigure(self.picture, image=photo)
        self.itemconfigure(self.placeholder, text="")
        self._layout()

    def show_overlay(self, overlay):
        if overlay != self.overlay:
            self.overlay = overlay
            self._draw_overlay()

    def _layout(self, _event=None):
        center = self.winfo_width() / 2, self.winfo_height() / 2
        self.coords(self.picture, *center)
        self.coords(self.placeholder, *center)
        self._draw_overlay()

    def _draw_overlay(self):
        self.delete("hud")
        if self.overlay is None:
            return
        plan, range_text, direction = self.overlay
        color = "#67E8F9" if direction else "#D7E4F2"
        text = self.create_text(
            59, 18, anchor="nw", text=plan, fill=color,
            width=max(150, self.winfo_width() - 85), tags="hud",
        )
        _, _, _, bottom = self.bbox(text)
        range_label = self.create_text(
            59, bottom + 5, anchor="nw", text=range_text, fill="#F8FAFC",
            width=max(150, self.winfo_width() - 85), tags="hud",
        )
        _, _, right, bottom = self.bbox(range_label)
        right = max(right, self.bbox(text)[2])
        panel = self.create_rectangle(12, 12, right + 12, bottom + 8, fill="#0B1220", outline="#345067", tags="hud")
        self.tag_lower(panel, text)
        if isinstance(direction, tuple) or direction in ARROWS:
            x, y = direction if isinstance(direction, tuple) else ARROWS[direction][:2]
            self.create_line(35 - x * 10, 31 - y * 10, 35 + x * 12, 31 + y * 12,
                             fill=color, width=3, arrow=tk.LAST, tags="hud")
        elif direction == "forward":
            self.create_oval(24, 20, 46, 42, outline=color, width=2, tags="hud")
            self.create_oval(32, 28, 38, 34, fill=color, outline="", tags="hud")
        elif direction == "backward":
            self.create_oval(24, 20, 46, 42, outline=color, width=2, tags="hud")
            self.create_line(30, 26, 40, 36, fill=color, width=2, tags="hud")
            self.create_line(30, 36, 40, 26, fill=color, width=2, tags="hud")
