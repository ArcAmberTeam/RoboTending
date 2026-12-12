"""Operator requests and snapshots, executed on the ROS executor thread."""

import base64
import math
from pathlib import Path
import subprocess
import time

import cv2
import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from rcl_interfaces.srv import SetParametersAtomically
from rclpy.parameter import Parameter
from rebotarm_msgs.srv import SetZero
from std_srvs.srv import SetBool, Trigger

from robotending.arm.contract import arm_description, joint_limits
from robotending.approach.snapshot_approach import camera_model
from robotending_core.arm.tracking_limits import DEFAULT_TAG_SPEED_DEG_S, MAX_TAG_SPEED_DEG_S
from robotending_core.approach.whole_arm_approach import edge_roll
from robotending_core.vision.tag_families import TAG_FAMILY_MAX_IDS
from robotending_core.vision.target_tag import TARGET_EDIT_MODES, TargetTag, load_target
from .motion import (ACTIVE, AMBER, ARM, ARM102_PHASES, CYAN, DETOUR_REASONS,
                     FEEDBACK_REASONS, MODES, MUTED, PHASES, RED, TRACKING, Monitor, tag_observation)
from .can_client import CanClient
from .vision_client import VisionClient
from .camera_view import camera_view
from .locations import Locations
from .handling import Handling


class Operator(Monitor):
    def __init__(self):
        super().__init__()
        self.can = CanClient(self)
        self.share = Path(get_package_share_directory("robotending"))
        config = yaml.safe_load((self.share / "config/real-tag-params.yaml").read_text())["/**"]["ros__parameters"]
        description = arm_description()
        self.snapshot_model = camera_model(description, ARM, config)
        self.snapshot_limits = joint_limits(description)
        self.default_target = TargetTag(config.get("family", "25h9"), config.get("target_id", 0))
        self.target = load_target(self.default_target)
        self.focal = float(config.get("focal_length_px", 520.0))
        self.vision = VisionClient(self, view_estimate=camera_view(
            float(config.get("focal_length_px", math.nan)), self.snapshot_model.basis, self.snapshot_model.offset))
        self.size = float(config.get("tag_size_mm", 40.0))
        self.distance = 100.0
        self.speed = float(config.get("max_joint_speed_deg_s", DEFAULT_TAG_SPEED_DEG_S))
        self.rviz_process = None
        self.preview_key = None
        self.preview = None
        self.locations = Locations()
        self.handling = Handling(self)

    def poll(self):
        now = time.monotonic()
        self.poll_calls(now)
        self.poll_snapshot()
        self.poll_motion(now)
        self.poll_speed_support(now)
        self.handling.poll(now)

    def availability(self, now):
        feedback = now - self.joints_at <= .6
        moveit = self.collision.service_is_ready()
        busy = (self.command is not None or self.stop_call is not None or self.planned_motion is not None
                or bool(getattr(self, "handling", None) and self.handling.active)
                or self.snapshot_job is not None
                or bool(self.approach_check and self.approach_check.finished_at is not None))
        operational = self.mode in ACTIVE and feedback and not busy
        tracker = self.ready("params")
        motion = self.motion_action.server_is_ready()
        return {
            "enable": self.mode == "disabled" and feedback and not busy and self.ready("enable"),
            "disable": self.mode in ACTIVE | {"fault", "unmanaged"} and not busy and self.ready("disable"),
            "hold": self.ready("hold") and self.mode not in {"disabled", "read_only"},
            "return_zero": operational and moveit and motion and self.ready("mode"),
            "snapshot": operational and self.mode == "hold" and moveit and motion,
            "rviz_mode": operational and self.mode != "rviz" and moveit and self.ready("mode"),
            "tag": operational and self.mode != "tag" and moveit and tracker and self.ready("mode"),
            "approach": operational and self.mode != "tag_approach" and moveit and tracker and self.ready("approach"),
            "arm102": operational and now - self.arm102_at <= .8 and self.arm102_phase == "ready" and moveit and self.ready("arm102"),
            "zero": self.mode == "disabled" and feedback and not busy and self.ready("zero"),
            "undo": self.mode == "disabled" and feedback and not busy and self.ready("undo"),
            "target": self.mode in TARGET_EDIT_MODES and not busy and tracker,
            "speed": self.speed_supported and self.mode in TRACKING and tracker and not busy,
            "open_rviz": True,
            "parameters": self.mode != "tag_approach" and not busy,
        }, busy

    def camera(self, now):
        message = self.vision.image()
        if message is None:
            return None
        # Raw/AprilTag and YOLO previews can share a capture timestamp. Cache
        # the actual ROS message so a later annotated image replaces the fallback.
        key = (id(message), message.header.frame_id, message.header.stamp.sec, message.header.stamp.nanosec)
        if self.preview_key == key:
            return self.preview
        if getattr(message, "format", "") == "jpeg":
            self.preview = "data:image/jpeg;base64," + base64.b64encode(bytes(message.data)).decode("ascii")
            self.preview_key = key
            return self.preview
        channels = {"bgr8": 3, "rgb8": 3, "mono8": 1}.get(message.encoding)
        if not channels or min(message.width, message.height, message.step) <= 0:
            return None
        try:
            rows = np.frombuffer(bytes(message.data), dtype=np.uint8).reshape(message.height, message.step)
            frame = rows[:, :message.width * channels].reshape(message.height, message.width, channels)
            if message.encoding == "rgb8":
                frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
            scale = min(1., 960 / message.width)
            frame = cv2.resize(frame, (max(1, int(message.width * scale)), max(1, int(message.height * scale))))
            success, encoded = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 75])
            if not success:
                return None
            self.preview = "data:image/jpeg;base64," + base64.b64encode(encoded).decode("ascii")
            self.preview_key = key
            return self.preview
        except (ValueError, cv2.error):
            return None

    def phase(self, now):
        arm102_link = now - self.arm102_at <= .8
        arm102_ready = arm102_link and self.arm102_phase == "ready"
        phase = "从上方选择控制模式" if self.mode == "hold" else MODES.get(self.mode, "等待驱动连接")
        phase_color = MUTED
        if self.mode in TRACKING:
            code, _, detail = self.tracking.partition(" ")
            phase = PHASES.get(code, code) if code and now - self.tracking_at <= 0.8 else "等待追踪反馈"
            if code == "current_pose_collision" and detail and now - self.tracking_at <= 0.8:
                phase = f"{phase}（{detail}）"
            if code == "detour_no_path" and detail and now - self.tracking_at <= 0.8:
                phase = f"{phase} · {DETOUR_REASONS.get(detail, detail)}"
            if code in {"waiting_step_feedback", "detour_paused"} and now - self.tracking_at <= 0.8:
                tokens = detail.split()
                if tokens and tokens[0].startswith("reason="):
                    reason = tokens[0][7:]
                    reasons = [FEEDBACK_REASONS[value] for value in reason.split("+") if value in FEEDBACK_REASONS]
                    if reasons:
                        phase += " · " + "、".join(reasons)
                    fields = dict(token.split("=", 1) for token in tokens[1:] if "=" in token)
                    if reason == "detour_image_bounds" and "offset_px" in fields and "limit_px" in fields:
                        phase += f"（{fields['offset_px']} / {fields['limit_px']} px）"
                    elif reason == "detour_range_bounds" and "distance_mm" in fields and "limits_mm" in fields:
                        phase += f"（{fields['distance_mm']} mm，允许 {fields['limits_mm']} mm）"
                    elif reason == "detour_joint_bounds" and "limits_deg" in fields:
                        joint = next((name for name in ARM if name in fields), None)
                        if joint is not None:
                            phase += f"（{joint} {fields[joint].removesuffix('deg')}°，允许 {fields['limits_deg']}°）"
            if code in {"limited", "approach_limited", "range_progress_unverified", "current_pose_collision",
                        "aim_path_collision", "aim_ik_limited", "aim_progress_unverified", "detour_no_path", "detour_paused",
                        "waiting_step_feedback"}:
                phase_color = AMBER
            elif code in {"centered", "tracking", "approaching", "aligning_approach", "nearby", "confirming_nearby", "at_standoff",
                          "detour_planning", "detouring", "detour_complete"}:
                phase_color = CYAN
        elif self.mode == "arm102":
            phase = ARM102_PHASES.get(self.arm102_phase, "等待 Arm 102 输入") if arm102_link else "Arm 102 跟随节点离线 · 保持姿态"
            phase_color = CYAN if self.arm102_phase in {"following", "referenced"} and arm102_link else AMBER
        elif self.mode in {"hold", "rviz"}:
            phase = "Arm 102 已连接" if arm102_ready else "Arm 102 待连接"
        elif self.mode == "read_only":
            phase = "正在准备真机控制驱动"
        if self.drive_notice and self.mode in {"hold", "fault"}:
            phase, phase_color = self.drive_notice, RED if self.mode == "fault" else AMBER
        return phase, phase_color

    def state(self, include_image=True):
        now = time.monotonic()
        target = load_target(self.default_target)
        if target != self.target:
            self.target = target
            self.detections = None
        allowed, busy = self.availability(now)
        feedback = now - self.joints_at <= .6
        detection = None
        if now - self.detections_at <= .6:
            try:
                _, _, values = tag_observation(self.detections, target, self.detections_at, self.size, self.focal)
                item = next(item for item in self.detections.detections if item.id == target.target_id)
                roll = edge_roll([(corner.x, corner.y) for corner in item.corners])
                measured_distance = float(values[0])
                if self.mode == "tag_approach" and now - self.tracking_at <= .8:
                    for token in self.tracking.split():
                        if token.startswith("distance_mm="):
                            value = float(token.split("=", 1)[1])
                            if math.isfinite(value):
                                measured_distance = value
                detection = {"distance": measured_distance, "roll": math.degrees(roll),
                    "offsetX": item.center.x - self.detections.image_width / 2,
                    "offsetY": item.center.y - self.detections.image_height / 2}
            except (ValueError, StopIteration):
                pass
        phase, phase_color = self.phase(now)
        return {
            "mode": self.mode, "modeLabel": MODES.get(self.mode, "等待驱动连接"),
            "phase": phase, "phaseColor": phase_color, "notice": self.notice, "noticeColor": self.notice_color,
            "busy": busy, "allowed": allowed, "feedback": feedback,
            "returningZero": bool((self.planned_motion is not None and self.planned_motion.snapshot is None)
                or (self.command is not None and self.command.next_command is not None
                    and self.command.next_command[0] == "return_zero")),
            "moveit": self.collision.service_is_ready(), "image": self.camera(now) if include_image else None,
            "vision": self.vision.state(),
            "handling": self.handling.state(),
            "joints": [math.degrees(self.joints[name]) if feedback else None for name in ARM],
            "target": {"family": target.family, "id": target.target_id}, "detection": detection,
            "settings": {"size": self.size, "distance": self.distance, "speed": self.speed},
            "maxSpeed": MAX_TAG_SPEED_DEG_S, "speedSupported": self.speed_supported,
            "families": TAG_FAMILY_MAX_IDS,
        }

    @staticmethod
    def number(request, name, low, high):
        value = request.get(name)
        if type(value) not in {float, int} or not math.isfinite(value) or not low <= value <= high:
            raise ValueError(f"{name} 必须在 {low}–{high} 范围内")
        return float(value)

    def parameters(self, settings, transition=None, key="params"):
        self.submit(key, SetParametersAtomically.Request(parameters=[
            Parameter(name, value=value).to_parameter_msg() for name, value in settings.items()
        ]), transition)

    def execute(self, request):
        action = request.get("action")
        if action == "cycle_state": return self.handling.state()
        if action == "cycle_prepare": return self.handling.prepare(request)
        if action == "cycle_begin": return self.handling.begin(request)
        if action == "cycle_stop": return self.handling.stop(run_id=request.get("runId"))
        if action == "cycle_reset": return self.handling.reset()
        if action in {"hold", "detach", "disable"} and getattr(self, "handling", None) and self.handling.active:
            self.handling.stop()
            if action == "disable": self.command = self.send("disable", Trigger.Request())
            return {"accepted": True}
        if getattr(self, "handling", None) and self.handling.active and action not in {
                "state", "camera_frame", "vision_state", "camera_list", "camera_resolutions", "can_list", "calibration_state"}:
            raise ValueError("取放任务执行中，请先停止任务")
        if action == "calibration_state": return self.locations.state(self)
        if action == "calibration_begin": return self.locations.begin(self, request)
        if action == "calibration_preview": return self.locations.capture(self, request)
        if action == "calibration_save": return self.locations.save(self, request)
        if action in {"camera_list", "camera_select", "camera_resolutions", "camera_resolution", "vision_state", "yolo_enable", "camera_view_set"}:
            return self.vision.request(request)
        if action in {"can_list", "can_select"}:
            return self.can.request(request)
        if action == "camera_frame":
            image = self.camera(time.monotonic())
            key = self.preview_key if image else None
            return {"image": image, "frameId": ":".join(map(str, key)) if key else ""}
        if action == "state":
            if type(request.get("includeImage", True)) is not bool: raise ValueError("includeImage 必须为布尔值")
            return self.state(include_image=request.get("includeImage", True))
        if action == "detach":
            if (self.planned_motion is not None or self.snapshot_job is not None or self.approach_check is not None
                    or (self.command and self.command.next_command and self.command.next_command[0] in {"return_zero", "snapshot_motion"})):
                self.halt()
            return {"accepted": True}
        allowed, _ = self.availability(time.monotonic())
        if not allowed.get(action):
            raise ValueError("当前状态不允许此操作，请检查连接、控制模式和进行中的任务")
        if action in {"enable", "disable", "arm102", "undo"}:
            self.submit(action, Trigger.Request())
        elif action == "hold":
            self.halt()
        elif action == "return_zero":
            self.request_return_zero()
        elif action == "rviz_mode":
            self.submit("mode", SetBool.Request(data=False))
        elif action == "open_rviz":
            if self.rviz_process is None or self.rviz_process.poll() is not None:
                launchers = self.share / "launchers"
                self.rviz_process = subprocess.Popen([str(launchers / "desktop-control.sh"), "real-view"], cwd=launchers)
        elif action == "zero":
            joint = request.get("joint")
            if joint not in (*ARM, "all"):
                raise ValueError("请选择关节或全部六轴")
            self.submit("zero", SetZero.Request(joint_name=joint))
        elif action == "target":
            target = TargetTag(request.get("family"), request.get("id")).require_id()
            self.parameters({"family": target.family, "target_id": target.target_id}, key="target")
        elif action == "speed":
            self.speed = self.number(request, "speed", 1, MAX_TAG_SPEED_DEG_S)
            self.parameters({"max_joint_speed_deg_s": self.speed})
        elif action in {"tag", "approach", "snapshot"}:
            size = self.number(request, "size", 10, 300)
            distance = self.number(request, "distance", 100, 800)
            speed = self.number(request, "speed", 1, MAX_TAG_SPEED_DEG_S)
            refine = request.get("refine", False)
            if action == "snapshot" and type(refine) is not bool:
                raise ValueError("refine 必须为布尔值")
            self.size, self.distance, self.speed = size, distance, speed
            if action == "snapshot":
                self.capture_snapshot(load_target(self.default_target), self.size, self.distance, self.focal, self.speed, refine)
            else:
                settings = {"max_joint_speed_deg_s": self.speed} if self.speed_supported else {}
                transition = ("mode", SetBool.Request(data=True))
                if action == "approach":
                    settings.update(approach_tag_size_mm=self.size, approach_standoff_mm=self.distance)
                    transition = ("approach", Trigger.Request())
                if settings:
                    self.parameters(settings, transition)
                else:
                    self.submit(*transition)
        return {"accepted": True}
