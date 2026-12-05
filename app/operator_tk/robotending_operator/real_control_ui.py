"""Jetson desktop panel for the physical ROS 2 arm."""

from collections import deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import math
from pathlib import Path
import subprocess
import time
import tkinter as tk
from tkinter import messagebox, ttk

from PIL import Image as PillowImage, ImageTk
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from moveit_msgs.srv import GetStateValidity
from rclpy.action import ActionClient
from rcl_interfaces.srv import DescribeParameters, SetParametersAtomically
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rebotarm_apriltag_msgs.msg import AprilTagFrame
from rebotarm_msgs.srv import SetZero
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
import yaml

from robotending_core.vision.camera_calibration import estimate_tag_pose
from robotending.arm.contract import arm_description, joint_limits
from robotending.approach.snapshot_approach import Snapshot, camera_model, snapshot_goal
from robotending_core.vision.tag_families import TAG_FAMILY_MAX_IDS
from robotending_core.vision.target_tag import TARGET_EDIT_MODES, TargetTag, load_target
from robotending_core.approach.whole_arm_approach import edge_roll
from robotending_core.arm.tracking_limits import DEFAULT_TAG_SPEED_DEG_S, MAX_TAG_SPEED_DEG_S
from robotending_core.vision.visual_servo import MIN_RELIABLE_TAG_PX, ServoConfig, TagMeasurement



ARM = tuple(f"joint{i}" for i in range(1, 7))
ACTIVE = {"hold", "rviz", "tag", "tag_approach", "arm102"}
TRACKING = {"tag", "tag_approach"}
MUTATING = {"enable", "mode", "approach", "arm102"}
MODES = {
    "hold": "保持姿态", "rviz": "RViz 手动", "tag": "Tag 对中", "tag_approach": "整臂接近",
    "disabled": "驱动失能", "read_only": "只读", "fault": "驱动故障",
    "arm102": "reBot Arm 102",
}
PHASES = {
    "waiting_tag": "等待 Tag · 重现后继续", "waiting_stable_tag": "等待 Tag 稳定",
    "waiting_stable_range": "等待测距稳定", "waiting_collision_check": "等待碰撞检查",
    "waiting_joint_feedback": "等待关节反馈", "waiting_camera_pose": "等待相机位姿",
    "waiting_approach_configuration": "请设置黑框边长和停留距离",
    "waiting_step_feedback": "步进反馈超时", "centered": "Tag 已对中",
    "tracking": "整臂 IK 正在对中", "approaching": "正根据 Tag 测距接近", "at_standoff": "已到停止区 · 保持姿态",
    "aligning_approach": "整臂 IK 对齐并接近",
    "nearby": "已到附近 · 保持姿态", "confirming_nearby": "已进入附近范围 · 等待稳定",
    "inside_standoff": "Tag 距离过近 · 保持姿态", "limited": "对中受限",
    "approach_limited": "接近受限 · 当前姿态无可执行步进",
    "range_progress_unverified": "接近已暂停 · 测距未确认有效前进", "disabled": "等待启动",
    "current_pose_collision": "当前姿态有自碰撞 · 保持姿态",
    "aim_path_collision": "对中步进被碰撞检查拒绝",
    "aim_ik_limited": "对中受限 · 当前关节范围内无有效 IK 步进",
    "aim_progress_unverified": "对中已暂停 · 图像偏差未改善",
    "waiting_detour_planner": "等待 MoveIt 换角度规划服务",
    "checking_approach_segment": "正在检查分段接近路径",
    "waiting_rebase_feedback": "等待关节稳定后继续接近",
    "approach_rebased": "已确认本段进展 · 继续接近",
    "detour_planning": "正在搜索无碰撞的观察角度",
    "detouring": "正沿检查过的路径换角度",
    "detour_complete": "已换角度 · 继续 Tag 对中",
    "detour_no_path": "当前关节行程内未找到可用绕行路径",
    "detour_paused": "换角度已暂停",
}
FEEDBACK_REASONS = {
    "joint": "关节未稳定到位", "tag": "画面不稳定", "range": "测距不稳定",
    "observation_changed": "Tag 反馈变化超出范围", "observation_or_bounds": "Tag 反馈或关节位置超出范围",
    "detour_joint_bounds": "关节超出本次绕行范围",
    "detour_image_bounds": "Tag 偏离画面中心过多",
    "detour_range_bounds": "Tag 距离超出绕行范围",
    "rebase_timeout": "分段切换未收到驱动确认",
}
DETOUR_REASONS = {
    "roll_limit": "该路径会增大横滚偏差",
    "moveit_error=99999": "MoveIt 未找到满足条件的目标姿态",
    "planner_timeout": "MoveIt 规划超时",
    "planner_error": "MoveIt 规划服务返回错误",
    "rejected_path": "规划路径超出运动保护范围",
    "detour_image_bounds": "绕行路径上的 Tag 偏移超出允许范围",
    "detour_range_bounds": "绕行路径上的 Tag 距离超出允许范围",
    "joint_limit_margin": "关节已到本次行程边缘",
    "segment_budget": "已用完本次分段行程",
    "rebase_unavailable": "真机驱动的分段行程服务未连接",
}
ARM102_PHASES = {
    "ready": "Arm 102 已连接",
    "waiting_input": "等待 Arm 102 输入 · 保持姿态",
    "waiting_feedback": "等待 B601-DM 关节反馈",
    "waiting_collision_check": "等待碰撞检查",
    "referenced": "已对齐当前姿态 · 可移动 Arm 102",
    "following": "正在跟随 Arm 102",
    "travel_limited": "已达本次遥控行程上限",
    "collision": "步进被碰撞检查拒绝",
}

BG, PANEL, INSET = "#101720", "#182431", "#101a25"
TEXT, MUTED, LINE = "#edf3f7", "#a2b2c2", "#2b3c4e"
CYAN, AMBER, RED = "#72e4d7", "#ffd18a", "#ff9b9a"
FONT = "Noto Sans CJK SC"
RETURN_ZERO_TOLERANCE = math.radians(0.6)


def zero_goal(limits):
    goal = MoveGroup.Goal()
    request = goal.request
    request.group_name = "arm"
    request.start_state.is_diff = True
    request.num_planning_attempts = 3
    request.allowed_planning_time = 5.0
    request.max_velocity_scaling_factor = 0.25
    request.max_acceleration_scaling_factor = 0.25
    for joint, (lower, upper) in zip(ARM, limits, strict=True):
        if not lower <= 0.0 <= upper:
            raise ValueError(f"{joint} 的标定零点超出有效关节限位。")
        request.path_constraints.joint_constraints.append(JointConstraint(
            joint_name=joint, position=(lower + upper) / 2, tolerance_above=(upper - lower) / 2,
            tolerance_below=(upper - lower) / 2, weight=1.0,
        ))
    request.goal_constraints = [Constraints(joint_constraints=[
        JointConstraint(joint_name=joint, position=0.0, tolerance_above=min(0.0005, upper),
                        tolerance_below=min(0.0005, -lower), weight=1.0)
        for joint, (lower, upper) in zip(ARM, limits, strict=True)
    ])]
    goal.planning_options.planning_scene_diff.is_diff = True
    goal.planning_options.planning_scene_diff.robot_state.is_diff = True
    return goal


@dataclass
class Call:
    key: str
    client: object
    future: object
    deadline: float
    next_command: tuple | None = None
    announce: bool = True


@dataclass
class PlannedMotion:
    future: object
    deadline: float
    handle: object | None = None
    canceled: bool = False
    snapshot: Snapshot | None = None
    progress_pose: np.ndarray | None = None
    execution_limit: float = 0.
    settle_until: float | None = None


@dataclass
class ApproachCheck:
    target: TargetTag
    size: float
    distance: float
    focal: float
    speed: float
    refine: bool
    corrections: int = 0
    previous_error: float = math.inf
    finished_at: float | None = None


def tag_observation(message, target, stamp, size, focal):
    if message is None or not message.frame_valid or message.family != target.family:
        raise ValueError("等待目标 Tag。")
    matches = [item for item in message.detections if item.id == target.target_id]
    if len(matches) != 1 or matches[0].size_px < MIN_RELIABLE_TAG_PX:
        raise ValueError("需要一个清晰的目标 Tag。")
    item = matches[0]
    corners = [(p.x, p.y) for p in item.corners]
    measure = TagMeasurement.from_dict(dict(id=item.id, family=message.family, center=(item.center.x,item.center.y),
        corners=corners, size_px=item.size_px, timestamp=stamp,
        image_width=message.image_width, image_height=message.image_height))
    rotation, position = estimate_tag_pose(ServoConfig(tag_size_mm=size, focal_length_px=focal), measure)
    roll = edge_roll(corners)
    if roll is None:
        raise ValueError("Tag 横滚角不可用。")
    return rotation, position, np.array([np.linalg.norm(position)*1000,
        math.hypot(item.center.x-message.image_width/2, item.center.y-message.image_height/2),
        abs(math.degrees(roll))])


class Monitor(Node):
    def __init__(self):
        super().__init__("rebotarm_desktop_control")
        self.mode = ""
        self.drive_notice = ""
        self.joints = {}
        self.joints_at = self.detections_at = self.image_at = self.tracking_at = -math.inf
        self.detections = self.image = None
        self.tracking = ""
        self.arm102_phase, self.arm102_at = "", -math.inf
        self.notice = ""
        self.notice_color = MUTED
        self.command = self.stop_call = None
        self.stop_after_command = False
        self.planned_motion = None
        self.snapshot_job = None
        self.approach_check = None
        self.end_frames = deque(maxlen=3)
        self.snapshot_worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="snapshot-ik")
        self.joint_history = deque(maxlen=20)
        self.speed_supported = False
        self.speed_check = None
        self.next_speed_check = 0.0
        self.service_clients = {
            "enable": self.create_client(Trigger, "/rebotarm/enable"),
            "hold": self.create_client(Trigger, "/rebotarm/hold"),
            "disable": self.create_client(Trigger, "/rebotarm/disable"),
            "mode": self.create_client(SetBool, "/rebotarm/use_tag_tracking"),
            "approach": self.create_client(Trigger, "/rebotarm/use_tag_approach"),
            "arm102": self.create_client(Trigger, "/rebotarm/use_arm102"),
            "params": self.create_client(SetParametersAtomically, "/rebotarm_tag_tracking/set_parameters_atomically"),
            "zero": self.create_client(SetZero, "/rebotarm/set_zero"),
            "undo": self.create_client(Trigger, "/rebotarm/undo_zero"),
        }
        self.service_clients["target"] = self.service_clients["params"]
        self.collision = self.create_client(GetStateValidity, "/check_state_validity")
        self.motion_action = ActionClient(self, MoveGroup, "/move_action")
        self.speed_description = self.create_client(DescribeParameters, "/rebotarm_tag_tracking/describe_parameters")
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/rebotarm/control_mode", self.on_mode, retained)
        self.create_subscription(String, "/rebotarm/drive_notice", self.on_drive_notice, retained)
        self.create_subscription(String, "/rebotarm/tag_tracking/status", self.on_tracking, 1)
        self.create_subscription(String, "/rebotarm/arm102/status", self.on_arm102, 1)
        self.create_subscription(JointState, "/rebotarm/joint_states", self.on_joints, qos_profile_sensor_data)
        self.create_subscription(AprilTagFrame, "/rebotarm/apriltag/detections", self.on_frame, qos_profile_sensor_data)
        self.create_subscription(Image, "/rebotarm/apriltag/image", self.on_image, qos_profile_sensor_data)

    def on_mode(self, message):
        self.mode = message.data
        if self.approach_check and self.approach_check.finished_at is not None and self.mode not in {"hold","rviz"}:
            self.approach_check = None
        if self.mode != "hold" and self.snapshot_job is not None:
            self.snapshot_job[0].cancel()
            self.snapshot_job = None
        if self.mode != "rviz":
            self.cancel_motion()

    def on_drive_notice(self, message):
        self.drive_notice = message.data

    def on_tracking(self, message):
        self.tracking = message.data
        self.tracking_at = time.monotonic()

    def on_arm102(self, message):
        self.arm102_phase, self.arm102_at = message.data, time.monotonic()

    def recent_stamp(self, stamp):
        age = (self.get_clock().now() - Time.from_msg(stamp)).nanoseconds / 1e9
        return time.monotonic() - max(0.0, age) if -0.05 <= age <= 0.6 else -math.inf

    def on_joints(self, message):
        positions = dict(zip(message.name, message.position))
        if all(name in positions and math.isfinite(positions[name]) for name in ARM):
            self.joints = positions
            self.joints_at = self.recent_stamp(message.header.stamp)
            self.joint_history.append((self.joints_at, np.array([positions[n] for n in ARM])))

    def on_frame(self, message):
        self.detections = message
        self.detections_at = self.recent_stamp(message.header.stamp)

    def on_image(self, message):
        self.image = message
        self.image_at = self.recent_stamp(message.header.stamp)

    def ready(self, key):
        return self.service_clients[key].service_is_ready()

    def tell(self, notice, color=MUTED):
        self.notice, self.notice_color = notice, color

    def send(self, key, request, next_command=None, *, announce=True):
        client = self.service_clients[key]
        if not client.service_is_ready():
            self.tell(f"ROS 2 服务未就绪：{client.srv_name}", AMBER)
            return None
        return Call(key, client, client.call_async(request), time.monotonic() + 4.0, next_command, announce)

    def submit(self, key, request, next_command=None):
        if self.command is None and self.stop_call is None and self.planned_motion is None:
            self.command = self.send(key, request, next_command)
            if self.command is not None:
                self.tell("等待驱动确认…")

    def halt(self):
        self.approach_check = None
        if self.snapshot_job is not None:
            self.snapshot_job[0].cancel()
            self.snapshot_job = None
        if self.command is not None:
            self.command.next_command = None
            self.stop_after_command = self.command.key in MUTATING
        self.cancel_motion()
        if self.stop_call is None:
            self.stop_call = self.send("hold", Trigger.Request())
            if self.stop_call is not None:
                self.tell("正在请求保持当前位置…", AMBER)

    def cancel_motion(self):
        job = self.planned_motion
        if job is not None and not job.canceled:
            job.canceled = True
            job.deadline = time.monotonic() + 5.0
            if job.handle is not None:
                job.handle.cancel_goal_async()
            else:
                job.future.add_done_callback(self.cancel_late_goal)

    @staticmethod
    def cancel_late_goal(future):
        if future.exception() is None:
            handle = future.result()
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()

    def request_return_zero(self):
        if self.mode not in ACTIVE or time.monotonic() - self.joints_at > 0.6:
            self.tell("归零需要已使能的驱动和实时关节反馈。", AMBER)
            return
        if not self.motion_action.server_is_ready():
            self.tell("MoveIt 尚未就绪。", AMBER)
            return
        try:
            goal = zero_goal(joint_limits())
        except ValueError as exc:
            self.tell(str(exc), RED)
            return
        # The driver holds the measured pose before switching to trajectory control.
        self.submit("mode", SetBool.Request(data=False), ("return_zero", goal))

    def capture_snapshot(self, target, size, distance, focal, speed, refine=False, *, correction=False):
        now = time.monotonic()
        message = self.detections
        if (self.mode != "hold" or message is None or not message.frame_valid
                or now - self.detections_at > .25 or now - self.joints_at > .25):
            raise ValueError("请先保持姿态，等待实时关节和目标画面后再测量。")
        history = [(t,q) for t,q in self.joint_history if now - .45 <= t <= now]
        if (len(history) < 3 or history[-1][0]-history[0][0] < .15
                or np.max(np.ptp([q for _,q in history], axis=0)) > math.radians(.15)):
            raise ValueError("请等待机械臂静止后再测量。")
        stamp, joints = min(history, key=lambda item: abs(item[0]-self.detections_at))
        if abs(stamp-self.detections_at) > .08:
            raise ValueError("关节反馈与图像时间不一致。")
        rotation, position, observed = tag_observation(message, target, stamp, size, focal)
        if not correction:
            self.approach_check = None
            if abs(observed[0]-distance) <= 5 and observed[1] <= 6 and observed[2] <= 3:
                self.tell(f"目标已到位，视觉测距 {observed[0]:.0f} mm。", CYAN)
                return
        snap = Snapshot.capture(self.snapshot_model, joints, position, rotation, distance/1000, focal, size/1000)
        limits = self.snapshot_limits
        if correction:
            radius = math.radians(15)
            limits = [(max(lo,q-radius), min(hi,q+radius)) for q,(lo,hi) in zip(joints,limits)]
        else:
            self.approach_check = ApproachCheck(target,size,distance,focal,speed,refine)
        fine_motion = correction or abs(observed[0]-distance) <= 10
        future = self.snapshot_worker.submit(snapshot_goal, snap, self.snapshot_model, joints, limits, speed,
                                             fine_motion=fine_motion)
        self.snapshot_job = future, snap, joints
        self.tell(f"已锁定目标，测距 {np.linalg.norm(position)*1000:.0f} mm，正在解算整臂 IK。")

    def snapshot_start_valid(self, start):
        return (time.monotonic()-self.joints_at < .3
                and np.max(np.abs(np.array([self.joints[n] for n in ARM])-start)) < math.radians(.25))

    def poll_snapshot(self):
        if self.approach_check and self.approach_check.finished_at is not None:
            self.check_endpoint(time.monotonic())
        if self.snapshot_job is None:
            return
        future, snap, start = self.snapshot_job
        if not future.done():
            return
        self.snapshot_job = None
        try:
            goal = future.result()
            if self.mode != "hold" or not self.snapshot_start_valid(start):
                raise ValueError("测量后起点已改变，请重新测量。")
            self.submit("mode", SetBool.Request(data=False), ("snapshot_motion", (goal, snap, start)))
        except Exception as exc:
            self.approach_check = None
            self.tell(str(exc), AMBER)

    def check_endpoint(self, now):
        check = self.approach_check
        if now - check.finished_at > 3.:
            self.approach_check = None
            self.tell("轨迹已结束，停车后未取得稳定的目标和关节反馈，到位未确认。", AMBER)
            return
        if self.mode != "hold" or self.stop_call is not None or self.command is not None:
            return
        stamp = self.detections_at
        if (stamp < check.finished_at + .25 or now-stamp > .25
                or (self.end_frames and stamp <= self.end_frames[-1][0])):
            return
        history = [(t,q) for t,q in self.joint_history if now-.45 <= t <= now]
        if (now-self.joints_at > .25 or len(history)<3 or history[-1][0]-history[0][0]<.15
                or np.max(np.ptp([q for _,q in history],axis=0)) > math.radians(.15)):
            return
        try:
            _, _, observed = tag_observation(self.detections, check.target, stamp, check.size, check.focal)
        except ValueError:
            self.end_frames.clear()
            return
        self.end_frames.append((stamp, observed))
        values = np.array([v for _,v in self.end_frames])
        if (len(values)<3 or stamp-self.end_frames[0][0]>.45
                or np.any(np.ptp(values,axis=0) > [3.,4.,2.])):
            return
        distance, center, roll = np.median(values,axis=0)
        error = max(abs(distance-check.distance)/5,center/6,roll/3)
        detail = f"视觉测距 {distance:.0f} mm（目标 {check.distance:.0f} mm），偏心 {center:.0f} px，横滚误差 {roll:.1f}°。"
        check.finished_at = None
        if error <= 1:
            self.approach_check = None
            self.tell("已到位。" + detail, CYAN)
            return
        if (check.refine and check.corrections < 3 and distance >= check.distance-5
                and error < check.previous_error-.15):
            try:
                self.capture_snapshot(check.target,check.size,check.distance,check.focal,
                                      min(3.,check.speed),correction=True)
                check.previous_error = error
                check.corrections += 1
                self.tell(f"停车复测，正在规划第 {check.corrections} 次微调。" + detail)
                return
            except ValueError as exc:
                detail += str(exc)
        self.approach_check = None
        self.tell("已保持，尚未到位。" + detail, AMBER)

    def send_planned_motion(self, goal, snapshot=None):
        self.planned_motion = PlannedMotion(self.motion_action.send_goal_async(goal), time.monotonic() + 8.0, snapshot=snapshot)
        self.tell("正在规划单次接近路径…" if snapshot else "正在规划归零路径…")

    def poll_motion(self, now):
        job = self.planned_motion
        if job is None:
            return
        if not job.future.done():
            if (job.handle is not None and not job.canceled and now-self.joints_at < .25
                    and job.progress_pose is not None):
                q = np.array([self.joints[n] for n in ARM])
                if np.max(np.abs(q-job.progress_pose)) >= math.radians(.5):
                    job.progress_pose = q
                    job.deadline = min(now + 105., job.execution_limit)
            if now >= job.deadline:
                if job.canceled:
                    self.planned_motion = None
                else:
                    self.halt()
                    self.tell("规划运动超时，已请求保持姿态。", AMBER)
            return
        if job.canceled:
            self.planned_motion = None
            return
        try:
            response = job.future.result()
            if job.handle is None:
                if not response.accepted:
                    raise RuntimeError("MoveIt 拒绝了运动请求。")
                job.handle = response
                job.future = job.handle.get_result_async()
                job.deadline = now + 105.0
                # Hardware accepts at most 90 s of planned path time. Include planning and action handoff.
                job.execution_limit = now + 5.*90. + 20.
                if now-self.joints_at < .25:
                    job.progress_pose = np.array([self.joints[n] for n in ARM])
                self.tell("正在按锁定目标规划并接近。" if job.snapshot else "正在检查并执行低速归零。")
                return
            result = response.result.error_code
            if result.val != MoveItErrorCodes.SUCCESS:
                if result.val == MoveItErrorCodes.TIMED_OUT:
                    raise RuntimeError("轨迹执行超时，已请求保持。目标尚未到达。")
                raise RuntimeError(f"运动未完成，MoveIt 错误码 {result.val}。")
            if job.snapshot is not None:
                # Hold commands latch the measured pose. Let the final setpoint settle first.
                if job.settle_until is None:
                    job.settle_until = now + .8
                if now < job.settle_until:
                    return
                q = np.array([self.joints[n] for n in ARM])
                sample = job.snapshot.features(self.snapshot_model, q)
                if now - self.joints_at > .6 or sample is None or not self.approach_check:
                    raise ValueError("轨迹结束，到位未确认。")
                self.approach_check.finished_at = now
                self.end_frames.clear()
                self.tell(f"轨迹结束，关节模型估算 {(job.snapshot.standoff+sample[0][2])*1000:.0f} mm，等待停车复测。")
            elif now - self.joints_at > 0.6 or any(abs(self.joints[name]) > RETURN_ZERO_TOLERANCE for name in ARM):
                raise RuntimeError("路径已执行，关节反馈尚未确认到达零点。")
            else:
                self.tell("已回到标定零点（±0.6°）。", CYAN)
        except Exception as exc:
            self.approach_check = None
            self.tell(str(exc), RED)
        self.planned_motion = None
        if self.mode == "rviz" and self.stop_call is None:
            self.stop_call = self.send("hold", Trigger.Request(), announce=False)

    def complete(self, call):
        if not call.future.done():
            call.client.remove_pending_request(call.future)
            self.tell(f"请求超时：{call.client.srv_name}。请核对实际模式。", AMBER)
            return False
        try:
            response = call.future.result()
        except Exception as exc:
            self.tell(f"ROS 2 请求失败：{exc}", RED)
            return False
        if call.key in {"params", "target"}:
            if not response.result.successful:
                label = "目标 Tag 未保存" if call.key == "target" else "追踪参数未应用"
                self.tell(f"{label}：{response.result.reason}", AMBER)
            elif call.key == "target":
                self.tell("目标 Tag 已保存。对准新 Tag 后可选择追踪模式。", CYAN)
            elif call.next_command is None:
                self.tell("追踪参数已应用。", CYAN)
            return response.result.successful
        detail = MODES.get(response.message, response.message)
        if not response.success or (call.key == "hold" and response.message == "fault"):
            self.tell(f"驱动回复：{detail}", RED)
        elif not call.announce:
            pass
        elif call.key in {"zero", "undo"}:
            self.tell(detail, CYAN)
        else:
            self.tell(f"驱动已确认 · {detail}", CYAN)
        return response.success

    def poll_calls(self, now):
        if self.stop_call is not None and (self.stop_call.future.done() or now >= self.stop_call.deadline):
            call, self.stop_call = self.stop_call, None
            self.complete(call)
        if self.command is not None and (self.command.future.done() or now >= self.command.deadline):
            call, self.command = self.command, None
            success = self.complete(call)
            if self.stop_after_command:
                # The mode request may have reached the driver after the first hold.
                self.stop_after_command = False
                if self.stop_call is not None:
                    self.stop_call.client.remove_pending_request(self.stop_call.future)
                self.stop_call = self.send("hold", Trigger.Request())
            elif success and call.next_command is not None:
                key, request = call.next_command
                if key == "snapshot_motion":
                    goal, snap, start = request
                    if self.snapshot_start_valid(start):
                        self.send_planned_motion(goal, snap)
                    else:
                        self.halt()
                        self.tell("起点反馈发生变化，请重新测量。", AMBER)
                elif key == "return_zero":
                    self.send_planned_motion(request)
                else:
                    self.submit(key, request)

    def poll_speed_support(self, now):
        if self.speed_check is not None:
            future, deadline = self.speed_check
            if future.done():
                response = future.result() if future.exception() is None else None
                self.speed_supported = bool(response and response.descriptors and
                    response.descriptors[0].additional_constraints == "Applies to each new tracking waypoint at runtime.")
                self.speed_check = None
            elif now >= deadline:
                self.speed_description.remove_pending_request(future)
                self.speed_supported = False
                self.speed_check = None
        elif not self.speed_description.service_is_ready():
            self.speed_supported = False
        elif now >= self.next_speed_check:
            request = DescribeParameters.Request(names=["max_joint_speed_deg_s"])
            self.speed_check = self.speed_description.call_async(request), now + 2.0
            self.next_speed_check = now + 3.0


def label(parent, string="", *, color=TEXT, background=PANEL, size=11, bold=False, **options):
    return tk.Label(parent, text=string, fg=color, bg=background, anchor="w",
                    font=(FONT, size, "bold" if bold else "normal"), **options)


def button(parent, string, command, *, color=TEXT, background=INSET):
    return tk.Button(parent, text=string, command=command, fg=color, bg=background,
                     activeforeground=TEXT, activebackground=LINE, disabledforeground="#68798b",
                     font=(FONT, 11, "bold"), relief="flat", borderwidth=0,
                     highlightthickness=1, highlightbackground=background, highlightcolor=CYAN,
                     cursor="hand2", padx=12, pady=7)


class ControlPanel:
    def __init__(self, window, monitor, executor):
        self.window, self.ros, self.executor = window, monitor, executor
        config = yaml.safe_load((Path(get_package_share_directory("robotending")) / "config/real-tag-params.yaml").read_text())["/**"]["ros__parameters"]
        description = arm_description()
        monitor.snapshot_model = camera_model(description, ARM, config)
        monitor.snapshot_limits = joint_limits(description)
        self.default_target = TargetTag(config.get("family", "25h9"), config.get("target_id", 0))
        self.target = self.default_target
        self.target_checked_at = -math.inf
        self.focal = float(config.get("focal_length_px", 520.0))
        self.size_mm = tk.StringVar(value=f"{config.get('tag_size_mm', 40):g}")
        self.standoff_mm = tk.StringVar(value="100")
        self.speed = tk.DoubleVar(value=float(config.get("max_joint_speed_deg_s", DEFAULT_TAG_SPEED_DEG_S)))
        self.rviz_process = self.zero_window = self.target_window = None
        self.last_image, self.preview, self.preview_key = None, None, None
        self.range_key = self.range_mm = None
        self.refresh_at = 0.0

        window.title("ReBot · 真机控制")
        window.protocol("WM_DELETE_WINDOW", self.close)
        window.configure(bg=BG)
        width = min(1180, window.winfo_screenwidth() - 36)
        height = min(810, window.winfo_screenheight() - 75)
        window.geometry(f"{width}x{height}")
        window.minsize(880, 640)
        window.grid_rowconfigure(1, weight=1)
        window.grid_columnconfigure(0, weight=1)
        self.make_header()
        body = tk.Frame(window, bg=BG)
        body.grid(row=1, column=0, sticky="nsew", padx=22)
        body.grid_columnconfigure(0, weight=1)
        body.grid_columnconfigure(1, minsize=328)
        body.grid_rowconfigure(0, weight=1)
        self.make_camera(body)
        self.make_controls(body)
        self.notice = label(window, color=MUTED, background=BG, size=10, justify="left")
        self.notice.grid(row=2, column=0, sticky="ew", padx=23, pady=(10, 12))
        self.tick()

    def make_header(self):
        header = tk.Frame(self.window, bg=BG)
        header.grid(row=0, column=0, sticky="ew", padx=22, pady=(14, 12))
        label(header, "ReBot 真机控制", background=BG, size=22, bold=True).pack(side="left")
        self.mode_badge = label(header, "连接中", background=LINE, color=TEXT, bold=True, padx=13, pady=5)
        self.mode_badge.pack(side="right")
        self.connections = label(header, background=BG, color=MUTED, size=10)
        self.connections.pack(side="right", padx=16)

    def make_camera(self, body):
        left = tk.Frame(body, bg=PANEL, highlightthickness=1, highlightbackground=LINE)
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 14))
        left.columnconfigure(0, weight=1)
        left.rowconfigure(1, weight=1)
        bar = tk.Frame(left, bg=PANEL)
        bar.grid(row=0, column=0, sticky="ew", padx=14, pady=(10, 8))
        label(bar, "夹爪相机", size=13, bold=True).pack(side="left")
        self.edit_target = button(bar, "修改目标…", self.edit_target_tag)
        self.edit_target.pack(side="right", padx=(8, 0))
        self.target_label = label(bar, f"{self.target.family}  /  ID {self.target.target_id}", color=MUTED, size=10)
        self.target_label.pack(side="right")
        self.canvas = tk.Canvas(left, bg="#0a111a", highlightthickness=0, width=465, height=270)
        self.canvas.grid(row=1, column=0, sticky="nsew", padx=12)
        self.picture_item = self.canvas.create_image(0, 0)
        self.empty_item = self.canvas.create_text(0, 0, text="等待相机画面", font=(FONT, 13), fill=MUTED)

        info = tk.Frame(left, bg=PANEL)
        info.grid(row=2, column=0, sticky="ew", padx=14, pady=(10, 9))
        self.range_label = label(info, "视觉距离  —", color=CYAN, bold=True)
        self.range_label.pack(side="left")
        self.error_label = label(info, "画面偏差  —", color=MUTED, size=10)
        self.error_label.pack(side="right")

        joints = tk.Frame(left, bg=PANEL)
        joints.grid(row=3, column=0, sticky="ew", padx=12, pady=(0, 12))
        self.joint_labels = []
        for index in range(6):
            joints.columnconfigure(index, weight=1, uniform="joints")
            tile = tk.Frame(joints, bg=INSET)
            tile.grid(row=0, column=index, sticky="ew", padx=(0, 5 if index < 5 else 0))
            label(tile, f"轴 {index + 1}", size=9, color=MUTED, background=INSET).pack(anchor="w", padx=7, pady=(4, 0))
            value = label(tile, "—", size=11, background=INSET, bold=True)
            value.pack(anchor="w", padx=7, pady=(0, 5))
            self.joint_labels.append(value)

    def make_controls(self, body):
        right = tk.Frame(body, bg=PANEL, highlightthickness=1, highlightbackground=LINE, padx=15, pady=12)
        right.grid(row=0, column=1, sticky="nsew")
        right.columnconfigure((0, 1), weight=1, uniform="controls")
        label(right, "控制模式", bold=True, size=13).grid(row=0, column=0, columnspan=2, sticky="ew", pady=(0, 6))
        self.manual = button(right, "RViz 手动", lambda: self.select_mode("rviz"))
        self.center = button(right, "Tag 对中", lambda: self.select_mode("tag"))
        self.approach = button(right, "整臂到附近", lambda: self.select_mode("tag_approach"), color=CYAN, background="#173e42")
        self.arm102 = button(right, "reBot Arm 102", lambda: self.select_mode("arm102"))
        self.manual.grid(row=1, column=0, sticky="ew", padx=(0, 4))
        self.center.grid(row=1, column=1, sticky="ew", padx=(4, 0))
        self.approach.grid(row=2, column=0, sticky="ew", padx=(0, 4), pady=(6, 0))
        self.arm102.grid(row=2, column=1, sticky="ew", padx=(4, 0), pady=(6, 0))
        self.phase_label = label(right, "等待驱动连接", color=MUTED, size=10, wraplength=290, justify="left")
        self.single = button(right, "单次测量接近", self.single_approach)
        self.single.grid(row=3,column=0,sticky="ew",padx=(0,4),pady=(5,5))
        self.phase_label.grid(row=3, column=1, sticky="ew", pady=(5, 10))

        self.refine = tk.BooleanVar(value=False)
        self.refine_widget = ttk.Checkbutton(right,text="停稳后复测并自动微调",variable=self.refine)
        self.refine_widget.grid(row=4,column=0,columnspan=2,sticky="w")
        label(right, "接近参数", bold=True, size=13).grid(row=5, column=0, columnspan=2, sticky="ew", pady=(10, 4))
        for index, (title, value) in enumerate((("Tag 黑框边长 (mm)", self.size_mm), ("停距基准 (mm)", self.standoff_mm))):
            field = tk.Frame(right, bg=PANEL)
            field.grid(row=6, column=index, sticky="ew", padx=(0, 4) if index == 0 else (4, 0))
            label(field, title, size=9, color=MUTED).pack(anchor="w")
            entry = tk.Entry(field, textvariable=value, width=8, font=(FONT, 12), bg=INSET, fg=TEXT,
                             insertbackground=TEXT, relief="flat", highlightthickness=1,
                             highlightbackground=LINE, highlightcolor=CYAN, disabledbackground=INSET,
                             disabledforeground=MUTED)
            entry.pack(fill="x", ipady=5, pady=(3, 0))
            if index == 0:
                self.size_entry = entry
            else:
                self.standoff_entry = entry
        self.speed_label = label(right, color=MUTED, size=10)
        self.speed_label.grid(row=7, column=0, sticky="ew", pady=(9, 0))
        self.apply_speed = button(right, "应用速度", self.set_speed)
        self.apply_speed.grid(row=7, column=1, sticky="e", pady=(5, 0))
        self.speed_widget = tk.Scale(right, from_=1, to=MAX_TAG_SPEED_DEG_S, resolution=.1, variable=self.speed,
                                     orient="horizontal", showvalue=False, bg="#2b4a58",
                                     activebackground=CYAN, troughcolor=INSET, sliderrelief="raised",
                                     sliderlength=23, highlightthickness=0, borderwidth=1)
        self.speed_widget.grid(row=8, column=0, columnspan=2, sticky="ew")
        self.speed_hint = label(right, size=9, color=MUTED)
        self.speed_hint.grid(row=9, column=0, columnspan=2, sticky="ew", pady=(0, 9))

        tk.Frame(right, bg=LINE, height=1).grid(row=10, column=0, columnspan=2, sticky="ew")
        label(right, "驱动", bold=True, size=13).grid(row=11, column=0, columnspan=2, sticky="ew", pady=(9, 6))
        self.hold = button(right, "保持当前姿态", self.ros.halt, color=AMBER, background="#423423")
        self.hold.grid(row=12, column=0, sticky="ew", padx=(0, 4), pady=(0, 6))
        self.return_zero = button(right, "归零…", self.command_return_zero)
        self.return_zero.grid(row=12, column=1, sticky="ew", padx=(4, 0), pady=(0, 6))
        self.enable = button(right, "使能", self.enable_drive)
        self.disable = button(right, "失能", self.disable_drive, color=RED)
        self.enable.grid(row=13, column=0, sticky="ew", padx=(0, 4))
        self.disable.grid(row=13, column=1, sticky="ew", padx=(4, 0))
        self.rviz = button(right, "打开 RViz", self.open_rviz)
        self.zero = button(right, "零点标定…", self.calibrate)
        self.rviz.grid(row=14, column=0, sticky="ew", padx=(0, 4), pady=(6, 0))
        self.zero.grid(row=14, column=1, sticky="ew", padx=(4, 0), pady=(6, 0))

    def select_mode(self, mode):
        if mode == "arm102":
            self.ros.submit("arm102", Trigger.Request())
            return
        if mode == "rviz":
            self.ros.submit("mode", SetBool.Request(data=False))
            return
        settings = {"max_joint_speed_deg_s": self.speed.get()} if self.ros.speed_supported else {}
        transition = ("mode", SetBool.Request(data=True))
        if mode == "tag_approach":
            try:
                size, distance = float(self.size_mm.get()), float(self.standoff_mm.get())
            except ValueError:
                size = distance = math.nan
            if not (10.0 <= size <= 300.0 and 100.0 <= distance <= 800.0):
                self.ros.tell("请输入 10–300 mm 的 Tag 黑框边长和 100–800 mm 的停留距离。", AMBER)
                return
            settings.update(approach_tag_size_mm=size, approach_standoff_mm=distance)
            transition = ("approach", Trigger.Request())
        if settings:
            self.set_tracking_parameters(settings, transition)
        else:
            self.ros.submit(*transition)

    def single_approach(self):
        try:
            size, distance = float(self.size_mm.get()), float(self.standoff_mm.get())
            if not (10 <= size <= 300 and 100 <= distance <= 800):
                raise ValueError("黑框边长需为 10–300 mm，停距需为 100–800 mm。")
            self.ros.capture_snapshot(load_target(self.default_target), size, distance, self.focal,
                                      self.speed.get(), self.refine.get())
        except (ValueError, OSError) as exc:
            self.ros.tell(str(exc), AMBER)

    def set_tracking_parameters(self, settings, transition=None):
        request = SetParametersAtomically.Request(parameters=[
            Parameter(key, value=value).to_parameter_msg() for key, value in settings.items()
        ])
        self.ros.submit("params", request, transition)

    def set_speed(self):
        self.set_tracking_parameters({"max_joint_speed_deg_s": self.speed.get()})

    def edit_target_tag(self):
        if self.ros.mode not in TARGET_EDIT_MODES:
            self.ros.tell("请先点击「保持当前姿态」或失能，再修改目标 Tag。", AMBER)
            return
        if self.target_window is not None and self.target_window.winfo_exists():
            self.target_window.lift()
            return
        dialog = tk.Toplevel(self.window, bg=PANEL, padx=16, pady=14)
        self.target_window = dialog
        dialog.title("修改目标 AprilTag")
        dialog.transient(self.window)
        dialog.grab_set()
        family = tk.StringVar(value=self.target.family)
        tag_id = tk.StringVar(value=str(self.target.target_id))
        label(dialog, "编码族").pack(anchor="w")
        selection = ttk.Combobox(dialog, textvariable=family, values=tuple(TAG_FAMILY_MAX_IDS), state="readonly")
        selection.pack(fill="x", pady=(3, 8))
        id_label = label(dialog)
        id_label.pack(anchor="w")

        def update_range(_event=None):
            id_label.configure(text=f"Tag ID（0–{TAG_FAMILY_MAX_IDS[family.get()]}）")

        selection.bind("<<ComboboxSelected>>", update_range)
        update_range()
        entry = ttk.Entry(dialog, textvariable=tag_id)
        entry.pack(fill="x", pady=(3, 8))
        error = label(dialog, color=AMBER, size=10)
        error.pack(anchor="w")

        def save(_event=None):
            if self.ros.mode not in TARGET_EDIT_MODES:
                error.configure(text="请先保持当前姿态或失能。")
                return
            try:
                target = TargetTag(family.get(), int(tag_id.get())).require_id()
            except ValueError:
                error.configure(text=f"请输入 0–{TAG_FAMILY_MAX_IDS[family.get()]} 之间的整数。")
                return
            request = SetParametersAtomically.Request(parameters=[
                Parameter("family", value=target.family).to_parameter_msg(),
                Parameter("target_id", value=target.target_id).to_parameter_msg(),
            ])
            self.ros.submit("target", request)
            if self.ros.command is not None and self.ros.command.key == "target":
                dialog.destroy()

        button(dialog, "保存目标", save, color=CYAN).pack(fill="x")
        dialog.bind("<Return>", save)
        dialog.bind("<Escape>", lambda _event: dialog.destroy())
        entry.focus_set()
        entry.select_range(0, "end")

    def enable_drive(self):
        self.ros.submit("enable", Trigger.Request())

    def command_return_zero(self):
        if messagebox.askokcancel("确认归零", "机械臂将低速回到已标定的六轴零点。请确认活动范围已清空。",
                                  parent=self.window):
            self.ros.request_return_zero()

    def close(self):
        command = self.ros.command
        if self.ros.snapshot_job is not None or self.ros.planned_motion is not None or (command and command.next_command
                                                and command.next_command[0] in {"return_zero", "snapshot_motion"}):
            self.ros.halt()
            self.window.after(250, self.close_after_stop, time.monotonic() + 4.5)
        else:
            self.window.destroy()

    def close_after_stop(self, deadline):
        if (self.ros.command is None and self.ros.stop_call is None) or time.monotonic() >= deadline:
            self.window.destroy()
        else:
            self.window.after(100, self.close_after_stop, deadline)

    def disable_drive(self):
        if messagebox.askokcancel("失能驱动", "失能会解除关节保持力。请先支撑机械臂，再确认失能。", parent=self.window):
            self.ros.submit("disable", Trigger.Request())

    def open_rviz(self):
        if self.rviz_process is None or self.rviz_process.poll() is not None:
            launchers = Path(get_package_share_directory("robotending")) / "launchers"
            self.rviz_process = subprocess.Popen([str(launchers / "desktop-control.sh"), "real-view"], cwd=launchers)

    def calibrate(self):
        if self.zero_window is not None and self.zero_window.winfo_exists():
            self.zero_window.lift()
            return
        dialog = tk.Toplevel(self.window, bg=PANEL, padx=16, pady=14)
        self.zero_window = dialog
        dialog.title("零点标定")
        dialog.transient(self.window)
        name_map = {f"轴 {index + 1}": name for index, name in enumerate(ARM)}
        name_map["全部六轴"] = "all"
        selected = tk.StringVar(value="全部六轴")
        label(dialog, "将静止时的当前关节角标定为零点").pack(anchor="w", pady=(0, 8))
        ttk.Combobox(dialog, textvariable=selected, values=list(name_map), state="readonly").pack(fill="x", pady=(0, 8))

        def request_zero(key):
            if self.ros.mode != "disabled":
                self.ros.tell("零点标定需要驱动失能。", AMBER)
                dialog.destroy()
                return
            action = "撤销上次零点标定？" if key == "undo" else f"将{selected.get()}的当前位置标定为零点？"
            if messagebox.askokcancel("确认零点标定", action, parent=dialog):
                request = Trigger.Request() if key == "undo" else SetZero.Request(joint_name=name_map[selected.get()])
                self.ros.submit(key, request)
                dialog.destroy()

        button(dialog, "标定为零", lambda: request_zero("zero"), color=CYAN).pack(fill="x")
        undo = button(dialog, "撤销上次标定", lambda: request_zero("undo"))
        undo.pack(fill="x", pady=(5, 0))
        if not self.ros.ready("undo"):
            undo.configure(state="disabled")

    def update_camera(self, now):
        message = self.ros.image
        width, height = self.canvas.winfo_width(), self.canvas.winfo_height()
        self.canvas.coords(self.picture_item, width // 2, height // 2)
        self.canvas.coords(self.empty_item, width // 2, height // 2)
        if message is None or now - self.ros.image_at > 0.8:
            self.preview_key = None
            self.canvas.itemconfigure(self.picture_item, state="hidden")
            self.canvas.itemconfigure(self.empty_item, state="normal")
            return
        key = id(message), width, height
        if key == self.preview_key or width < 2 or height < 2:
            return
        encodings = {"bgr8": ("RGB", "BGR"), "rgb8": ("RGB", "RGB"), "mono8": ("L", "L")}
        mode = encodings.get(message.encoding)
        if mode is None or min(message.width, message.height, message.step) <= 0:
            return
        try:
            source = PillowImage.frombytes(mode[0], (message.width, message.height), bytes(message.data),
                                           "raw", mode[1], message.step, 1)
            scale = min(width / message.width, height / message.height)
            resized = source.resize((max(1, int(message.width * scale)), max(1, int(message.height * scale))),
                                    PillowImage.Resampling.BILINEAR)
        except (OSError, ValueError):
            return
        self.last_image = message
        self.preview = ImageTk.PhotoImage(resized, master=self.window)
        self.preview_key = key
        self.canvas.itemconfigure(self.picture_item, image=self.preview, state="normal")
        self.canvas.itemconfigure(self.empty_item, state="hidden")

    def update_detection(self, now):
        if now - self.target_checked_at >= 0.25:
            self.target_checked_at = now
            try:
                target = load_target(self.default_target)
            except (OSError, ValueError):
                target = self.target
            if target != self.target:
                self.target = target
                self.range_key = self.range_mm = None
                self.ros.detections = None
        message = self.ros.detections
        matches = []
        if (message is not None and now - self.ros.detections_at <= 0.6
                and message.frame_valid and message.family == self.target.family):
            matches = [item for item in message.detections if item.id == self.target.target_id]
        title = f"{self.target.family}  /  ID {self.target.target_id}"
        self.target_label.configure(text=title + ("  ·  已识别" if len(matches) == 1 else "  ·  等待目标"),
                                    fg=CYAN if len(matches) == 1 else MUTED)
        if len(matches) != 1:
            self.range_label.configure(text="视觉距离  —")
            self.error_label.configure(text="画面偏差  —")
            return
        item = matches[0]
        error = item.center.x - message.image_width / 2, item.center.y - message.image_height / 2
        angle = edge_roll([(p.x, p.y) for p in item.corners])
        roll_text = "" if angle is None else f"  ·  横滚 {math.degrees(angle):+.1f}°"
        self.error_label.configure(text=f"画面偏差  {error[0]:+.0f} / {error[1]:+.0f} px{roll_text}")
        if self.ros.mode == "tag_approach" and now - self.ros.tracking_at <= 0.8:
            for token in self.ros.tracking.split():
                if token.startswith("distance_mm="):
                    self.range_label.configure(text=f"视觉距离  {token.split('=', 1)[1]} mm")
                    return
        key = (message.header.stamp.sec, message.header.stamp.nanosec, self.size_mm.get())
        if key != self.range_key:
            self.range_key, self.range_mm = key, None
            try:
                size = float(self.size_mm.get())
                if not 10.0 <= size <= 300.0 or item.size_px < MIN_RELIABLE_TAG_PX:
                    raise ValueError
                measure = TagMeasurement.from_dict({
                    "id": item.id, "family": message.family, "center": (item.center.x, item.center.y),
                    "corners": [(corner.x, corner.y) for corner in item.corners], "size_px": item.size_px,
                    "image_width": message.image_width, "image_height": message.image_height, "timestamp": now,
                })
                config = ServoConfig(tag_size_mm=size, focal_length_px=self.focal)
                _, point = estimate_tag_pose(config, measure)
                self.range_mm = float(np.linalg.norm(point)) * 1000
            except ValueError:
                pass
        distance = "—" if self.range_mm is None else f"{self.range_mm:.0f} mm"
        self.range_label.configure(text=f"视觉距离  {distance}")

    def update_controls(self, now):
        ros = self.ros
        feedback = now - ros.joints_at <= 0.6
        image = now - ros.image_at <= 0.8
        moveit = ros.collision.service_is_ready()
        active_mode = ros.mode in ACTIVE
        busy = (ros.command is not None or ros.stop_call is not None or ros.planned_motion is not None
                or ros.snapshot_job is not None or bool(ros.approach_check and ros.approach_check.finished_at is not None))
        current = MODES.get(ros.mode, "连接中") if feedback else "等待关节反馈"
        color = RED if ros.mode == "fault" else (CYAN if feedback and active_mode else MUTED)
        self.mode_badge.configure(text=current, fg=color)
        self.connections.configure(text="  ·  ".join(("关节已连接" if feedback else "关节离线",
                                                       "相机实时" if image else "相机无画面",
                                                       "MoveIt 就绪" if moveit else "MoveIt 等待")))
        tracker_ready = ros.ready("params")
        arm102_link = now - ros.arm102_at <= 0.8
        arm102_ready = arm102_link and ros.arm102_phase == "ready"
        operational = active_mode and feedback and not busy
        status = {
            self.edit_target: not busy and tracker_ready,
            self.enable: ros.mode == "disabled" and feedback and not busy and ros.ready("enable"),
            self.disable: ros.mode in ACTIVE | {"fault"} and not busy and ros.ready("disable"),
            self.hold: ros.ready("hold") and ros.mode not in {"disabled", "read_only"},
            self.return_zero: operational and moveit and ros.ready("mode") and ros.motion_action.server_is_ready(),
            self.single: operational and ros.mode == "hold" and moveit and ros.motion_action.server_is_ready(),
            self.refine_widget: not busy,
            self.manual: operational and ros.mode != "rviz" and moveit and ros.ready("mode"),
            self.center: operational and ros.mode != "tag" and moveit and tracker_ready and ros.ready("mode"),
            self.approach: operational and ros.mode != "tag_approach" and moveit and tracker_ready and ros.ready("approach"),
            self.arm102: operational and arm102_ready and moveit and ros.ready("arm102"),
            self.zero: ros.mode == "disabled" and feedback and not busy and ros.ready("zero"),
            self.size_entry: ros.mode != "tag_approach" and not busy,
            self.standoff_entry: ros.mode != "tag_approach" and not busy,
            self.speed_widget: ros.speed_supported and not busy,
            self.apply_speed: ros.speed_supported and ros.mode in TRACKING and tracker_ready and not busy,
        }
        for widget, enabled in status.items():
            widget.configure(state="normal" if enabled else "disabled")
        self.speed_label.configure(text=f"追踪速度上限  {self.speed.get():.1f} °/s")
        self.speed_hint.configure(text="可在追踪中应用新速度" if ros.speed_supported else "速度调节等待追踪节点更新")
        for name, widget in zip(ARM, self.joint_labels):
            widget.configure(text=f"{math.degrees(ros.joints[name]):+.1f}°" if feedback else "—")

        phase = "从上方选择控制模式" if ros.mode == "hold" else MODES.get(ros.mode, "等待驱动连接")
        phase_color = MUTED
        if ros.mode in TRACKING:
            code, _, detail = ros.tracking.partition(" ")
            phase = PHASES.get(code, code) if code and now - ros.tracking_at <= 0.8 else "等待追踪反馈"
            if code == "current_pose_collision" and detail and now - ros.tracking_at <= 0.8:
                phase = f"{phase}（{detail}）"
            if code == "detour_no_path" and detail and now - ros.tracking_at <= 0.8:
                phase = f"{phase} · {DETOUR_REASONS.get(detail, detail)}"
            if code in {"waiting_step_feedback", "detour_paused"} and now - ros.tracking_at <= 0.8:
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
        elif ros.mode == "arm102":
            phase = ARM102_PHASES.get(ros.arm102_phase, "等待 Arm 102 输入") if arm102_link else "Arm 102 跟随节点离线 · 保持姿态"
            phase_color = CYAN if ros.arm102_phase in {"following", "referenced"} and arm102_link else AMBER
        elif ros.mode in {"hold", "rviz"}:
            phase = "Arm 102 已连接" if arm102_ready else "Arm 102 待连接"
        elif ros.mode == "read_only":
            phase = "正在准备真机控制驱动"
        if ros.drive_notice and ros.mode in {"hold", "fault"}:
            phase, phase_color = ros.drive_notice, RED if ros.mode == "fault" else AMBER
        self.phase_label.configure(text=phase, fg=phase_color)
        notice = ros.notice or ("ROS 2 状态已同步。" if feedback else "等待 ROS 2 节点反馈…")
        self.notice.configure(text=notice, fg=ros.notice_color,
                              wraplength=max(340, self.window.winfo_width() - 48))

    def tick(self):
        if not rclpy.ok():
            self.window.destroy()
            return
        try:
            for _ in range(8):
                self.executor.spin_once(timeout_sec=0.0)
            now = time.monotonic()
            self.ros.poll_calls(now)
            self.ros.poll_snapshot()
            self.ros.poll_motion(now)
            self.ros.poll_speed_support(now)
            if now >= self.refresh_at:
                self.refresh_at = now + 0.09
                self.update_camera(now)
                self.update_detection(now)
                self.update_controls(now)
        except ExternalShutdownException:
            self.window.destroy()
            return
        except Exception:
            if rclpy.ok():
                raise
            self.window.destroy()
            return
        self.window.after(20, self.tick)


def main():
    rclpy.init()
    node = Monitor()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        window = tk.Tk()
        ControlPanel(window, node, executor)
        window.mainloop()
    finally:
        node.snapshot_worker.shutdown(wait=False, cancel_futures=True)
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
