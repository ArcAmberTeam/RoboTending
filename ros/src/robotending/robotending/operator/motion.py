"""ROS motion orchestration shared by the Electron operator gateway."""

from collections import deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import math
import time

import numpy as np
import rclpy
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from moveit_msgs.srv import GetStateValidity
from rclpy.action import ActionClient
from rcl_interfaces.srv import DescribeParameters, SetParametersAtomically
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rebotarm_apriltag_msgs.msg import AprilTagFrame
from rebotarm_msgs.srv import SetZero
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from robotending_core.vision.camera_calibration import estimate_tag_pose
from robotending.arm.contract import arm_description, joint_limits
from robotending.approach.snapshot_approach import Snapshot, camera_model, snapshot_goal
from robotending_core.vision.target_tag import TargetTag
from robotending_core.approach.whole_arm_approach import edge_roll
from robotending_core.vision.visual_servo import MIN_RELIABLE_TAG_PX, ServoConfig, TagMeasurement



ARM = tuple(f"joint{i}" for i in range(1, 7))
ACTIVE = {"hold", "rviz", "tag", "tag_approach", "arm102"}
TRACKING = {"tag", "tag_approach"}
MUTATING = {"enable", "mode", "approach", "arm102"}
MODES = {
    "hold": "保持姿态", "rviz": "RViz 手动", "tag": "Tag 对中", "tag_approach": "整臂接近",
    "disabled": "驱动失能", "read_only": "只读", "fault": "驱动故障",
    "unmanaged": "电机仍使能，驱动未接管",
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

MUTED = "#a2b2c2"
CYAN, AMBER, RED = "#72e4d7", "#ffd18a", "#ff9b9a"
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
        if message.header.frame_id != "gripper_camera_optical_frame":
            self.detections = None
            self.detections_at = -math.inf
            return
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
