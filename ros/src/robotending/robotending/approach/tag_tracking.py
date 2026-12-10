"""Track a live AprilTag with MoveIt, using the mock or physical B601-DM."""

from collections import deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
import math
import time

import numpy as np
import rclpy
from controller_manager_msgs.msg import ControllerManagerActivity
from controller_manager_msgs.srv import ListHardwareComponents
from geometry_msgs.msg import Point, Quaternion
from moveit_msgs.msg import MoveItErrorCodes, RobotState
from moveit_msgs.srv import GetMotionPlan, GetPositionIK, GetStateValidity
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.context import Context
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from visualization_msgs.msg import Marker, MarkerArray

from robotending_core.vision.camera_calibration import estimate_tag_pose
from robotending.simulation.controllers import CONTROLLER_MANAGER, CONTROLLED, TAG_CONTROLLER, active_mock
from rebotarm_apriltag_msgs.msg import AprilTagFrame
from robotending_core.arm.robot_model import GRASP_ALIGNMENT, compose_transform, vector
from robotending.approach.tag_detour import (
    MAX_ATTEMPTS, START_TOLERANCE, DetourStep, TagCameraKinematics, candidate_viewpoints, checked_plan_path, plan_request, rotate,
    rotate_orientation, waypoint_samples,
)
from robotending_core.vision.target_tag import TARGET_EDIT_MODES, TargetTag, load_target, save_target
from robotending_core.approach.tag_feedback import JOINT_ARRIVAL_RAD, STEP_FEEDBACK_TIMEOUT_S, filtered_pixels, filtered_range, joint_arrival
from robotending_core.arm.tracking_limits import DEFAULT_TAG_SPEED_DEG_S, MAX_TAG_SPEED_DEG_S
from robotending_core.vision.visual_servo import MIN_RELIABLE_TAG_PX, ServoConfig, TagMeasurement
from robotending_core.approach.whole_arm_approach import (
    ROLL_TOLERANCE, edge_roll, COMBINED_BEARING_LIMIT, NEARBY_MIN_CLEARANCE_M, STOP_MARGIN_M, ApproachProgress, ApproachStep, NearbyGoal,
    aim_step, approach_image_ok, approach_step, feature_jacobian,
)


ARM = tuple(f"joint{i}" for i in range(1, 7))
BASE, TCP = "base_link", "gripper_tcp"
DETECTIONS = "/rebotarm/apriltag/detections"
TRACKING = "/rebotarm/tag_tracking"
FRESH_S = 0.35
TAG_DROPOUT_GRACE_S = 0.15
APPROACH_MOTION_PHASES = {"advance", "aim_only"}
WAYPOINT_S = 0.18
AIM_TOLERANCE_RAD = math.radians(1.6)
APPROACH_CONE_RAD = math.radians(7.0)
DISTANCE_TOLERANCE_M = 0.012
JOINT_FEEDBACK_MARGIN = math.radians(0.12)
MAX_APPROACH_REBASES = 18
APPROACH_SIZE = "approach_tag_size_mm"
APPROACH_DISTANCE = "approach_standoff_mm"


def position_message(position):
    x, y, z = map(float, position)
    return Point(x=x, y=y, z=z)


class TagTracker(Node):
    def __init__(self):
        super().__init__("rebotarm_tag_tracking")
        self.live = self.declare_parameter("hardware", False).value
        self.driver_mode = ""
        try:
            saved = load_target(TargetTag())
        except (OSError, ValueError) as exc:
            self.get_logger().warning(f"Cannot read target Tag: {exc}")
            saved = TargetTag()
        self.default_target = TargetTag(self.declare_parameter("family", saved.family).value,
                                        self.declare_parameter("target_id", saved.target_id).value).require_id()
        self.target = self.default_target
        self.target_stamp = 0
        self.camera = ServoConfig(
            tag_size_mm=self.declare_parameter("tag_size_mm", 50.0).value,
            target_distance_mm=self.declare_parameter("standoff_mm", 250.0).value,
            focal_length_px=self.declare_parameter("focal_length_px", 520.0).value,
        )
        self.camera.validate()
        self.approach = self.declare_parameter("approach", not self.live).value
        speed_descriptor = ParameterDescriptor(
            description="Maximum tracking joint speed in degrees per second",
            additional_constraints="Applies to each new tracking waypoint at runtime.",
        )
        speed = self.declare_parameter("max_joint_speed_deg_s", DEFAULT_TAG_SPEED_DEG_S if self.live else 18.0, speed_descriptor).value
        speed_ceiling = MAX_TAG_SPEED_DEG_S if self.live else 25.0
        if not 1.0 <= speed <= speed_ceiling:
            raise ValueError(f"max_joint_speed_deg_s must be within 1–{speed_ceiling:g}")
        self.speed_ceiling = speed_ceiling
        self.camera_offset = np.array(self.declare_parameter("camera_offset_tcp_m", [-0.05, 0.0, 0.0]).value)
        if self.camera_offset.shape != (3,) or not np.all(np.isfinite(self.camera_offset)):
            raise ValueError("camera_offset_tcp_m requires three finite coordinates")
        horizontal_sign = self.declare_parameter("horizontal_sign", 1).value
        vertical_sign = self.declare_parameter("vertical_sign", 1).value
        if horizontal_sign not in (-1, 1) or vertical_sign not in (-1, 1):
            raise ValueError("horizontal_sign and vertical_sign must be -1 or 1")
        self.optical_basis = GRASP_ALIGNMENT * (horizontal_sign, vertical_sign, 1)
        mounting_axes = self.declare_parameter(
            "camera_axes_tcp", [0, 0, 0], ParameterDescriptor(read_only=True),
        ).value
        if len(mounting_axes) != 3:
            raise ValueError("camera_axes_tcp requires three signed TCP axes")
        if any(mounting_axes):
            axes = np.asarray(mounting_axes)
            if sorted(np.abs(axes)) != [1, 2, 3]:
                raise ValueError("camera_axes_tcp must contain the signed TCP axes for optical right, down, and forward")
            self.optical_basis = np.eye(3)[:, np.abs(axes) - 1] * np.sign(axes)
            if np.linalg.det(self.optical_basis) < 0:
                raise ValueError("camera_axes_tcp must describe a right-handed optical frame")
        mounting_rpy = np.asarray(self.declare_parameter(
            "camera_mount_rpy_rad", [0.0, 0.0, 0.0], ParameterDescriptor(read_only=True),
        ).value)
        if mounting_rpy.shape != (3,) or not np.all(np.isfinite(mounting_rpy)):
            raise ValueError("camera_mount_rpy_rad requires finite roll, pitch and yaw")
        self.optical_basis = compose_transform(rpy=mounting_rpy)[:3, :3] @ self.optical_basis

        self.enabled = False
        self.enabled_stamp = self.frame_stamp = 0
        self.verified_until = self.observed_at = self.joints_at = -math.inf
        self.anchor = self.observation = self.joint_state = None
        self.hits = self.generation = self.failures = 0
        self.check = self.pending = None
        self.command_until = 0.0
        self.status_at = 0.0
        self.phase = None
        self.start_joints = None
        self.joint_history = deque(maxlen=6)
        self.joint_stamp = -1
        self.rejected_contacts = ""
        self.roll_frames = deque(maxlen=5)
        self.pixel_frames = deque(maxlen=8)
        self.aim_depths = deque(maxlen=5)
        self.pixel_active = None
        self.centered = False
        self.aim_profile = self.aim_bad_steps = 0
        self.aim_retry_reference = self.aim_bad_reference = None
        self.retry_pose_at = 0.0
        self.range_pose_valid = True
        self.center_before_advance = False
        self.approaching = False
        self.range_camera = None
        self.nearby = NearbyGoal()
        self.approach_observed_at = -math.inf
        self.approach_sample_valid = False
        self.range_frames = deque(maxlen=8)
        self.range_progress = ApproachProgress()
        self.feature_correction = np.zeros((3, len(ARM)))
        self.range_profile = 0
        self.range_retry_reference = None
        self.detour_attempts = 0
        self.detour_path = deque()
        self.detour_guard = None
        self.detour_pause_reason = None
        self.detour_pause_detail = ""
        self.tag_missing = False
        self.detour_scene = None
        self.detour_failure = ""
        self.segment_reference = None
        self.segment_trial = None
        self.model_segment = None
        self.segment_rebases = 0
        self.segment_alternates = None
        self.segment_endpoints = None

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.hardware = self.create_client(ListHardwareComponents, f"{CONTROLLER_MANAGER}/list_hardware_components")
        self.ik = self.create_client(GetPositionIK, "/compute_ik")
        if self.live:
            from robotending.arm.contract import TAG_TRAVEL, arm_description, joint_limits

            description = arm_description()
            self.travel_limit = TAG_TRAVEL
            self.limits = np.array(joint_limits(description))
            self.segment_worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="tag-ik")
            self.segment_job = None
            self.camera_model = TagCameraKinematics(description, ARM, self.camera_offset, self.optical_basis)
            self.joint_frames = []
            for name in ARM:
                joint = description.find(f"./joint[@name='{name}']")
                axis = vector(joint.find("axis").get("xyz"))
                self.joint_frames.append((joint.find("child").get("link"), axis / np.linalg.norm(axis)))
            self.validity = self.create_client(GetStateValidity, "/check_state_validity")
            self.planner = self.create_client(GetMotionPlan, "/plan_kinematic_path")
            self.rebase = self.create_client(Trigger, "/rebotarm/rebase_tag_approach")
            self.declare_parameter(APPROACH_SIZE, 0.0)
            self.declare_parameter(APPROACH_DISTANCE, 0.0)
        self.add_on_set_parameters_callback(self.validate_parameters)
        self.add_post_set_parameters_callback(self.apply_target_parameters)
        output_topic = f"{TRACKING}/physical_waypoint" if self.live else f"/{TAG_CONTROLLER}/joint_trajectory"
        self.output = self.create_publisher(JointTrajectory, output_topic, 1)
        self.status = self.create_publisher(String, f"{TRACKING}/status", 1)
        self.markers = self.create_publisher(MarkerArray, f"{TRACKING}/markers", 1)
        mode_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        if self.live:
            self.approach_output = self.create_publisher(JointTrajectory, f"{output_topic}/approach", 1)
            self.create_subscription(String, "/rebotarm/control_mode", self.on_real_mode, mode_qos)
            self.create_subscription(JointState, "/rebotarm/joint_states", self.on_joints, qos_profile_sensor_data)
            self.start_camera_relay()
        else:
            self.create_subscription(
                ControllerManagerActivity, f"{CONTROLLER_MANAGER}/activity", self.on_mode, mode_qos,
            )
            self.create_subscription(JointState, "/joint_states", self.on_joints, qos_profile_sensor_data)
            self.create_subscription(AprilTagFrame, DETECTIONS, self.on_frame, qos_profile_sensor_data)
            self.create_timer(0.5, self.check_hardware)
            self.create_timer(0.25, self.refresh_sim_target)
        self.create_timer(0.05, self.update)

    def start_camera_relay(self):
        # Keep the USB camera in the simulation domain. Bridge only its vision outputs.
        self.camera_context = Context()
        self.camera_context.init(args=[], domain_id=42)
        self.camera_node = Node("rebotarm_real_camera_relay", context=self.camera_context)
        self.camera_executor = SingleThreadedExecutor(context=self.camera_context)
        self.camera_executor.add_node(self.camera_node)
        image_topic = "/rebotarm/apriltag/image"
        preview = self.create_publisher(Image, image_topic, qos_profile_sensor_data)
        self.create_subscription(AprilTagFrame, DETECTIONS, self.on_frame, qos_profile_sensor_data)
        detections = self.create_publisher(AprilTagFrame, DETECTIONS, qos_profile_sensor_data)
        self.camera_node.create_subscription(AprilTagFrame, DETECTIONS, detections.publish, qos_profile_sensor_data)
        self.camera_node.create_subscription(Image, image_topic, preview.publish, qos_profile_sensor_data)
        self.create_timer(0.01, self.poll_camera_relay)

    def poll_camera_relay(self):
        self.camera_executor.spin_once(timeout_sec=0.0)

    def close(self):
        if self.live:
            self.segment_worker.shutdown(wait=True, cancel_futures=True)
            self.camera_executor.shutdown(timeout_sec=0.1)
            self.camera_node.destroy_node()
            self.camera_context.try_shutdown()

    def on_mode(self, message):
        active = {entry.name for entry in message.controllers if entry.state.label == "active"}
        self.set_enabled(active.intersection(CONTROLLED) == {TAG_CONTROLLER})

    @staticmethod
    def valid_approach(size, distance):
        return (type(size) is float and type(distance) is float
                and 10.0 <= size <= 300.0 and 100.0 <= distance <= 800.0)

    @property
    def joint_step(self):
        return math.radians(self.get_parameter("max_joint_speed_deg_s").value) * WAYPOINT_S

    def validate_parameters(self, parameters):
        changes = {parameter.name: parameter.value for parameter in parameters}
        for parameter in parameters:
            if parameter.name == "max_joint_speed_deg_s" and (
                type(parameter.value) is not float or not 1.0 <= parameter.value <= self.speed_ceiling
            ):
                return SetParametersResult(reason=f"Speed must be within 1–{self.speed_ceiling:g} deg/s")
        if {APPROACH_SIZE, APPROACH_DISTANCE} & changes.keys():
            if self.approaching:
                return SetParametersResult(reason="Select hold before changing approach parameters")
            if not self.valid_approach(changes.get(APPROACH_SIZE, self.get_parameter(APPROACH_SIZE).value),
                                       changes.get(APPROACH_DISTANCE, self.get_parameter(APPROACH_DISTANCE).value)):
                return SetParametersResult(reason="Set tag side (10–300 mm) and standoff (100–800 mm) together")
        if {"family", "target_id"} & changes.keys():
            if not self.live:
                return SetParametersResult(reason="请在真机控制台修改共享目标 Tag。")
            if self.enabled or self.driver_mode not in TARGET_EDIT_MODES:
                return SetParametersResult(reason="请先保持当前姿态或失能，再更换目标 Tag。")
            try:
                target = TargetTag(changes.get("family", self.target.family),
                                   changes.get("target_id", self.target.target_id)).require_id()
                save_target(target)
            except (OSError, ValueError) as exc:
                return SetParametersResult(reason=str(exc))
        return SetParametersResult(successful=True)

    def apply_target_parameters(self, parameters):
        if any(parameter.name in ("family", "target_id") for parameter in parameters):
            self.change_target(TargetTag(self.get_parameter("family").value, self.get_parameter("target_id").value))

    def refresh_sim_target(self):
        try:
            self.change_target(load_target(self.default_target))
        except (OSError, ValueError) as exc:
            self.get_logger().warning(f"Cannot read target Tag: {exc}", throttle_duration_sec=10.0)

    def change_target(self, target):
        if target != self.target:
            self.target = target
            self.target_stamp = self.get_clock().now().nanoseconds
            self.anchor = None
            self.reset_observation()

    def on_real_mode(self, message):
        self.driver_mode = message.data
        approaching = message.data == "tag_approach"
        if approaching != self.approaching:
            self.set_enabled(False)
            self.approaching = approaching
            self.range_camera = None
            if approaching:
                size = self.get_parameter(APPROACH_SIZE).value
                distance = self.get_parameter(APPROACH_DISTANCE).value
                if self.valid_approach(size, distance):
                    self.range_camera = replace(self.camera, tag_size_mm=size, target_distance_mm=distance)
        self.set_enabled(message.data in ("tag", "tag_approach"))

    def set_enabled(self, enabled):
        if enabled != self.enabled:
            self.enabled = enabled
            self.enabled_stamp = self.get_clock().now().nanoseconds
            self.verified_until = math.inf if self.live and enabled else -math.inf
            self.anchor = None
            self.reset_observation()
            self.command_until = 0.0
            self.start_joints = None
            self.nearby = NearbyGoal()
            self.detour_attempts = 0
            self.detour_scene = None
            self.detour_failure = ""
            self.segment_reference = None
            self.segment_trial = None
            self.segment_rebases = 0
            self.detour_pause_reason = None
            self.detour_pause_detail = ""
            self.range_progress = ApproachProgress()
            self.feature_correction.fill(0.0)

    def check_hardware(self):
        if self.check is not None:
            self.hardware.remove_pending_request(self.check)
            self.check = None
        if self.enabled and self.hardware.service_is_ready():
            self.check = self.hardware.call_async(ListHardwareComponents.Request())
            self.check.add_done_callback(self.on_hardware_checked)

    def on_hardware_checked(self, future):
        if future is self.check:
            self.check = None
            valid = future.exception() is None and active_mock(future.result().component)
            self.verified_until = time.monotonic() + 0.8 if valid else -math.inf

    def on_joints(self, message):
        positions = dict(zip(message.name, message.position))
        if all(name in positions and math.isfinite(positions[name]) for name in ARM):
            observed = time.monotonic()
            if self.live:
                stamp = Time.from_msg(message.header.stamp).nanoseconds
                age = (self.get_clock().now().nanoseconds - stamp) / 1e9
                if stamp <= self.joint_stamp or not -0.05 <= age <= FRESH_S:
                    return
                self.joint_stamp = stamp
                observed -= max(0.0, age)
            names = [name for name, value in positions.items() if math.isfinite(value)]
            self.joint_state = JointState(name=names, position=[positions[name] for name in names])
            self.joints_at = observed
            if self.live:
                self.joint_history.append((self.joints_at, np.array([positions[name] for name in ARM])))

    def reset_observation(self):
        self.nearby.missing()
        self.approach_observed_at = -math.inf
        self.approach_sample_valid = False
        self.segment_endpoints = None
        self.generation += 1
        self.hits = self.failures = 0
        self.tag_missing = False
        self.observation = None
        self.observed_at = -math.inf
        self.roll_frames.clear()
        self.pixel_frames.clear()
        self.aim_depths.clear()
        self.range_frames.clear()
        self.range_profile = 0
        self.range_retry_reference = None
        self.pixel_active = None
        self.centered = False
        self.aim_profile = self.aim_bad_steps = 0
        self.aim_retry_reference = self.aim_bad_reference = None
        self.retry_pose_at = 0.0
        self.range_pose_valid = True
        self.center_before_advance = False
        self.rejected_contacts = ""
        self.detour_path.clear()
        self.segment_alternates = None
        self.detour_guard = None
        self.model_segment = None

    def miss_tag(self):
        if self.live:
            self.tag_missing = True
            if self.approaching:
                self.invalidate_approach_sample()
        elif self.hits:
            self.reset_observation()

    def expire_live_observation(self, now):
        if self.pixel_active is not None and now - self.joints_at <= FRESH_S:
            self.hold_measured_step(now, self.current_arm())
        self.reset_observation()

    def on_frame(self, message):
        if not self.enabled:
            return
        if self.live and message.header.frame_id != "gripper_camera_optical_frame":
            self.miss_tag()
            return
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        if stamp <= max(self.enabled_stamp, self.frame_stamp, self.target_stamp) or not -0.05 <= age <= FRESH_S:
            return
        self.frame_stamp = stamp
        matching = [tag for tag in message.detections if tag.id == self.target.target_id]
        if not message.frame_valid or message.family != self.target.family or len(matching) != 1:
            self.miss_tag()
            return
        tag = matching[0]
        if not math.isfinite(tag.size_px) or tag.size_px < MIN_RELIABLE_TAG_PX:
            self.miss_tag()
            return
        now = time.monotonic()
        if self.live:
            center = np.array((tag.center.x, tag.center.y))
            size = np.array((message.image_width, message.image_height))
            if not np.all(size >= 32) or not np.all((center >= 0) & (center < size)):
                self.miss_tag()
                return
            observed = now - max(0.0, age)
            gap_limit = TAG_DROPOUT_GRACE_S if self.tag_missing else FRESH_S
            if self.hits and observed - self.observed_at > gap_limit:
                self.expire_live_observation(now)
            self.tag_missing = False
            self.observed_at = observed
            angle = edge_roll([(p.x, p.y) for p in tag.corners])
            if angle is None:
                self.roll_frames.clear()
            else:
                self.roll_frames.append((observed, angle))
            self.pixel_frames.append((self.observed_at, center - size / 2))
            depth = self.camera.focal_length_px * self.camera.tag_size_mm / (1000.0 * tag.size_px)
            self.aim_depths.append(float(np.clip(depth, 0.08, 2.5)))
            self.hits = min(3, self.hits + 1)
            if self.range_camera is not None:
                try:
                    position = self.tag_position(self.range_camera, message, tag, now)
                except ValueError:
                    self.invalidate_approach_sample()
                else:
                    self.range_frames.append((self.observed_at, position))
                    self.observe_nearby(position, center - size / 2)
            return
        try:
            position = self.tag_position(self.camera, message, tag, now)
        except ValueError:
            self.reset_observation()
            return
        if now - self.observed_at > FRESH_S:
            self.reset_observation()
        self.observed_at = now - max(0.0, age)
        self.observation = position if self.observation is None else 0.65 * self.observation + 0.35 * position
        self.hits = min(3, self.hits + 1)

    @staticmethod
    def tag_position(camera, message, tag, now):
        measurement = TagMeasurement.from_dict({
            "id": tag.id, "family": message.family, "center": (tag.center.x, tag.center.y),
            "corners": [(corner.x, corner.y) for corner in tag.corners],
            "size_px": tag.size_px, "image_width": message.image_width,
            "image_height": message.image_height, "timestamp": now,
        })
        # Fixed pixel residuals are unnecessarily strict for a large, nearby square.
        reprojection_limit = float(np.clip(0.025 * measurement.size_px, 2.0, 4.0))
        _, position = estimate_tag_pose(camera, measurement, max_reprojection_error_px=reprojection_limit)
        if not 0.08 <= position[2] <= 2.5:
            raise ValueError("tag depth outside tracking range")
        return position

    def link_pose(self, link):
        try:
            stamped = self.buffer.lookup_transform(BASE, link, Time())
        except TransformException:
            return None
        age = (self.get_clock().now().nanoseconds - Time.from_msg(stamped.header.stamp).nanoseconds) / 1e9
        if not -0.05 <= age <= FRESH_S:
            return None
        p, q = stamped.transform.translation, stamped.transform.rotation
        orientation = np.array((q.x, q.y, q.z, q.w))
        position = np.array((p.x, p.y, p.z))
        return position, orientation

    def fresh(self, now):
        return (
            self.enabled and now < self.verified_until and now - self.joints_at <= FRESH_S
            and not self.tag_missing and self.hits >= 3 and now - self.observed_at <= FRESH_S
        )

    def report(self, phase, detail=""):
        now = time.monotonic()
        if phase != self.phase:
            self.get_logger().info(f"{phase} {detail}".strip())
            self.phase = phase
            self.status_at = 0.0
        if now >= self.status_at:
            self.status.publish(String(data=f"{phase} {detail}".strip()))
            self.status_at = now + 0.25

    def update(self):
        now = time.monotonic()
        if self.pending is not None and now > self.pending[1]:
            future, _, client = self.pending
            client.remove_pending_request(future)
            self.pending = None
            self.failures += 1
            if self.live and client is self.planner:
                self.detour_failure = "planner_timeout"
                self.report("detour_no_path", self.detour_failure)
            elif self.live and client is self.rebase:
                self.abort_detour("rebase_timeout", pause=True)
        if not self.enabled:
            self.report("disabled")
            return
        if now >= self.verified_until or now - self.joints_at > FRESH_S:
            self.report("waiting_joint_feedback" if self.live else "waiting_simulation")
            return
        if self.approaching:
            self.expire_approach_sample(now)
        if not self.fresh(now):
            if self.live:
                gap_limit = TAG_DROPOUT_GRACE_S if self.tag_missing else FRESH_S
                if self.hits and now - self.observed_at >= gap_limit:
                    self.expire_live_observation(now)
                if self.detour_pause_reason:
                    self.report_detour_pause()
                elif self.tag_missing or self.hits < 3:
                    self.report("waiting_tag")
                return
            if self.command_until > now:
                joints = dict(zip(self.joint_state.name, self.joint_state.position))
                self.send_waypoint([joints[name] for name in ARM], 0.05)
                self.command_until = 0.0
            self.report("waiting_tag")
            return
        if self.live:
            self.update_pixels(now)
            return
        pose = self.link_pose(TCP)
        if pose is None:
            self.report("waiting_tcp")
            return
        tcp, q = pose
        camera = tcp + rotate(q, self.camera_offset)
        if self.anchor is None:
            # The real USB camera remains fixed while the mock arm moves.
            self.anchor = camera, q

        origin, initial_q = self.anchor
        target = origin + rotate(initial_q, self.optical_basis @ self.observation)
        ray = target - camera
        distance = float(np.linalg.norm(ray))
        if distance < 0.05:
            self.report("too_close")
            return
        direction = ray / distance
        forward = rotate(q, self.optical_basis[:, 2])
        axis = np.cross(forward, direction)
        axis_length = float(np.linalg.norm(axis))
        angle = math.atan2(axis_length, float(np.dot(forward, direction)))
        depth_error = distance - self.camera.target_distance_mm / 1000.0
        advance = self.approach and depth_error > DISTANCE_TOLERANCE_M and angle <= APPROACH_CONE_RAD
        aim = angle > AIM_TOLERANCE_RAD
        self.show_target(camera, target)
        detail = f"distance_mm={distance * 1000:.0f} aim_deg={math.degrees(angle):.1f}"
        if not aim and not advance:
            phase = "too_close" if self.approach and depth_error < -DISTANCE_TOLERANCE_M else "centered"
            self.report(phase, detail)
            self.failures = 0
            return
        if not self.ik.service_is_ready():
            self.report("waiting_ik", detail)
            return
        self.report("limited" if self.failures >= 4 else "tracking", detail)
        if self.pending is not None or now < self.command_until or (aim and axis_length < 1e-6):
            return

        # Retry smaller steps (and then aim alone) near joint or collision limits.
        attempt = self.failures % 5
        scale = 0.5 ** min(3, attempt)
        max_aim = math.radians(1.5) * scale
        goal_q = rotate_orientation(q, axis / axis_length, min(angle, max_aim)) if aim else q
        max_travel = 0.006 * scale
        travel = min(depth_error, max_travel) if advance and (attempt < 4 or not aim) else 0.0
        goal_tcp = camera + travel * direction - rotate(goal_q, self.camera_offset)
        self.request_step(now, goal_tcp, goal_q)

    def measured_roll(self):
        angles = [a for t, a in self.roll_frames if t >= time.monotonic() - FRESH_S][-3:]
        if len(angles) < 3:
            return None
        mean = np.mean(np.exp(2j * np.asarray(angles)))
        return float(np.angle(mean) / 2) if abs(mean) > .995 else None

    def roll_constraint(self, current):
        angle = self.measured_roll()
        if angle is None:
            return None
        _, basis, axes, _ = self.camera_model.camera(current)
        return angle, axes @ basis[:, 2]

    def pixel_measurement(self, after=-math.inf):
        return filtered_pixels(self.pixel_frames, max(after, time.monotonic() - FRESH_S))

    def current_arm(self):
        joints = dict(zip(self.joint_state.name, self.joint_state.position))
        return np.array([joints[name] for name in ARM])

    def hold_measured_step(self, now, current):
        self.send_waypoint(list(map(float, current)), 0.05)
        self.command_until = now + 0.08

    def handle_step_feedback(self, now, current):
        step, began = self.pixel_active
        elapsed = now - began
        after = max(began + WAYPOINT_S, now - FRESH_S)
        measured = self.pixel_measurement(after)
        reached, measured_hold = joint_arrival(
            self.joint_history, after, step.start, step.goal, current, min(self.joint_step, math.radians(0.9)), elapsed >= 0.45,
        )
        advancing = isinstance(step, ApproachStep)
        detouring = isinstance(step, DetourStep)
        needs_range = advancing or detouring
        optical = self.range_measurement(after) if needs_range else None
        missing = []
        if not reached:
            missing.append("joint")
        if measured is None or not measured[1]:
            missing.append("tag")
        if needs_range and optical is None:
            missing.append("range")
        if missing:
            reason = "+".join(missing)
            if elapsed < STEP_FEEDBACK_TIMEOUT_S:
                phase = "detouring" if detouring else "aligning_approach" if advancing and step.aligning else (
                    "approaching" if advancing else "tracking"
                )
                self.report(phase, f"error_px={np.linalg.norm(step.error):.1f} waiting={reason}")
                return True
            self.pixel_active = None
            self.hold_measured_step(now, current)
            if advancing and not reached:
                self.range_progress.blocked = True
            elif detouring:
                self.abort_detour(reason, pause=not reached)
                if not reached:
                    return True
            elif not advancing and not reached:
                self.reject_aim_feedback(step.error)
                self.aim_profile += 1
            remaining = np.max(np.abs(current - step.goal))
            self.report("waiting_step_feedback", f"reason={reason} joint_error_mrad={remaining * 1000:.1f}")
            return True
        if measured_hold:
            self.hold_measured_step(now, current)
        error, _ = measured
        if advancing:
            distance = float(np.linalg.norm(optical))
            self.observe_approach(step, current, error, distance)
            self.range_progress.check(distance)
            if np.linalg.norm(error) > np.linalg.norm(step.error) + 2.0:
                self.center_before_advance = True
        elif not detouring:
            self.observe_aim(step, current, error)
        self.pixel_active = None
        return False

    def interrupt_nearby_step(self):
        self.generation += 1  # Discard asynchronous checks for the previous target.
        now = time.monotonic()
        if self.pixel_active is not None and now - self.joints_at <= FRESH_S:
            self.hold_measured_step(now, self.current_arm())
        self.pixel_active = None
        self.detour_path.clear()
        self.segment_alternates = None
        self.detour_guard = self.model_segment = None

    def invalidate_approach_sample(self):
        self.approach_sample_valid = False
        if self.nearby.phase not in APPROACH_MOTION_PHASES:
            self.nearby.missing()

    def approach_sample_ready(self, now):
        return self.approach_sample_valid and now - self.approach_observed_at < TAG_DROPOUT_GRACE_S

    def expire_approach_sample(self, now):
        if (self.nearby.phase in APPROACH_MOTION_PHASES
                and now - self.approach_observed_at >= TAG_DROPOUT_GRACE_S):
            self.interrupt_nearby_step()
            self.invalidate_approach_sample()
            self.nearby.missing()

    def observe_nearby(self, position, raw_error):
        self.expire_approach_sample(self.observed_at)
        optical = self.range_measurement()
        raw_range = float(np.linalg.norm(position))
        distance = raw_range if optical is None else float(np.linalg.norm(optical))
        standoff = self.range_camera.target_distance_mm / 1000.0
        if min(distance, raw_range) < standoff + NEARBY_MIN_CLEARANCE_M:
            if self.nearby.phase in APPROACH_MOTION_PHASES:
                self.interrupt_nearby_step()
            self.approach_sample_valid = False
            self.nearby.observe(self.observed_at, distance, raw_range, math.inf, standoff)
            return
        sample = self.pixel_measurement()
        if optical is None or sample is None or not sample[1]:
            self.invalidate_approach_sample()
            return
        self.approach_sample_valid = True
        self.approach_observed_at = self.observed_at
        old = self.nearby.phase
        arrived = self.nearby.arrived
        angle = self.measured_roll()
        roll_unsettled = angle is None or abs(angle) > ROLL_TOLERANCE
        self.nearby.observe(self.observed_at, distance, raw_range,
                            max(np.linalg.norm(raw_error), np.linalg.norm(sample[0]), 41 if roll_unsettled else 0), standoff)
        if old in APPROACH_MOTION_PHASES and old != self.nearby.phase:
            self.interrupt_nearby_step()
        if self.nearby.arrived and not arrived:
            self.range_progress = ApproachProgress()
            self.range_profile = 0
            self.range_retry_reference = None

    def update_pixels(self, now):
        if self.approaching and self.range_camera is None:
            self.report("waiting_approach_configuration")
            return
        current = self.current_arm()
        if self.start_joints is None:
            self.start_joints = current
        if self.approaching and (self.nearby.phase not in APPROACH_MOTION_PHASES or not self.approach_sample_ready(now)):
            optical = self.range_measurement()
            detail = "" if optical is None else f"distance_mm={np.linalg.norm(optical) * 1000:.0f}"
            phase = self.nearby.phase
            if phase in APPROACH_MOTION_PHASES:
                phase = "waiting_stable_range"
            if (phase == "waiting_stable_range" and self.pending is None
                    and now >= self.retry_pose_at and self.validity.service_is_ready()):
                self.check_range_wait_pose(now, current)
            self.report(phase, detail)
            return
        if self.pixel_active is not None and self.handle_step_feedback(now, current):
            return

        sample = self.pixel_measurement()
        if sample is None or self.pending is not None or now < max(self.command_until, self.retry_pose_at):
            return
        if not self.validity.service_is_ready():
            self.report("waiting_collision_check")
            return
        error, stable = sample
        detail = f"dx={error[0]:.1f}px dy={error[1]:.1f}px error_px={np.linalg.norm(error):.1f}"
        if not stable:
            self.report("waiting_stable_tag", detail)
            return
        if self.detour_pause_reason:
            self.report_detour_pause(detail)
            return
        optical = None
        if self.approaching:
            optical = self.range_measurement()
            if optical is None:
                if self.range_pose_valid:
                    self.report("waiting_stable_range", detail)
                self.check_range_wait_pose(now, current)
                return
            distance = float(np.linalg.norm(optical))
            standoff = self.range_camera.target_distance_mm / 1000.0
            if self.conservative_range(distance) < standoff:
                self.report("inside_standoff", f"distance_mm={distance * 1000:.0f} {detail}")
                return
            if self.segment_reference is None:
                self.segment_reference = distance, float(np.linalg.norm(error))
        # Leave room for encoder/settling error at physical limits. A joint
        # already in this margin may hold or move inward from its measured pose.
        travel = self.travel_limit - START_TOLERANCE
        lower = np.maximum.reduce((self.limits[:, 0], self.start_joints - travel,
                                   np.minimum(current, self.limits[:, 0] + JOINT_FEEDBACK_MARGIN)))
        upper = np.minimum.reduce((self.limits[:, 1], self.start_joints + travel,
                                   np.maximum(current, self.limits[:, 1] - JOINT_FEEDBACK_MARGIN)))
        if self.approaching and self.nearby.phase == "aim_only":
            self.update_aim(now, current, lower, upper, error, detail, optical)
            return
        if self.detour_guard is not None:
            self.update_detour(now, current, error, distance, lower, upper)
            return
        if self.approaching and distance > standoff + STOP_MARGIN_M + 0.001 and self.maybe_rebase(
            now, current, error, distance,
        ):
            return
        deadband = (9.0 if self.approaching else 7.0) + (3.0 if self.centered else 0.0)
        self.centered = np.max(np.abs(error)) <= deadband
        if self.centered:
            angle = self.measured_roll()
            if angle is None:
                self.report("waiting_stable_tag", detail)
                return
            if abs(angle) > ROLL_TOLERANCE:
                self.update_aim(now, current, lower, upper, error, detail, optical)
                return
            if self.approaching:
                self.center_before_advance = False
                self.update_approach(now, current, lower, upper, error, detail, optical)
            else:
                self.report("centered", detail)
            return
        if self.approaching and not self.center_before_advance:
            if self.update_approach(now, current, lower, upper, error, detail, optical, aligning=True):
                return
        self.update_aim(now, current, lower, upper, error, detail, optical)

    def reject_aim_feedback(self, error):
        self.aim_bad_steps += 1
        if self.aim_bad_steps >= 6:
            self.aim_bad_reference = error

    def observe_aim(self, step, current, error):
        change = error - step.error
        motion = current - step.start
        if np.linalg.norm(change) <= 12.0 and np.max(np.abs(motion)) >= 0.00035:
            update = self.feature_update(step.jacobian, motion, change / self.camera.focal_length_px)
            self.feature_correction[:2] = np.clip(self.feature_correction[:2] + update, -3.0, 3.0)
        angle = self.measured_roll()
        roll_progress = step.roll is not None and angle is not None and abs(step.roll) - abs(angle) > math.radians(.07)
        if np.linalg.norm(step.error) - np.linalg.norm(error) < 0.2 and not roll_progress:
            self.reject_aim_feedback(error)
        else:
            self.aim_bad_steps = 0
        self.aim_profile = 0
        self.aim_retry_reference = None

    def update_aim(self, now, current, lower, upper, error, detail, optical):
        if self.aim_bad_reference is not None:
            if np.linalg.norm(error - self.aim_bad_reference) <= 14.0:
                if optical is not None and self.maybe_detour(now, current, lower, upper, error, optical):
                    return
                self.report("aim_progress_unverified", detail)
                return
            self.aim_bad_steps, self.aim_bad_reference = 0, None
        focal = self.camera.focal_length_px
        if optical is None:
            optical = np.r_[error / focal, 1.0] * np.median(self.aim_depths)
        model = self.camera_differential(optical)
        if model is None:
            self.report("waiting_camera_pose", detail)
            return
        jacobian, camera_jacobian = model
        if self.aim_retry_reference is not None:
            joints, prior_error = self.aim_retry_reference
            if np.max(np.abs(current - joints)) > 0.003 or np.linalg.norm(error - prior_error) > 5.0:
                self.aim_profile = 0
                self.aim_retry_reference = None
                self.rejected_contacts = ""
        limit = self.joint_step * 0.82
        step_lower, step_upper = np.maximum(lower, current - limit), np.minimum(upper, current + limit)
        roll = self.roll_constraint(current)
        for profile in range(self.aim_profile, 3 + len(ARM)):
            step = aim_step(current, step_lower, step_upper, jacobian[:2], camera_jacobian, error, focal, profile, roll)
            if step is not None:
                self.aim_profile = profile
                self.aim_retry_reference = current, error
                if self.phase != "current_pose_collision":
                    self.report("tracking", detail)
                self.check_pixel_step(now, step)
                return
        if self.aim_retry_reference is None:
            self.aim_retry_reference = current, error
        self.aim_profile = 3 + len(ARM)
        if self.maybe_detour(now, current, lower, upper, error, optical):
            return
        phase = "aim_path_collision" if self.rejected_contacts else "aim_ik_limited"
        self.report(phase, f"{detail} {self.rejected_contacts}".strip())

    def range_measurement(self, after=-math.inf):
        return filtered_range(self.range_frames, max(after, time.monotonic() - FRESH_S))

    def conservative_range(self, filtered_distance):
        # A newly close raw measurement must still stop inward movement.
        return min(filtered_distance, float(np.linalg.norm(self.range_frames[-1][1])))

    def observe_approach(self, step, current, error, distance):
        motion = current - step.start
        change = np.r_[(error - step.error) / self.range_camera.focal_length_px, distance - step.distance]
        if np.linalg.norm(error - step.error) > 9.0 or abs(change[2]) > 0.015:
            return
        # Correct the nominal model using actual joint travel and the settled image.
        update = self.feature_update(step.jacobian, motion, change)
        self.feature_correction[:2] = np.clip(self.feature_correction[:2] + update[:2], -3.0, 3.0)
        # Millimetre-scale range noise during a small joint move is large
        # relative to the physical range derivative. Bound its learned effect.
        self.feature_correction[2] = np.clip(self.feature_correction[2] + 0.25 * update[2], -0.12, 0.12)

    @staticmethod
    def feature_update(jacobian, motion, change):
        residual = change - jacobian @ motion
        return 0.65 * np.outer(residual, motion) / (motion @ motion + 0.0015 ** 2)

    def camera_differential(self, optical):
        pose = self.link_pose(TCP)
        frames = [self.link_pose(child) for child, _ in self.joint_frames]
        if pose is None or any(frame is None for frame in frames):
            return None
        tcp, orientation = pose
        camera = tcp + rotate(orientation, self.camera_offset)
        to_world = np.column_stack([rotate(orientation, axis) for axis in self.optical_basis.T])
        target = camera + to_world @ optical
        self.show_target(camera, target)
        axes = [rotate(rotation, local_axis) for (_, rotation), (_, local_axis) in zip(frames, self.joint_frames)]
        origins = np.array([point for point, _ in frames])
        optical_jacobian = -to_world.T @ np.cross(axes, target - origins).T
        return feature_jacobian(optical, optical_jacobian) + self.feature_correction, np.cross(axes, camera - origins).T

    def update_approach(self, now, current, lower, upper, error, detail, optical, *, aligning=False):
        distance = float(np.linalg.norm(optical))
        standoff = self.range_camera.target_distance_mm / 1000.0
        focal = self.range_camera.focal_length_px
        if aligning and (np.linalg.norm(error) > focal * COMBINED_BEARING_LIMIT
                         or distance <= standoff + STOP_MARGIN_M + 0.001):
            return False
        detail = f"distance_mm={distance * 1000:.0f} standoff_mm={standoff * 1000:.0f} {detail}"
        if distance <= standoff + STOP_MARGIN_M + 0.001:
            self.report("at_standoff", detail)
            return True
        if not self.range_progress.check(distance):
            if aligning:
                return False
            if self.maybe_model_segment(now, current, lower, upper, error, optical):
                return True
            self.report("range_progress_unverified", detail)
            return True
        model = self.camera_differential(optical)
        if model is None:
            self.report("waiting_camera_pose", detail)
            return True
        jacobian, camera_jacobian = model
        if self.range_retry_reference is not None:
            previous, previous_range, previous_error, was_aligning = self.range_retry_reference
            if (np.max(np.abs(current - previous)) > 0.003 or abs(distance - previous_range) > 0.035
                    or np.linalg.norm(error - previous_error) > 4.0 or aligning != was_aligning):
                self.range_profile = 0
                self.range_retry_reference = None
        limit = self.joint_step * 0.82
        step_lower, step_upper = np.maximum(lower, current - limit), np.minimum(upper, current + limit)
        roll = self.roll_constraint(current)
        for profile in range(self.range_profile, 3 + len(ARM)):
            step = approach_step(current, step_lower, step_upper, distance, jacobian, camera_jacobian, error,
                                 focal, standoff, profile, self.range_progress.remaining, aligning=aligning,
                                 speed_scale=self.get_parameter("max_joint_speed_deg_s").value / 2.0, roll=roll)
            if step is not None:
                self.range_profile = profile
                self.range_retry_reference = current, distance, error, aligning
                self.report("aligning_approach" if aligning else "approaching", detail)
                self.check_pixel_step(now, step)
                return True
        self.range_profile = 3 + len(ARM)
        if self.range_retry_reference is None:
            self.range_retry_reference = current, distance, error, aligning
        if aligning:
            return False
        if self.maybe_detour(now, current, lower, upper, error, optical):
            return True
        if np.max(np.abs(error)) > 9.0:
            self.centered = False
            self.range_profile = 0
        self.report("approach_limited", f"{detail} {self.rejected_contacts}".strip())
        return True

    def maybe_detour(self, now, current, lower, upper, error, optical):
        if not self.approaching or self.range_progress.blocked or self.nearby.phase != "advance":
            return False
        distance = float(np.linalg.norm(optical))
        if distance <= self.range_camera.target_distance_mm / 1000.0 + STOP_MARGIN_M:
            return False
        if self.maybe_model_segment(now, current, lower, upper, error, optical):
            return True
        if self.detour_scene is not None:
            old_error, old_distance = self.detour_scene
            if np.linalg.norm(error - old_error) > 35.0 or abs(distance - old_distance) > 0.045:
                self.detour_attempts = 0
                self.detour_scene = None
                self.detour_failure = ""
        if self.detour_attempts >= MAX_ATTEMPTS:
            self.report("detour_no_path", self.detour_failure or self.rejected_contacts)
            return True
        if not self.planner.service_is_ready():
            self.report("waiting_detour_planner")
            return True
        pose = self.link_pose(TCP)
        if pose is None:
            self.report("waiting_camera_pose")
            return True
        tcp, orientation = pose
        viewpoints = candidate_viewpoints(tcp, orientation, self.camera_offset, self.optical_basis,
                                         optical, self.detour_attempts + 1)
        joint_goals = ()
        if self.detour_attempts == 0 and self.segment_endpoints is not None:
            seed, seed_error, seed_range, endpoints = self.segment_endpoints
            if self.detour_seed_matches(seed, seed_error, seed_range):
                joint_goals = endpoints
        request = plan_request(self.joint_state, ARM, BASE, TCP, lower, upper,
                               () if joint_goals else viewpoints, joint_goals)
        if not request.motion_plan_request.goal_constraints:
            return False
        future = self.validity_request(now, current)
        generation = self.generation
        future.add_done_callback(lambda result: self.on_detour_seed(
            result, generation, request, current, lower, upper, error, distance,
        ))
        return True

    def maybe_rebase(self, now, current, error, distance):
        if self.segment_reference is None or np.max(np.abs(current - self.start_joints)) < math.radians(8.5):
            return False
        previous_range, previous_error = self.segment_reference
        image_error = float(np.linalg.norm(error))
        if previous_range - distance < 0.008 and (previous_error - image_error < 12.0 or distance > previous_range + 0.004):
            return False
        if self.segment_rebases >= MAX_APPROACH_REBASES:
            self.report("detour_no_path", "segment_budget")
            return True
        if not self.rebase.service_is_ready():
            self.report("detour_no_path", "rebase_unavailable")
            return True
        future = self.validity_request(now, current)
        generation, stamp = self.generation, self.enabled_stamp
        future.add_done_callback(lambda result: self.on_rebase_check(
            result, generation, stamp, current, error, distance,
        ))
        return True

    def on_rebase_check(self, future, generation, stamp, current, error, distance):
        now = self.take_result(future, generation)
        if now is None or future.exception() is not None:
            return
        result = future.result()
        if not result.valid:
            self.retry_pose_at = now + 0.5
            self.report("current_pose_collision", self.collision_contacts(result))
            return
        if not self.detour_seed_matches(current, error, distance):
            return
        request = self.rebase.call_async(Trigger.Request())
        self.pending = request, now + 0.6, self.rebase
        request.add_done_callback(lambda reply: self.on_rebased(reply, stamp, current, error, distance))

    def on_rebased(self, future, stamp, current, error, distance):
        if self.pending is None or self.pending[0] is not future:
            return
        self.pending = None
        if not self.enabled or self.enabled_stamp != stamp:
            return
        reply = None if future.exception() is not None else future.result()
        self.retry_pose_at = time.monotonic() + 0.25
        if reply is None or not reply.success:
            self.report("waiting_rebase_feedback")
            return
        # The driver checks stationarity and captures its origin atomically.
        # Reserve extra travel margin for the small difference between samples.
        self.start_joints = current
        self.segment_reference = distance, float(np.linalg.norm(error))
        self.segment_rebases += 1
        self.detour_attempts = 0
        self.detour_failure = ""
        self.detour_scene = self.segment_trial = None
        self.aim_profile = self.range_profile = 0
        self.aim_retry_reference = self.range_retry_reference = None
        self.report("approach_rebased", f"distance_mm={distance * 1000:.0f}")

    def maybe_model_segment(self, now, current, lower, upper, error, optical):
        distance = float(np.linalg.norm(optical))
        if self.segment_trial is not None:
            joints, previous_error, previous_range = self.segment_trial
            if (np.max(np.abs(current - joints)) < 0.004
                    and np.linalg.norm(error - previous_error) < 8.0 and abs(distance - previous_range) < 0.012):
                return False
        pose = self.link_pose(TCP)
        if pose is None:
            return False
        tcp, orientation = pose
        origin, basis, _, _ = self.camera_model.camera(current)
        expected = np.column_stack([rotate(orientation, axis) for axis in self.optical_basis.T])
        if (np.linalg.norm(origin - tcp - rotate(orientation, self.camera_offset)) > 0.003
                or np.max(np.abs(basis - expected)) > 0.018):
            return False
        floor = self.range_camera.target_distance_mm / 1000.0 + STOP_MARGIN_M
        if self.segment_job is None:
            future = self.segment_worker.submit(
                self.camera_model.recovery_paths, current.copy(), lower.copy(), upper.copy(),
                optical.copy(), error.copy(), self.range_camera.focal_length_px, floor, self.measured_roll())
            self.segment_job = future, self.generation, current, error, distance
            self.report("checking_approach_segment", f"distance_mm={distance * 1000:.0f}")
            return True
        future, generation, seed, seed_error, seed_range = self.segment_job
        if not future.done():
            return True
        self.segment_job = None
        if generation != self.generation or not self.detour_seed_matches(seed, seed_error, seed_range):
            return True
        try:
            candidates = future.result()
        except (ArithmeticError, ValueError, np.linalg.LinAlgError) as exc:
            self.get_logger().warning(f"Local approach IK failed: {exc}")
            candidates = ()
        current, error, distance = seed, seed_error, seed_range
        # A blocked straight segment can still have a reachable joint-space
        # endpoint. Give OMPL that endpoint before asking it to sample TCP poses.
        self.segment_endpoints = seed, seed_error, seed_range, tuple(path[-1] for path in candidates)
        if not candidates:
            self.segment_trial = current, error, distance
            return False
        self.report("checking_approach_segment", f"distance_mm={distance * 1000:.0f}")
        self.check_model_segment(now, current, error, distance, candidates, 0)
        return True

    def check_model_segment(self, now, current, error, distance, candidates, index):
        first = index == 0
        future = self.validity_request(now, current if first else candidates[0][index - 1])
        generation = self.generation
        future.add_done_callback(lambda result: self.on_model_segment_checked(
            result, generation, current, error, distance, candidates, index,
        ))

    def on_model_segment_checked(self, future, generation, current, error, distance, candidates, index):
        now = self.take_result(future, generation)
        if now is None or future.exception() is not None or not self.detour_seed_matches(current, error, distance):
            return
        result = future.result()
        if not result.valid:
            self.rejected_contacts = self.collision_contacts(result)
            if index == 0:
                self.retry_pose_at = now + 0.5
                self.report("current_pose_collision", self.rejected_contacts)
            elif len(candidates) > 1:
                self.check_model_segment(now, current, error, distance, candidates[1:], 0)
            else:
                self.segment_trial = current, error, distance
            return
        if index < len(candidates[0]):
            self.check_model_segment(now, current, error, distance, candidates, index + 1)
            return
        # A confirmed route interrupted by stale feedback can be solved again.
        # Only cache exhaustion after all geometry alternatives have failed.
        self.segment_trial = None
        self.segment_alternates = (current, error, distance, candidates[1:])
        self.model_segment = distance, float(np.linalg.norm(error))
        # Model candidates are straight joint-space segments. Their samples
        # verify clearance. Execution subdivides the segment at the chosen speed
        # and collision-checks each measured-to-commanded edge again.
        self.detour_path.append(candidates[0][-1])
        self.detour_guard = self.model_segment
        self.report("detouring", f"distance_mm={distance * 1000:.0f} planned_segment=true")

    def on_detour_seed(self, future, generation, request, current, lower, upper, error, distance):
        now = self.take_result(future, generation)
        if now is None:
            return
        if future.exception() is not None:
            self.report("waiting_collision_check")
            return
        result = future.result()
        if not result.valid:
            self.retry_pose_at = now + 0.5
            self.report("current_pose_collision", self.collision_contacts(result))
            return
        if not self.planner.service_is_ready() or not self.detour_seed_matches(current, error, distance):
            return
        self.detour_attempts += 1
        self.detour_scene = error, distance
        self.report("detour_planning", f"attempt={self.detour_attempts}")
        plan = self.planner.call_async(request)
        self.pending = plan, now + 2.5, self.planner
        plan.add_done_callback(lambda outcome: self.on_detour_plan(
            outcome, generation, current, lower, upper, error, distance,
        ))

    def detour_seed_matches(self, current, error, distance):
        if not self.approach_sample_ready(time.monotonic()):
            return False
        pixels = self.pixel_measurement()
        optical = self.range_measurement()
        return (pixels is not None and pixels[1] and optical is not None
                and np.linalg.norm(pixels[0] - error) <= 7.0
                and abs(float(np.linalg.norm(optical)) - distance) <= 0.015
                and np.max(np.abs(self.current_arm() - current)) <= START_TOLERANCE)

    def on_detour_plan(self, future, generation, current, lower, upper, error, distance):
        if self.take_result(future, generation) is None:
            return
        response = None if future.exception() is not None else future.result().motion_plan_response
        if response is None or response.error_code.val != MoveItErrorCodes.SUCCESS:
            detail = "planner_error" if response is None else f"moveit_error={response.error_code.val}"
            self.detour_failure = detail
            self.report("detour_no_path", self.detour_failure)
            return
        path = checked_plan_path(response.trajectory, ARM, current, lower, upper)
        if path is None:
            self.detour_failure = "rejected_path"
            self.report("detour_no_path", self.detour_failure)
            return
        if not self.detour_seed_matches(current, error, distance):
            # A new view should produce a new planning request.
            self.detour_attempts -= 1
            self.retry_pose_at = time.monotonic() + 0.15
            self.report("waiting_stable_tag", "planning_seed_changed")
            return
        self.detour_path.extend(path)
        self.detour_guard = distance, float(np.linalg.norm(error))
        self.report("detouring", f"distance_mm={distance * 1000:.0f}")

    def abort_detour(self, reason, *, pause=False, detail=""):
        self.detour_path.clear()
        self.segment_alternates = None
        self.detour_guard = None
        self.model_segment = None
        self.detour_failure = reason
        self.detour_pause_reason = reason if pause else None
        self.detour_pause_detail = detail if pause else ""
        if pause:
            self.report_detour_pause()
        else:
            self.report("detour_no_path", reason)

    def report_detour_pause(self, detail=""):
        self.report("detour_paused", f"reason={self.detour_pause_reason} {self.detour_pause_detail} {detail}".strip())

    def update_detour(self, now, current, error, distance, lower, upper):
        excess = np.maximum(lower - current, current - upper)
        axis = int(np.argmax(excess))
        if excess[axis] > START_TOLERANCE:
            self.abort_detour("detour_joint_bounds", pause=True, detail=(
                f"{ARM[axis]}={math.degrees(current[axis]):.2f}deg "
                f"limits_deg={math.degrees(lower[axis]):.2f}..{math.degrees(upper[axis]):.2f}"
            ))
            return
        problem = self.detour_view_problem(error, distance)
        if problem is not None:
            reason, detail = problem
            self.abort_detour(reason, detail=detail)
            self.retry_pose_at = now + 0.25
            return
        while self.detour_path and np.max(np.abs(self.detour_path[0] - current)) <= JOINT_ARRIVAL_RAD:
            self.detour_path.popleft()
        if not self.detour_path:
            self.detour_guard = None
            self.aim_profile = self.range_profile = 0
            self.aim_retry_reference = self.range_retry_reference = None
            self.rejected_contacts = ""
            self.centered = False
            self.feature_correction.fill(0.0)
            if self.model_segment is not None:
                initial_range, initial_error = self.model_segment
                self.model_segment = None
                if initial_range - distance >= 0.0015:
                    self.range_progress = ApproachProgress()
                elif initial_error - np.linalg.norm(error) < 3.0:
                    self.segment_trial = current, error, distance
                    self.range_progress.blocked = True
            if self.range_progress.reference is not None:
                self.range_progress.reference = distance
            self.report("detour_complete", f"distance_mm={distance * 1000:.0f}")
            return
        change = self.detour_path[0] - current
        scale = min(1.0, self.joint_step * 0.82 / np.max(np.abs(change)))
        goal = np.clip(current + scale * change, lower, upper)
        if np.max(np.abs(goal - current)) < 1e-5:
            self.abort_detour("joint_limit_margin")
            return
        roll = self.roll_constraint(current)
        if roll is not None and abs(roll[0] - roll[1] @ (goal-current)) > max(
                math.radians(4), abs(roll[0]) + math.radians(.3)):
            self.abort_detour("roll_limit")
            self.segment_trial = current, error, distance
            return
        self.check_pixel_step(now, DetourStep(current, goal, error, distance))

    def detour_view_problem(self, error, distance):
        start_distance, start_error = self.detour_guard
        standoff = self.range_camera.target_distance_mm / 1000.0
        near, far = max(standoff + STOP_MARGIN_M, start_distance - 0.028), start_distance + 0.075
        if not near < distance <= far:
            return "detour_range_bounds", f"distance_mm={distance * 1000:.1f} limits_mm={near * 1000:.1f}..{far * 1000:.1f}"
        offset, limit = np.linalg.norm(error), max(48.0, start_error + 22.0)
        if offset > limit:
            return "detour_image_bounds", f"offset_px={offset:.1f} limit_px={limit:.1f}"
        return None

    def validity_request(self, now, positions):
        joints = dict(zip(self.joint_state.name, self.joint_state.position))
        joints.update(zip(ARM, map(float, positions)))
        state = RobotState(
            joint_state=JointState(name=list(joints), position=list(joints.values())), is_diff=True,
        )
        request = GetStateValidity.Request(robot_state=state, group_name="arm")
        future = self.validity.call_async(request)
        self.pending = future, now + 0.2, self.validity
        return future

    @staticmethod
    def collision_contacts(result):
        return " ".join(f"{item.contact_body_1}/{item.contact_body_2}" for item in result.contacts[:2]) or "invalid_state"

    def check_range_wait_pose(self, now, current):
        future = self.validity_request(now, current)
        generation = self.generation
        future.add_done_callback(lambda result: self.on_range_wait_pose(result, generation))

    def on_range_wait_pose(self, future, generation):
        now = self.take_result(future, generation)
        if now is None or future.exception() is not None:
            return
        result = future.result()
        self.range_pose_valid = result.valid
        self.retry_pose_at = now + 0.25
        if not self.range_pose_valid:
            self.report("current_pose_collision", self.collision_contacts(result))

    def check_pixel_step(self, now, step, positions=None):
        first = positions is None
        if first:
            positions = tuple(waypoint_samples(step.start, step.goal, self.limits[:, 0], self.limits[:, 1]))
        future = self.validity_request(now, positions[0])
        generation = self.generation
        future.add_done_callback(
            lambda result: self.on_pixel_check(result, generation, step, positions[1:], first),
        )

    def on_pixel_check(self, future, generation, step, remaining, first):
        now = self.take_result(future, generation)
        if now is None:
            return
        if self.approaching and not self.approach_sample_ready(now):
            return
        result = None if future.exception() is not None else future.result()
        advancing = isinstance(step, ApproachStep)
        detouring = isinstance(step, DetourStep)
        if result is None:
            self.report("waiting_collision_check")
            return
        if not result.valid:
            self.rejected_contacts = self.collision_contacts(result)
            if first:
                if detouring:
                    self.abort_detour(self.rejected_contacts)
                self.retry_pose_at = now + 0.5
                self.report("current_pose_collision", self.rejected_contacts)
                return
            if advancing:
                self.range_profile += 1
            elif detouring:
                alternatives = self.segment_alternates
                self.abort_detour(self.rejected_contacts)
                if alternatives is not None:
                    seed, seed_error, seed_range, paths = alternatives
                    if self.detour_seed_matches(seed, seed_error, seed_range):
                        if paths:
                            self.check_model_segment(now, seed, seed_error, seed_range, paths, 0)
                        else:
                            self.segment_trial = seed, seed_error, seed_range
            else:
                self.aim_profile += 1
            return
        sample = self.pixel_measurement()
        if (sample is None or not sample[1] or np.linalg.norm(sample[0] - step.error) > 4
                or np.max(np.abs(self.current_arm() - step.start)) > START_TOLERANCE):
            return
        if remaining:
            if first and self.phase == "current_pose_collision":
                self.report("approaching" if advancing else "tracking")
            self.check_pixel_step(now, step, remaining)
            return
        if (np.max(np.abs(step.goal - self.current_arm())) > self.joint_step
                or np.linalg.norm(self.pixel_frames[-1][1] - sample[0]) > 8.0):
            return
        if self.approaching:
            optical = self.range_measurement()
            if optical is None:
                return
            distance = float(np.linalg.norm(optical))
            safe_distance = self.conservative_range(distance)
            standoff = self.range_camera.target_distance_mm / 1000.0
            if self.nearby.phase not in APPROACH_MOTION_PHASES:
                return
            if (advancing or detouring) and self.nearby.phase != "advance":
                return
            # Aim steps can translate the camera by up to 1.5 mm.
            if safe_distance < standoff + NEARBY_MIN_CLEARANCE_M + (0 if advancing or detouring else 0.0015):
                return
        if advancing:
            error = sample[0]
            focal = self.range_camera.focal_length_px
            predicted = error + focal * (step.jacobian[:2] @ (step.goal - self.current_arm()))
            if (safe_distance - standoff - STOP_MARGIN_M < step.travel - 1e-8
                    or abs(distance - step.distance) > 0.012
                    or not approach_image_ok(error, predicted, focal, step.aligning)):
                return
            self.range_progress.sent(step)
            self.range_profile = 0
            self.range_retry_reference = None
        elif detouring:
            problem = self.detour_view_problem(sample[0], distance)
            if problem is not None:
                reason, detail = problem
                self.abort_detour(reason, detail=detail)
                self.retry_pose_at = now + 0.25
                return
            if abs(distance - step.distance) > 0.012 or self.detour_view_problem(sample[0], safe_distance) is not None:
                return
            self.report("detouring", f"distance_mm={distance * 1000:.0f}")
        self.rejected_contacts = ""
        self.send_waypoint(list(map(float, step.goal)), WAYPOINT_S)
        self.command_until = now + WAYPOINT_S
        self.pixel_active = step, now

    def request_step(self, now, tcp, orientation):
        request = GetPositionIK.Request()
        ik = request.ik_request
        ik.group_name, ik.ik_link_name = "arm", TCP
        ik.robot_state = RobotState(joint_state=self.joint_state, is_diff=True)
        ik.pose_stamped.header.frame_id = BASE
        ik.pose_stamped.pose.position = position_message(tcp)
        x, y, z, w = map(float, orientation)
        ik.pose_stamped.pose.orientation = Quaternion(x=x, y=y, z=z, w=w)
        ik.avoid_collisions = True
        ik.timeout.nanosec = 50_000_000
        future = self.ik.call_async(request)
        self.pending = future, now + 0.20, self.ik
        generation = self.generation
        future.add_done_callback(lambda result: self.on_solution(result, generation))

    def take_result(self, future, generation):
        if self.pending is None or future is not self.pending[0]:
            return None
        self.pending = None
        now = time.monotonic()
        if generation != self.generation or not self.fresh(now):
            return None
        return now

    def on_solution(self, future, generation):
        now = self.take_result(future, generation)
        if now is None:
            return
        result = None if future.exception() is not None else future.result()
        if result is None or result.error_code.val != MoveItErrorCodes.SUCCESS:
            self.failures += 1
            return
        joints = result.solution.joint_state
        solution = dict(zip(joints.name, joints.position))
        if not all(name in solution and math.isfinite(solution[name]) for name in ARM):
            self.failures += 1
            return
        self.command_joint_goal([solution[name] for name in ARM], now)

    def command_joint_goal(self, target, now):
        current = dict(zip(self.joint_state.name, self.joint_state.position))
        step = max(abs(value - current[name]) for name, value in zip(ARM, target))
        if not 0.00012 < step <= self.joint_step + 1e-8:
            self.failures += 1
            return
        self.send_waypoint(list(map(float, target)), WAYPOINT_S)
        self.command_until = now + WAYPOINT_S
        self.failures = 0

    def send_waypoint(self, positions, seconds):
        point = JointTrajectoryPoint(positions=positions, time_from_start=Duration(seconds=seconds).to_msg())
        message = JointTrajectory(joint_names=list(ARM), points=[point])
        if self.live:
            message.header.stamp = self.get_clock().now().to_msg()
        (self.approach_output if self.approaching else self.output).publish(message)

    def show_target(self, camera, target):
        marker = Marker(
            ns="apriltag", id=0, type=Marker.SPHERE,
            lifetime=Duration(seconds=0.5).to_msg(),
        )
        marker.header.frame_id = BASE
        marker.pose.orientation.w = 1.0
        marker.pose.position = position_message(target)
        marker.scale.x = marker.scale.y = marker.scale.z = 0.026
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.15, 0.85, 0.5, 0.9
        ray = Marker(ns="apriltag", id=1, type=Marker.LINE_STRIP, lifetime=marker.lifetime)
        ray.header.frame_id = BASE
        ray.pose.orientation.w = 1.0
        ray.scale.x = 0.004
        ray.color = marker.color
        ray.points = [position_message(camera), position_message(target)]
        self.markers.publish(MarkerArray(markers=[marker, ray]))


def main():
    rclpy.init()
    node = None
    try:
        node = TagTracker()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
