"""ROS 2 trajectory controller for the physical B601-DM on Jetson."""

import argparse
from collections import deque
from dataclasses import asdict, dataclass
import fcntl
import math
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from motorbridge import Controller, Mode
from motorbridge.damiao_registers import RID_CTRL_MODE
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future
from rebotarm_msgs.msg import CanInterface
from rebotarm_msgs.srv import ListCanInterfaces, SelectCanInterface, SetZero
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from robotending.arm.contract import (
    ARM, ARM102_WAYPOINT, FEEDBACK_LIMIT_S, TAG_SPEED, TAG_TRAVEL, TRAJECTORY_SPEED_LIMIT_DEG_S, joint_limits,
)
from robotending_core.arm.tracking_limits import MAX_TAG_SPEED_DEG_S
from robotending_core.arm.zero_offsets import JointZeroOffsets
from robotending_core.station_paths import state_directory
from .can_bus import CanBus, DEFAULT_PORT
from .gripper import GripperDrive


ZERO_OFFSETS_PATH = state_directory() / "real-arm-zero-offsets.json"
PORT = DEFAULT_PORT
STATUS = "/rebotarm/control_mode"
TAG_WAYPOINT = "/rebotarm/tag_tracking/physical_waypoint"
FEEDBACK_BOUND_TOLERANCE_RAD = 0.00025
TICK_S = 0.05
MAX_TRAJECTORY_LEAD_RAD = 0.020
FOLLOWING_ERROR_RAD = 0.05
TRAJECTORY_STALL_S = 1.25
SOFT_LEAD_RAD = MAX_TRAJECTORY_LEAD_RAD * .5
MOTOR_ACCEL_RAD_S2 = math.radians(24)
MIN_MOTOR_SPEED = math.radians(.4)
POSITION_REGISTER = 80  # DM p_m: independent position read with a reply timeout.
ARM102_WAYPOINT_TIMEOUT_S = 0.22
FINGER_RANGE_M = 0.0285
GRIPPER_OPEN_RAD = -5.0


def point_time(point):
    return point.time_from_start.sec + point.time_from_start.nanosec / 1e9


def interpolate(points, elapsed):
    for (start, first), (end, second) in zip(points, points[1:]):
        if elapsed < end:
            fraction = (elapsed - start) / (end - start)
            return tuple(a + (b - a) * fraction for a, b in zip(first, second))
    return points[-1][1]


@dataclass
class TrajectoryRun:
    handle: object
    done: Future
    points: list
    tick_at: float
    advanced_at: float
    elapsed: float = 0.0
    rate: float = 0.0

    def next_target(self, now, measured, indices):
        # Slow the common path clock rather than clipping individual axes.
        # A delayed CAN read must not advance through several missed ticks.
        dt = min(TICK_S, max(0., now - self.tick_at))
        self.tick_at = now
        end = self.points[-1][0]
        preview = interpolate(self.points, min(self.elapsed + dt, end))
        lead = max(abs(preview[i] - measured[i]) for i in indices)
        margin = min(1., max(0., (MAX_TRAJECTORY_LEAD_RAD-lead)/(MAX_TRAJECTORY_LEAD_RAD-SOFT_LEAD_RAD)))
        wanted = margin * margin * (3. - 2.*margin)
        if wanted < .02:
            wanted = 0.
        self.rate += max(-5.*dt, min(3.*dt, wanted-self.rate))
        if self.rate == 0. and self.elapsed < end:
            return None
        candidate = min(self.elapsed + dt*self.rate, end)
        target = interpolate(self.points, candidate)
        if max(abs(target[i] - measured[i]) for i in indices) > MAX_TRAJECTORY_LEAD_RAD:
            self.rate = 0.
            return None
        if candidate > self.elapsed:
            self.elapsed = candidate
            self.advanced_at = now
        return target


class MotorSpeedRamp:
    def __init__(self):
        self.at = -math.inf
        self.signed = [0.] * len(ARM)

    def caps(self, now, target, measured, requested, limits, *, synchronize=False):
        gap = max(0., now-self.at)
        dt = min(gap, TICK_S)
        if gap > FEEDBACK_LIMIT_S:
            self.signed = [0.] * len(ARM)
        self.at = now
        result = []
        for i, (position, actual, want, limit) in enumerate(zip(target, measured, requested, limits)):
            error = position - actual
            previous = self.signed[i] if error >= 0. else -self.signed[i]
            previous = max(0., previous)
            # POS_VEL takes a positive speed ceiling. The motor picks the direction.
            brake = math.sqrt(2.*MOTOR_ACCEL_RAD_S2*abs(error))
            change = MOTOR_ACCEL_RAD_S2*dt
            speed = max(previous-change, min(previous+change, want, brake))
            speed = min(limit, max(MIN_MOTOR_SPEED, speed))
            result.append(speed)
        errors = [goal-pos for goal,pos in zip(target,measured)]
        if synchronize:
            duration = max(abs(e)/v for e,v in zip(errors,result))
            if duration > 0.:
                result = [min(v,max(math.radians(.1),abs(e)/duration)) for e,v in zip(errors,result)]
        self.signed = [math.copysign(v,e) for v,e in zip(result,errors)]
        return result


class DamiaoArm:
    def __init__(self, port, transport="dm-serial"):
        self.bus = Controller(channel=port) if transport == "socketcan" else Controller.from_dm_serial(port, 921600)
        self.motors = []
        try:
            for i in range(1, 8):
                self.motors.append(self.bus.add_damiao_motor(i, i + 0x10, "4340P" if i <= 3 else "4310"))
        except RuntimeError:
            self.close()
            raise

    def sample(self):
        start = time.monotonic()
        for motor in self.motors:
            motor.request_feedback()
        self.bus.poll_feedback_once()
        positions = []
        deadline = start + FEEDBACK_LIMIT_S
        for index, motor in enumerate(self.motors, 1):
            for attempt in range(2):
                remaining_ms = int((deadline - time.monotonic()) * 1000)
                if remaining_ms < 1:
                    raise RuntimeError("Motor feedback round exceeded its deadline")
                try:
                    positions.append(motor.get_register_f32(POSITION_REGISTER, min(40, remaining_ms)))
                    break
                except RuntimeError as exc:
                    if attempt == 1:
                        raise RuntimeError(f"Motor {index} did not reply to two position reads: {exc}") from exc
        states = tuple(motor.get_state() for motor in self.motors)
        if time.monotonic() - start > FEEDBACK_LIMIT_S or any(state is None for state in states):
            raise RuntimeError("Incomplete motor feedback")
        if not all(math.isfinite(value) for value in positions):
            raise RuntimeError("Invalid motor position")
        return tuple(positions), states

    def arm(self, indices, positions, speed):
        for i in indices:
            if self.motors[i].get_register_u32(RID_CTRL_MODE, 100) != Mode.POS_VEL:
                raise RuntimeError(f"{ARM[i]} must already be in POS_VEL mode")
        for i in indices:
            self.motors[i].send_pos_vel(positions[i], speed)
            self.motors[i].enable()
            self.motors[i].send_pos_vel(positions[i], speed)

    def send(self, indices, positions, speed):
        for i in indices:
            self.motors[i].send_pos_vel(positions[i], speed)

    def send_synchronized(self, indices, positions, speeds):
        for i in indices:
            self.motors[i].send_pos_vel(positions[i], speeds[i])

    def disable(self, indices):
        failed = []
        for i in indices:
            try:
                self.motors[i].disable()
            except RuntimeError:
                failed.append(ARM[i])
        if failed:
            raise RuntimeError(f"Disable failed for {', '.join(failed)}")

    def close(self):
        for motor in self.motors:
            motor.close()
        self.bus.close()


class RealArm(Node):
    def __init__(self, port, motion, test_wrist, zero_path=ZERO_OFFSETS_PATH):
        super().__init__("b601_dm_controller")
        self.can_bus = CanBus()
        self.transport, self.port = self.can_bus.load(port)
        self.motion = motion or test_wrist
        self.test_wrist = test_wrist
        self.indices = (5,) if test_wrist else tuple(range(6))
        self.speed = math.radians(2 if test_wrist else TRAJECTORY_SPEED_LIMIT_DEG_S)
        self.limits = joint_limits()
        self.zero = JointZeroOffsets(zero_path, ARM)
        self.arm = None
        self.sample = self.raw_sample = self.states = None
        self.sample_at = self.retry_at = self.arm_at = -math.inf
        self.granted = self.powered = False
        self.mode = "disabled" if self.motion else "read_only"
        self.origin = self.last_goal = self.active = None
        self.goal_reserved = False
        self.waypoint_stamp = 0
        self.waypoint_mode_stamp = 0
        self.stream_profile = None
        self.speed_ramp = MotorSpeedRamp()
        self.arm102_stop_at = math.inf
        self.recent_feedback = deque(maxlen=5)

        self.joint_states = self.create_publisher(JointState, "/rebotarm/joint_states", 5)
        self.raw_joint_states = self.create_publisher(JointState, "/rebotarm/joint_states_raw", 5)
        self.status = self.create_publisher(String, STATUS, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.motion_notice = self.create_publisher(String, "/rebotarm/drive_notice", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.set_mode(self.mode)
        self.create_service(ListCanInterfaces, "/rebotarm/can/list", self.on_can_list)
        self.create_service(SelectCanInterface, "/rebotarm/can/select", self.on_can_select)
        self.create_service(Trigger, "/rebotarm/enable", self.on_enable)
        self.create_service(Trigger, "/rebotarm/adopt_hold", self.on_adopt_hold)
        self.create_service(Trigger, "/rebotarm/hold", self.on_hold)
        self.create_service(Trigger, "/rebotarm/disable", self.on_disable)
        self.create_service(SetBool, "/rebotarm/use_tag_tracking", self.on_tag_mode)
        self.create_service(Trigger, "/rebotarm/use_tag_approach", self.on_tag_approach)
        self.create_service(Trigger, "/rebotarm/rebase_tag_approach", self.on_rebase_tag_approach)
        self.create_service(Trigger, "/rebotarm/use_arm102", self.on_arm102)
        self.create_service(SetZero, "/rebotarm/set_zero", self.on_set_zero)
        self.create_service(Trigger, "/rebotarm/undo_zero", self.on_undo_zero)
        for topic, mode in ((TAG_WAYPOINT, "tag"), (f"{TAG_WAYPOINT}/approach", "tag_approach"),
                            (ARM102_WAYPOINT, "arm102")):
            self.subscribe_to_waypoints(topic, mode)
        self.action = ActionServer(
            self, FollowJointTrajectory, "/rebotarm/follow_joint_trajectory", self.execute,
            goal_callback=self.on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
        )
        self.gripper = GripperDrive(self)
        self.create_timer(TICK_S, self.update)

    def can_select(self):
        return (self.mode in {"read_only", "disabled"} and not self.powered and not self.granted
                and self.active is None and not self.goal_reserved
                and not self.stream_profile
                and (self.states is None or all(state.status_code == 0 for state in self.states)))

    def on_can_list(self, request, response):
        response.interfaces = [CanInterface(**asdict(device)) for device in self.can_bus.devices()]
        response.selected_id = f"{self.transport}:{self.port}"
        response.can_select = self.can_select()
        response.message = "" if response.can_select else "请先失能机械臂并结束当前任务"
        return response

    def on_can_select(self, request, response):
        response.selected_id = f"{self.transport}:{self.port}"
        try:
            if not self.can_select():
                raise ValueError("请先失能机械臂并结束当前任务")
            device = self.can_bus.require(request.id)
            if device.id != response.selected_id:
                # Executed on the same ROS executor as feedback and motor writes.
                # No motor command or automatic torque enable during switching.
                if self.arm is not None:
                    self.arm.close()
                    self.arm = None
                self.can_bus.save(device)
                self.transport, self.port = device.transport, device.endpoint
                self.sample = self.raw_sample = self.states = None
                self.sample_at = self.retry_at = -math.inf
                self.recent_feedback.clear()
                self.origin = self.last_goal = None
            else:
                self.can_bus.save(device)
            response.success = True
            response.selected_id = device.id
            response.message = "CAN 接口已选择，等待关节反馈"
        except (OSError, RuntimeError, ValueError) as error:
            response.message = str(error)
        return response

    def set_mode(self, mode):
        self.stream_profile = None
        self.speed_ramp = MotorSpeedRamp()
        if mode != "hold" or self.mode != "hold":
            self.motion_notice.publish(String(data=""))
        self.mode = mode
        self.arm102_stop_at = math.inf
        self.status.publish(String(data=mode))

    def subscribe_to_waypoints(self, topic, mode):
        self.create_subscription(JointTrajectory, topic, lambda message: self.on_waypoint(message, mode), 1)

    def fresh(self):
        return self.sample is not None and time.monotonic() - self.sample_at <= FEEDBACK_LIMIT_S

    def healthy(self):
        return self.fresh() and self.healthy_motor_status()

    def healthy_motor_status(self):
        return all(
            state.status_code in (0, 1) and max(state.t_mos, state.t_rotor) < 75
            for state in self.states
        )

    def within_limits(self, positions):
        return all(lo <= pos <= hi for pos, (lo, hi) in zip(positions, self.limits, strict=True))

    def planning_positions(self):
        positions = []
        for measured, (lo, hi) in zip(self.sample[:6], self.limits, strict=True):
            edge = min(hi, max(lo, measured))
            positions.append(edge if abs(edge - measured) <= FEEDBACK_BOUND_TOLERANCE_RAD else measured)
        return tuple(positions)

    def motor_positions(self, positions):
        return tuple(angle + offset for angle, offset in zip(positions, self.zero.current, strict=True))

    def fault(self, reason):
        if hasattr(self, "gripper"): self.gripper.stop(reason)
        self.get_logger().error(reason)
        self.granted = False
        self.set_mode("fault")
        self.motion_notice.publish(String(data=reason))
        self.finish(FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED, reason)

    def on_enable(self, request, response):
        if not self.motion:
            response.message = "Read-only driver. Start it with --motion to enable joints."
            return response
        if self.mode == "unmanaged":
            response.message = "电机仍使能但驱动未接管，请支撑机械臂后先失能"
            return response
        if self.granted or self.mode == "fault" or self.powered:
            response.message = "Already powered or faulted. Use hold or explicitly disable first."
            return response
        if not self.fresh():
            response.message = "关节反馈不完整或已超时，请检查 CAN 连接与电机供电"
            return response
        if not self.healthy_motor_status():
            response.message = "电机状态或温度异常：" + "; ".join(
                f"电机 {i + 1} 状态={state.status_code}，MOS={state.t_mos:g}°C，转子={state.t_rotor:g}°C"
                for i, state in enumerate(self.states)
                if state.status_code not in (0, 1) or max(state.t_mos, state.t_rotor) >= 75)
            return response
        positions = self.planning_positions()
        if not self.within_limits(positions):
            response.message = "无法使能，关节超出限位：" + "; ".join(
                f"关节 {i + 1} 当前 {math.degrees(pos):+.3f}°，允许 {math.degrees(lo):g}°～{math.degrees(hi):g}°"
                for i, (pos, (lo, hi)) in enumerate(zip(positions, self.limits, strict=True))
                if not lo <= pos <= hi)
            return response
        if any(self.states[i].status_code != 0 for i in self.indices):
            response.message = "Selected motors must report disabled before arming."
            return response
        self.powered = True
        self.origin = self.planning_positions()
        try:
            self.arm.arm(self.indices, self.motor_positions(self.origin), self.speed)
        except RuntimeError as exc:
            self.fault(f"Motor enable failed: {exc}")
            response.message = str(exc)
            return response
        self.arm_at = time.monotonic()
        self.granted = True
        self.last_goal = self.origin
        self.set_mode("rviz")
        response.success, response.message = True, "Position hold enabled at current measured joints."
        return response

    def on_adopt_hold(self, request, response):
        if not self.motion or self.test_wrist or self.powered or self.granted or self.mode not in {"disabled", "unmanaged"}:
            response.message = "Requires an unarmed --motion driver."
            return response
        if not self.healthy() or not self.within_limits(self.planning_positions()):
            response.message = "Fresh in-limit feedback from all seven motors is required."
            return response
        if len(self.recent_feedback) != self.recent_feedback.maxlen or any(
            code != 1 or abs(velocity) > 0.025 or abs(position - self.raw_sample[i]) > 0.002
            for sample in self.recent_feedback for i, (code, velocity, position) in enumerate(sample)
        ):
            response.message = "All six motors must already be enabled and stationary."
            return response
        self.origin = self.last_goal = self.planning_positions()
        self.arm_at = time.monotonic()
        self.powered = self.granted = True
        self.set_mode("hold")
        response.success, response.message = True, "Existing position hold adopted without changing motor torque."
        return response

    def hold(self):
        self.stream_profile = None
        self.speed_ramp = MotorSpeedRamp()
        if self.granted and self.healthy():
            positions = self.planning_positions()
            if self.within_limits(positions):
                self.arm.send(self.indices, self.motor_positions(positions), self.speed)
                self.last_goal = positions

    def on_hold(self, request, response):
        if hasattr(self, "gripper"): self.gripper.stop()
        if self.granted:
            try:
                self.hold()
            except RuntimeError as exc:
                self.fault(f"Unable to hold: {exc}")
                response.message = str(exc)
                return response
            self.finish(FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED, "Hold requested")
            self.set_mode("hold")
        response.success, response.message = True, self.mode
        return response

    def on_disable(self, request, response):
        if self.arm is None:
            response.message = "CAN 未连接，无法确认电机失能"
            return response
        if hasattr(self, "gripper"):
            try: self.gripper.disable(force=not self.test_wrist)
            except RuntimeError as exc:
                self.fault(str(exc))
                response.message = str(exc)
                return response
        # An explicit off request also covers motors left powered by a previous
        # driver. Local ownership flags are not evidence of physical power-off.
        try:
            self.arm.disable(self.indices)
        except RuntimeError as exc:
            self.fault(str(exc))
            response.message = str(exc)
            return response
        self.powered = self.granted = False
        self.finish(FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED, "Drive disabled")
        # Stay visibly powered until a subsequent CAN sample confirms zero
        # status on every motor. Go waits for that mode/feedback confirmation.
        self.set_mode("unmanaged")
        response.success, response.message = True, "已发送失能命令，等待电机反馈确认"
        return response

    def observe_unowned_power(self):
        if self.powered or self.granted or self.mode not in {"disabled", "read_only", "unmanaged"}:
            return
        codes = [state.status_code for state in self.states]
        if any(code not in (0, 1) for code in codes):
            self.fault("电机状态异常，无法确认失能")
            return
        mode = "unmanaged" if any(code == 1 for code in codes) else "disabled" if self.motion else "read_only"
        if self.mode != mode:
            self.set_mode(mode)
            if mode == "unmanaged":
                self.motion_notice.publish(String(data="电机仍使能但驱动未接管，请支撑机械臂后先失能"))

    def on_tag_mode(self, request, response):
        return self.select_input_mode("tag" if request.data else "rviz", response)

    def on_tag_approach(self, request, response):
        return self.select_input_mode("tag_approach", response)

    def on_rebase_tag_approach(self, _request, response):
        if (self.mode != "tag_approach" or not self.granted or self.test_wrist or self.goal_reserved
                or not self.healthy() or not self.stationary(self.raw_sample)):
            response.message = "Rebase requires stationary feedback in Tag approach mode."
            return response
        origin = self.planning_positions()
        if not self.within_limits(origin) or any(abs(a - b) > TAG_TRAVEL for a, b in zip(origin, self.origin)):
            response.message = "Measured pose is outside the current approach segment."
            return response
        try:
            self.hold()
        except RuntimeError as exc:
            self.fault(f"Unable to hold before approach rebase: {exc}")
            response.message = str(exc)
            return response
        self.origin = origin
        self.waypoint_mode_stamp = self.get_clock().now().nanoseconds
        response.success, response.message = True, "Approach segment origin updated."
        return response

    def on_arm102(self, request, response):
        return self.select_input_mode("arm102", response)

    def select_input_mode(self, mode, response):
        if (not self.granted or self.test_wrist or self.goal_reserved
                or not self.healthy() or not self.within_limits(self.planning_positions())):
            response.message = "Enable the arm with fresh feedback and wait for active trajectories first."
            return response
        if mode == self.mode == "arm102":
            response.success, response.message = True, self.mode
            return response
        try:
            self.hold()
        except RuntimeError as exc:
            self.fault(f"Unable to change mode: {exc}")
            response.message = str(exc)
            return response
        self.origin = self.planning_positions()
        self.waypoint_mode_stamp = self.get_clock().now().nanoseconds
        self.set_mode(mode)
        response.success, response.message = True, self.mode
        return response

    def stationary(self, reference):
        return len(self.recent_feedback) == self.recent_feedback.maxlen and all(
            abs(velocity) <= 0.025 and abs(position - reference[i]) <= 0.002
            for sample in self.recent_feedback for i, (_, velocity, position) in enumerate(sample)
        )

    def zero_guard(self):
        if (not self.motion or self.test_wrist or self.mode != "disabled"
                or self.granted or self.powered or self.goal_reserved):
            return "Zero calibration requires the physical driver in disabled mode."
        if not self.healthy() or not self.stationary(self.raw_sample):
            return "Wait for fresh, stationary feedback before calibrating."
        if any(code != 0 for entry in self.recent_feedback for code, _, _ in entry):
            return "All six motors must report torque disabled."
        return ""

    def refresh_zero_feedback(self):
        self.sample = self.raw_sample = self.origin = self.last_goal = None
        self.recent_feedback.clear()

    def on_set_zero(self, request, response):
        name = request.joint_name
        if name != "all" and name not in ARM:
            response.message = "Specify joint1 through joint6, or all explicitly."
            return response
        response.message = self.zero_guard()
        if response.message:
            return response
        indices = tuple(range(len(ARM))) if name == "all" else (ARM.index(name),)
        try:
            self.zero.calibrate(self.raw_sample[:6], indices)
        except (OSError, ValueError) as exc:
            response.message = str(exc)
            return response
        values = ", ".join(f"{ARM[i]} {math.degrees(self.zero.current[i]):+.4f} deg" for i in indices)
        self.refresh_zero_feedback()
        response.success = True
        response.message = f"Saved software zero offsets: {values}. Replan before executing."
        self.get_logger().info(response.message)
        return response

    def on_undo_zero(self, request, response):
        response.message = self.zero_guard()
        if response.message:
            return response
        try:
            self.zero.undo()
        except (OSError, ValueError) as exc:
            response.message = str(exc)
            return response
        self.refresh_zero_feedback()
        response.success = True
        response.message = "Restored the previous software zero offsets. Replan before executing."
        self.get_logger().info(response.message)
        return response

    def validate_trajectory(self, trajectory):
        if len(trajectory.joint_names) != len(ARM) or set(trajectory.joint_names) != set(ARM):
            raise ValueError("Specify joint1–joint6 exactly once")
        if not trajectory.points or len(trajectory.points) > 2000:
            raise ValueError("Trajectory must have 1–2000 points")
        if trajectory.header.stamp.sec or trajectory.header.stamp.nanosec:
            raise ValueError("Send trajectories with an immediate start (zero header stamp)")
        order = [trajectory.joint_names.index(name) for name in ARM]
        previous, previous_time = self.planning_positions(), 0.0
        points = []
        for point in trajectory.points:
            if len(point.positions) != len(ARM):
                raise ValueError("Every waypoint requires all six joint positions")
            at = point_time(point)
            target = tuple(point.positions[i] for i in order)
            if (at < previous_time or (points and at == previous_time) or at > 90
                    or not all(math.isfinite(value) for value in target) or not self.within_limits(target)):
                raise ValueError("Invalid waypoint time or positions outside joint limits")
            delta = max(abs(a - b) for a, b in zip(target, previous))
            if delta > (at - previous_time) * self.speed + (0.008 if not points else 1e-6):
                raise ValueError("Waypoint exceeds the hardware speed or start-position bound")
            if self.test_wrist:
                if any(abs(target[i] - self.origin[i]) > 0.001 for i in range(5)):
                    raise ValueError("Wrist test permits movement on joint6 only")
                if abs(target[5] - self.origin[5]) > math.radians(1.0):
                    raise ValueError("Wrist test travel is limited to ±1°")
            points.append((at, target))
            previous, previous_time = target, at
        return points

    def on_goal(self, goal):
        if hasattr(self, "gripper") and self.gripper.reserved:
            return GoalResponse.REJECT
        if self.mode != "rviz" or not self.granted or self.goal_reserved or not self.healthy():
            return GoalResponse.REJECT
        try:
            self.validate_trajectory(goal.trajectory)
        except ValueError as exc:
            self.get_logger().warning(f"Trajectory rejected: {exc}")
            return GoalResponse.REJECT
        self.goal_reserved = True
        return GoalResponse.ACCEPT

    async def execute(self, handle):
        try:
            if self.mode != "rviz" or not self.granted or not self.healthy():
                raise ValueError("Drive is no longer ready")
            points = self.validate_trajectory(handle.request.trajectory)
        except ValueError as exc:
            handle.abort()
            self.goal_reserved = False
            return FollowJointTrajectory.Result(error_code=FollowJointTrajectory.Result.INVALID_GOAL, error_string=str(exc))
        done = Future()
        now = time.monotonic()
        self.speed_ramp = MotorSpeedRamp()
        self.active = TrajectoryRun(handle, done, [(0.0, self.planning_positions()), *points], now, now)
        return await done

    def finish(self, code, reason="", canceled=False):
        if self.active is None:
            return
        handle, done = self.active.handle, self.active.done
        self.active = None
        self.goal_reserved = False
        if canceled:
            handle.canceled()
        elif code == FollowJointTrajectory.Result.SUCCESSFUL:
            handle.succeed()
        else:
            handle.abort()
        done.set_result(FollowJointTrajectory.Result(error_code=code, error_string=reason))

    def drive_action(self, now):
        run = self.active
        handle, points = run.handle, run.points
        if handle.is_cancel_requested:
            self.hold()
            self.finish(FollowJointTrajectory.Result.SUCCESSFUL, "Canceled and holding", canceled=True)
            return
        dt = max(.001, min(TICK_S, now-run.tick_at))
        target = run.next_target(now, self.sample, self.indices)
        if target is None:
            if now - run.advanced_at >= TRAJECTORY_STALL_S:
                self.stop_trajectory("轨迹持续滞后", self.last_goal)
                return
            target = self.last_goal
        velocities = [(a-b)/dt for a,b in zip(target,self.last_goal)]
        requested = [abs(v)+3.*abs(a-b) for v,a,b in zip(velocities,target,self.sample)]
        speeds = self.speed_ramp.caps(now,target,self.sample,requested,[self.speed]*len(ARM))
        self.arm.send_synchronized(self.indices, self.motor_positions(target), speeds)
        self.last_goal = target
        feedback = FollowJointTrajectory.Feedback(joint_names=list(ARM))
        feedback.header.stamp = self.get_clock().now().to_msg()
        feedback.desired = JointTrajectoryPoint(positions=target, velocities=velocities)
        feedback.actual = JointTrajectoryPoint(positions=self.sample[:6])
        feedback.error = JointTrajectoryPoint(positions=[a - b for a, b in zip(target, self.sample)])
        handle.publish_feedback(feedback)
        if run.elapsed >= points[-1][0]:
            max_error = max(abs(target[i] - self.sample[i]) for i in self.indices)
            if max_error <= (0.003 if self.test_wrist else 0.009):
                self.finish(FollowJointTrajectory.Result.SUCCESSFUL)
            elif now - run.advanced_at > 0.6:
                self.stop_trajectory("终点跟随误差", target, FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED)

    def error_detail(self, target):
        i = max(self.indices, key=lambda j: abs(target[j] - self.sample[j]))
        return (f"{ARM[i]} 目标 {math.degrees(target[i]):+.2f}°，实测 {math.degrees(self.sample[i]):+.2f}°，"
                f"偏差 {math.degrees(target[i] - self.sample[i]):+.2f}°")

    def stop_trajectory(self, label, target, code=FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED):
        reason = f"{label}，{self.error_detail(target)}"
        self.hold()
        self.finish(code, reason)
        self.set_mode("hold")
        self.get_logger().warning(reason)
        self.motion_notice.publish(String(data=reason))

    def on_waypoint(self, message, mode):
        if self.mode != mode or not self.granted or not self.healthy() or self.test_wrist:
            return
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        age = self.get_clock().now().nanoseconds - stamp
        if not 0 <= age <= 150_000_000 or stamp <= max(self.waypoint_stamp, self.waypoint_mode_stamp):
            return
        if tuple(message.joint_names) != ARM or len(message.points) != 1:
            return
        point = message.points[0]
        target, horizon = point.positions, point_time(point)
        if len(target) != 6 or not 0.04 <= horizon <= 0.20 or not self.within_limits(target):
            return
        if any(abs(a - b) > TAG_TRAVEL for a, b in zip(target, self.origin)):
            return
        peak_step = max(abs(a - b) for a, b in zip(target, self.sample))
        speed_limit = TAG_SPEED if mode == "arm102" else math.radians(MAX_TAG_SPEED_DEG_S)
        if peak_step > speed_limit * horizon + 0.001:
            return
        try:
            now = time.monotonic()
            limits = [max(math.radians(.1), min(speed_limit, abs(t-p)/horizon)) for t,p in zip(target,self.sample)]
            self.stream_profile = target, limits, now+horizon
            self.send_stream_target(now)
            self.waypoint_stamp = stamp
            if mode == "arm102":
                self.arm102_stop_at = now + ARM102_WAYPOINT_TIMEOUT_S
        except RuntimeError as exc:
            self.fault(f"Hardware write failed: {exc}")

    def send_stream_target(self, now):
        target, limits, until = self.stream_profile
        if now > until:
            self.stream_profile = None
            return
        speeds = self.speed_ramp.caps(now, target, self.sample, limits, limits, synchronize=True)
        self.arm.send_synchronized(self.indices, self.motor_positions(target), speeds)
        self.last_goal = target

    def update(self):
        now = time.monotonic()
        if self.arm is None and now < self.retry_at:
            return
        try:
            if self.arm is None:
                self.arm = DamiaoArm(self.port, self.transport)
            self.raw_sample, self.states = self.arm.sample()
            arm = tuple(
                raw - offset for raw, offset in zip(self.raw_sample[:6], self.zero.current, strict=True)
            )
            self.sample = (*arm, self.raw_sample[6])
            self.sample_at = time.monotonic()
        except (OSError, RuntimeError) as exc:
            self.sample = self.raw_sample = None
            self.recent_feedback.clear()
            if self.granted:
                self.fault(f"Feedback lost: {exc}")
            else:
                self.get_logger().warning(f"Waiting for feedback: {exc}", throttle_duration_sec=2.0)
            if self.arm is not None and not self.powered:
                self.arm.close()
                self.arm = None
            self.retry_at = now + 1.0
            return
        planning_pose = self.planning_positions()
        self.observe_unowned_power()
        if self.granted:
            self.check_feedback(self.sample_at, planning_pose)
        finger = min(1.0, max(0.0, self.sample[6] / GRIPPER_OPEN_RAD)) * FINGER_RANGE_M
        message = JointState(
            name=[*ARM, "finger_left"],
            position=[*self.raw_sample[:6], finger],
            velocity=[*(state.vel for state in self.states[:6]),
                      self.states[6].vel * FINGER_RANGE_M / GRIPPER_OPEN_RAD],
        )
        message.header.stamp = self.get_clock().now().to_msg()
        self.raw_joint_states.publish(message)
        message.position = [*planning_pose, finger]
        self.joint_states.publish(message)
        self.recent_feedback.append(tuple(
            (state.status_code, state.vel, position)
            for state, position in zip(self.states[:6], self.raw_sample[:6])
        ))

    def check_feedback(self, now, planning_pose):
        if not self.fresh():
            self.fault("Motor feedback expired before processing; no new target sent")
            return
        if not self.within_limits(planning_pose):
            self.fault("Measured joint outside limits beyond feedback tolerance")
            return
        if (not self.healthy_motor_status() or (now - self.arm_at > 0.5
                and any(self.states[i].status_code != 1 for i in self.indices))):
            detail = ", ".join(
                f"{i + 1}: status={state.status_code}, MOS={state.t_mos:g}, rotor={state.t_rotor:g}"
                for i, state in enumerate(self.states)
            )
            self.fault(f"Motor status or temperature outside allowed range ({detail})")
            return
        if any(abs(self.last_goal[i] - self.sample[i]) > FOLLOWING_ERROR_RAD for i in self.indices):
            reason = f"关节跟随误差超过 {math.degrees(FOLLOWING_ERROR_RAD):.2f}°，{self.error_detail(self.last_goal)}"
            try:
                self.hold()
            except RuntimeError as exc:
                reason += f"，保持指令失败：{exc}"
            self.fault(reason)
            return
        if now >= self.arm102_stop_at:
            self.arm102_stop_at = math.inf
            try:
                self.hold()
            except RuntimeError as exc:
                self.fault(f"Unable to hold after Arm 102 input stopped: {exc}")
                return
        try:
            if self.active is not None:
                self.drive_action(now)
            elif self.stream_profile is not None:
                self.send_stream_target(now)
            if hasattr(self, "gripper"): self.gripper.update(now)
        except RuntimeError as exc:
            self.fault(f"Hardware write failed: {exc}")

    def close(self):
        if self.arm is not None:
            if hasattr(self, "gripper"): self.gripper.disable()
            if self.test_wrist and self.powered:
                self.arm.disable(self.indices)
            elif self.granted:
                self.hold()
            self.arm.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="Override the saved CAN selection with a DM serial port")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--motion", action="store_true")
    mode.add_argument("--test-wrist", action="store_true")
    args, ros_args = parser.parse_known_args()
    with open("/tmp/rebotarm-b601-hardware.lock", "a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        rclpy.init(args=ros_args)
        node = None
        try:
            node = RealArm(args.port, args.motion, args.test_wrist)
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            if node is not None:
                try:
                    node.close()
                finally:
                    node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
