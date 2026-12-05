"""Use the Arm 102 leader as an exclusive input to the physical B601-DM."""

from dataclasses import dataclass
import math
import time

import rclpy
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetStateValidity
from rclpy.context import Context
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from robotending.teleop.leader_bridge import ARM_SIGNS, LEADER_NAMES, LEADER_TOPIC, ordered_positions
from robotending.arm.contract import ARM, ARM102_WAYPOINT, FEEDBACK_LIMIT_S, TAG_SPEED, TAG_TRAVEL, joint_limits


STATUS = "/rebotarm/arm102/status"
INPUT_LIMIT_S = 0.25
HORIZON_S = 0.14
DEADBAND = math.radians(0.35)
START_TOLERANCE = 0.0015


@dataclass(frozen=True)
class Step:
    start: tuple
    goal: tuple


def clamp(value, lower, upper):
    return max(lower, min(value, upper))


class RealFollower(Node):
    def __init__(self):
        super().__init__("arm102_real_follower")
        self.limits = joint_limits()
        self.active = False
        self.entered_at = self.input_at = self.feedback_at = -math.inf
        self.input_stamp = -1
        self.angles = self.joints = self.feedback = None
        self.previous = self.offsets = self.reference = self.origin = None
        self.leader_moved = False
        self.pending = None
        self.next_step_at = 0.0
        self.phase = None
        self.status_at = 0.0
        self.waypoints = self.create_publisher(JointTrajectory, ARM102_WAYPOINT, 1)
        self.status = self.create_publisher(String, STATUS, 1)
        self.validity = self.create_client(GetStateValidity, "/check_state_validity")
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/rebotarm/control_mode", self.on_mode, retained)
        self.create_subscription(JointState, "/rebotarm/joint_states", self.on_feedback, qos_profile_sensor_data)
        self.start_input()
        self.create_timer(0.04, self.update)

    def start_input(self):
        # The existing leader reader owns the USB port in domain 42.
        self.input_context = Context()
        self.input_context.init(args=[], domain_id=42)
        self.input_node = Node("arm102_real_input_relay", context=self.input_context)
        self.input_executor = SingleThreadedExecutor(context=self.input_context)
        self.input_executor.add_node(self.input_node)
        self.input_node.create_subscription(JointState, LEADER_TOPIC, self.on_input, qos_profile_sensor_data)
        self.create_timer(0.01, self.poll_input)

    def poll_input(self):
        self.input_executor.spin_once(timeout_sec=0.0)

    def close(self):
        self.input_executor.shutdown(timeout_sec=0.1)
        self.input_node.destroy_node()
        self.input_context.try_shutdown()

    def stamp_age(self, message):
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        return stamp, age

    def on_mode(self, message):
        active = message.data == "arm102"
        if self.active != active:
            self.active = active
            self.entered_at = time.monotonic()
            self.origin = None
            self.reset_reference()

    def on_feedback(self, message):
        _, age = self.stamp_age(message)
        positions = ordered_positions(message, ARM)
        if positions is not None and -0.05 <= age <= FEEDBACK_LIMIT_S:
            self.joints = tuple(positions)
            self.feedback = message
            self.feedback_at = time.monotonic() - max(0.0, age)

    def on_input(self, message):
        stamp, age = self.stamp_age(message)
        angles = ordered_positions(message, LEADER_NAMES[:6])
        if angles is None or stamp <= self.input_stamp or not -0.05 <= age <= INPUT_LIMIT_S:
            return
        now = time.monotonic()
        if now - self.input_at > INPUT_LIMIT_S:
            self.reset_reference()
        self.input_at, self.input_stamp = now - max(0.0, age), stamp
        self.angles = angles
        if self.reference is not None:
            self.offsets = tuple(offset + math.remainder(angle - previous, math.tau)
                                 for offset, angle, previous in zip(self.offsets, angles, self.previous))
            self.previous = angles
            self.leader_moved |= any(abs(offset) > DEADBAND for offset in self.offsets)

    def reset_reference(self):
        self.reference = None
        self.leader_moved = False
        if self.pending is not None:
            self.validity.remove_pending_request(self.pending[0])
            self.pending = None

    def report(self, phase, now):
        if phase != self.phase or now >= self.status_at:
            self.phase, self.status_at = phase, now + 0.25
            self.status.publish(String(data=phase))

    def goal(self):
        return tuple(clamp(q + sign * offset, max(lo, origin - TAG_TRAVEL + 0.002),
                           min(hi, origin + TAG_TRAVEL - 0.002))
                     for q, sign, offset, (lo, hi), origin in
                     zip(self.reference, ARM_SIGNS, self.offsets, self.limits, self.origin))

    def update(self):
        now = time.monotonic()
        input_ready = now - self.input_at <= INPUT_LIMIT_S
        if not self.active:
            self.report("ready" if input_ready else "waiting_input", now)
            return
        if not input_ready or now - self.feedback_at > FEEDBACK_LIMIT_S:
            self.reset_reference()
            self.report("waiting_input" if not input_ready else "waiting_feedback", now)
            return
        if self.pending is not None:
            if now >= self.pending[1]:
                self.validity.remove_pending_request(self.pending[0])
                self.pending = None
                self.report("waiting_collision_check", now)
            return
        if not self.validity.service_is_ready():
            self.report("waiting_collision_check", now)
            return
        if self.reference is None:
            if min(self.input_at, self.feedback_at) <= self.entered_at:
                return
            self.reference = self.joints
            if self.origin is None:
                self.origin = self.joints
            self.previous, self.offsets = self.angles, (0.0,) * len(ARM)
            self.report("referenced", now)
            return
        if not self.leader_moved:
            self.report("referenced", now)
            return
        if now < self.next_step_at:
            return
        desired = self.goal()
        cap = TAG_SPEED * HORIZON_S * 0.82
        goal = tuple(clamp(current + clamp(target - current, -cap, cap), lo, hi)
                     for current, target, (lo, hi) in zip(self.joints, desired, self.limits))
        if max(abs(q - current) for q, current in zip(goal, self.joints)) <= DEADBAND:
            limited = any(abs(reference + sign * offset - target) > DEADBAND for reference, sign, offset, target
                          in zip(self.reference, ARM_SIGNS, self.offsets, desired))
            self.report("travel_limited" if limited else "referenced", now)
            return
        step = Step(self.joints, goal)
        midpoint = tuple((a + b) / 2 for a, b in zip(step.start, step.goal))
        self.check_step(step, (step.start, midpoint, step.goal))

    def check_step(self, step, positions):
        state = dict(zip(self.feedback.name, self.feedback.position))
        state.update(zip(ARM, positions[0]))
        joints = JointState(name=list(state), position=list(state.values()))
        request = GetStateValidity.Request(robot_state=RobotState(joint_state=joints, is_diff=True), group_name="arm")
        future = self.validity.call_async(request)
        self.pending = future, time.monotonic() + 0.13
        future.add_done_callback(lambda result: self.on_check(result, step, positions[1:]))

    def on_check(self, future, step, remaining):
        if self.pending is None or future is not self.pending[0]:
            return
        self.pending = None
        now = time.monotonic()
        if (not self.active or self.reference is None or now - self.input_at > INPUT_LIMIT_S
                or now - self.feedback_at > FEEDBACK_LIMIT_S
                or max(abs(a - b) for a, b in zip(step.start, self.joints)) > START_TOLERANCE):
            return
        if future.exception() is not None:
            self.report("waiting_collision_check", now)
            return
        if not future.result().valid:
            self.report("collision", now)
            return
        if remaining:
            self.check_step(step, remaining)
            return
        if any((goal - start) * (desired - goal) < -DEADBAND ** 2 for start, goal, desired
               in zip(step.start, step.goal, self.goal())):
            return
        point = JointTrajectoryPoint(positions=list(step.goal), time_from_start=Duration(seconds=HORIZON_S).to_msg())
        trajectory = JointTrajectory(joint_names=list(ARM), points=[point])
        trajectory.header.stamp = self.get_clock().now().to_msg()
        self.waypoints.publish(trajectory)
        self.next_step_at = now + HORIZON_S
        self.report("following", now)


def main():
    rclpy.init()
    node = RealFollower()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
