"""Read the Arm 102 leader and optionally drive the B601-DM mock controller."""

import argparse
import math
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.msg import ControllerManagerActivity
from controller_manager_msgs.srv import ListHardwareComponents
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from robotending.simulation.controllers import CONTROLLER_MANAGER, LEADER_CONTROLLER, RVIZ_CONTROLLERS, active_mock


LEADER_NAMES = (
    "shoulder_pan", "shoulder_lift", "elbow_flex",
    "wrist_flex", "wrist_yaw", "wrist_roll", "gripper",
)
LEADER_IDS = tuple(range(len(LEADER_NAMES)))
ARM_NAMES = tuple(f"joint{i}" for i in range(1, 7))
# Arm 102 angle to B601-DM physical/model angle, matching the old Follower config.
ARM_SIGNS = (-1, -1, 1, 1, 1, -1)
LEADER_TOPIC = "/rebotarm/leader/joint_states"
SIM_COMMAND_TOPIC = f"/{LEADER_CONTROLLER}/joint_trajectory"
INTERVAL_S = 0.05
INPUT_TIMEOUT_S = 0.35
FEEDBACK_TIMEOUT_S = 0.25
MOVE_HORIZON_MS = 120
MAX_SPEED_RAD_S = math.radians(20)
DEADBAND_RAD = math.radians(0.25)


def ordered_positions(message, names):
    if len(message.name) != len(message.position) or len(set(message.name)) != len(message.name):
        return None
    values = dict(zip(message.name, message.position))
    if not all(name in values and math.isfinite(values[name]) for name in names):
        return None
    return [values[name] for name in names]


class LeaderInput(Node):
    def __init__(self, port):
        super().__init__("arm102_leader_input")
        from motorbridge_smart_servo import FashionStarServo

        self.bus_type = FashionStarServo
        self.port = port
        self.bus = None
        self.angles = {}
        self.retry_at = 0.0
        self.publisher = self.create_publisher(JointState, LEADER_TOPIC, qos_profile_sensor_data)
        self.create_timer(INTERVAL_S, self.sample)

    def close_bus(self):
        if self.bus is not None:
            bus, self.bus = self.bus, None
            try:
                bus.close()
            except RuntimeError:
                pass

    def sample(self):
        now = time.monotonic()
        if now < self.retry_at:
            return
        try:
            if self.bus is None:
                self.bus = self.bus_type(self.port, 1_000_000)
                self.angles.clear()
                self.get_logger().info(f"Reading Arm 102 on {self.port}")
            batch = self.bus.sync_monitor(list(LEADER_IDS))
            for motor_id in LEADER_IDS:
                reading = batch.get(motor_id)
                if reading is not None and reading.reliable and math.isfinite(reading.angle_deg):
                    self.angles[motor_id] = math.radians(reading.angle_deg)
                elif motor_id not in self.angles or not self.bus.ping(motor_id):
                    raise RuntimeError(f"Servo {motor_id} has no verified angle or stopped responding")
                # A responding servo can report a held angle near zero during
                # the SDK glitch filter. Keep its own last verified value.
            message = JointState(
                name=list(LEADER_NAMES), position=[self.angles[i] for i in LEADER_IDS],
            )
            message.header.stamp = self.get_clock().now().to_msg()
            self.publisher.publish(message)
        except (OSError, RuntimeError) as exc:
            self.close_bus()
            self.retry_at = time.monotonic() + 1.0
            self.get_logger().warning(f"Leader input suspended: {exc}")


class SimFollower(Node):
    def __init__(self):
        super().__init__("arm102_sim_follower")
        urdf = Path(get_package_share_directory("rebotarm_bringup")) / "description/DM/urdf/ReBot_Arm_DM.urdf"
        joints = {joint.attrib["name"]: joint for joint in ET.parse(urdf).getroot().findall("joint")}
        self.limits = [
            tuple(float(joints[name].find("limit").attrib[k]) for k in ("lower", "upper"))
            for name in ARM_NAMES
        ]
        self.reference = None
        self.feedback = None
        self.feedback_at = self.input_at = -math.inf
        self.publisher = self.create_publisher(JointTrajectory, SIM_COMMAND_TOPIC, 1)
        self.create_subscription(JointState, "/joint_states", self.on_feedback, qos_profile_sensor_data)
        self.create_subscription(JointState, LEADER_TOPIC, self.on_input, qos_profile_sensor_data)
        self.create_timer(INTERVAL_S, self.expire_reference)
        self.our_controller_active = False
        self.create_subscription(
            ControllerManagerActivity, f"{CONTROLLER_MANAGER}/activity", self.on_controller_activity,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.hardware_check = self.create_client(
            ListHardwareComponents, f"{CONTROLLER_MANAGER}/list_hardware_components",
        )
        self.mock_verified_until = -math.inf
        self.pending_check = None
        self.create_timer(0.5, self.check_mock_hardware)

    def on_controller_activity(self, message):
        active = {controller.name for controller in message.controllers if controller.state.label == "active"}
        self.our_controller_active = LEADER_CONTROLLER in active and not active.intersection(RVIZ_CONTROLLERS)
        if not self.our_controller_active:
            self.reference = None

    def check_mock_hardware(self):
        if self.pending_check is not None:
            self.hardware_check.remove_pending_request(self.pending_check)
            self.pending_check = None
        if self.hardware_check.service_is_ready():
            self.pending_check = self.hardware_check.call_async(ListHardwareComponents.Request())
            self.pending_check.add_done_callback(self.on_hardware_checked)

    def on_hardware_checked(self, future):
        if future is not self.pending_check:
            return
        self.pending_check = None
        try:
            mock = active_mock(future.result().component)
        except (AttributeError, RuntimeError):
            mock = False
        was_live = time.monotonic() < self.mock_verified_until
        self.mock_verified_until = time.monotonic() + 0.8 if mock else -math.inf
        if mock and not was_live:
            self.get_logger().info("Mock B601-DM verified.")
        if not mock:
            self.reference = None

    def on_feedback(self, message):
        feedback = ordered_positions(message, ARM_NAMES)
        if feedback is not None:
            self.feedback = feedback
            self.feedback_at = time.monotonic()

    def expire_reference(self):
        now = time.monotonic()
        if (not self.our_controller_active or now >= self.mock_verified_until
                or now - self.input_at > INPUT_TIMEOUT_S
                or now - self.feedback_at > FEEDBACK_TIMEOUT_S):
            self.reference = None

    def on_input(self, message):
        now = time.monotonic()
        self.expire_reference()
        age_ns = self.get_clock().now().nanoseconds - (
            message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        )
        angles = ordered_positions(message, LEADER_NAMES[:6])
        if angles is None or not -50_000_000 <= age_ns <= INPUT_TIMEOUT_S * 1e9:
            return
        if (not self.our_controller_active or now >= self.mock_verified_until
                or now - self.feedback_at > FEEDBACK_TIMEOUT_S):
            return
        self.input_at = now
        if self.reference is None:
            self.reference = angles, [0.0] * len(ARM_NAMES), self.feedback.copy()
            self.get_logger().info("Leader and simulation reference captured.")
            return

        previous, offsets, sim_zero = self.reference
        # Unwrap consecutive samples so crossing ±180° never reverses the target.
        offsets = [
            offset + math.remainder(angle - last, math.tau)
            for angle, last, offset in zip(angles, previous, offsets)
        ]
        self.reference = angles, offsets, sim_zero
        cap = MAX_SPEED_RAD_S * MOVE_HORIZON_MS / 1000.0
        targets = []
        for offset, reference, current, sign, (lower, upper) in zip(
            offsets, sim_zero, self.feedback, ARM_SIGNS, self.limits,
        ):
            goal = min(upper, max(lower, reference + sign * offset))
            targets.append(current + max(-cap, min(cap, goal - current)))
        if max(abs(target - current) for target, current in zip(targets, self.feedback)) <= DEADBAND_RAD:
            return
        point = JointTrajectoryPoint(positions=targets)
        point.time_from_start.nanosec = MOVE_HORIZON_MS * 1_000_000
        self.publisher.publish(JointTrajectory(joint_names=list(ARM_NAMES), points=[point]))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0")
    parser.add_argument("--mode", choices=("both", "input", "simulation"), default="both")
    args = parser.parse_args()
    rclpy.init()
    executor = SingleThreadedExecutor()
    leader = None
    try:
        if args.mode in {"both", "input"}:
            leader = LeaderInput(args.port)
            executor.add_node(leader)
        if args.mode in {"both", "simulation"}:
            executor.add_node(SimFollower())
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if leader is not None:
            leader.close_bus()
        for node in executor.get_nodes():
            node.destroy_node()
        executor.shutdown()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
