"""Publish continuous AprilTag detection and annotated images from the gripper camera."""

from queue import Empty
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Point32
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Header

from rebotarm_apriltag_msgs.msg import AprilTagDetection, AprilTagFrame
from robotending_core.vision.target_tag import TargetTag, load_target
from robotending_core.vision.vision_camera import CameraStream


CAMERA_DEVICE = "/dev/v4l/by-id/usb-UGREEN_Camera_UGREEN_Camera_SN0001-video-index0"
TOPIC = "/rebotarm/apriltag"
MAX_FRAME_AGE_S = 0.5


class AprilTagNode(Node):
    def __init__(self):
        super().__init__("rebotarm_apriltag")
        self.device = self.declare_parameter("device", CAMERA_DEVICE).value
        self.default_target = TargetTag(self.declare_parameter("family", "25h9").value,
                                        self.declare_parameter("target_id", 0).value)
        self.target = self.default_target
        self.frame_id = self.declare_parameter("frame_id", "gripper_camera_optical_frame").value
        self.detections = self.create_publisher(AprilTagFrame, f"{TOPIC}/detections", qos_profile_sensor_data)
        self.preview = self.create_publisher(Image, f"{TOPIC}/image", qos_profile_sensor_data)
        self.stream = None
        self.retry_at = 0.0
        self.frame_at = self.invalid_at = -float("inf")
        self.refresh_target()
        self.create_timer(0.25, self.refresh_target)
        self.create_timer(0.01, self.poll_camera)

    @property
    def render_id(self):
        return None if self.target.target_id == -1 else self.target.target_id

    def refresh_target(self):
        try:
            target = load_target(self.default_target)
        except (OSError, ValueError) as exc:
            self.get_logger().warning(f"Cannot read target Tag: {exc}", throttle_duration_sec=10.0)
            return
        if target != self.target:
            self.target = target
            self.frame_at = -float("inf")
            if self.stream is not None:
                self.stream.set_target(target.family, self.render_id)

    def poll_camera(self):
        now = time.monotonic()
        if self.stream is None and now >= self.retry_at:
            self.stream = CameraStream(self.device, self.render_id, self.target.family, refine_corners=True)
            self.stream.start()
        if self.stream is not None:
            self.read_stream(now)
        if now - self.frame_at > MAX_FRAME_AGE_S and now - self.invalid_at >= 1.0:
            self.invalid_at = now
            header = Header(stamp=self.get_clock().now().to_msg(), frame_id=self.frame_id)
            self.detections.publish(AprilTagFrame(header=header, family=self.target.family))

    def read_stream(self, now):
        while True:
            try:
                status = self.stream.statuses.get_nowait()
            except Empty:
                break
            if status["state"] == "error":
                self.get_logger().warning(status["message"])
            elif status["state"] == "running":
                self.get_logger().info(f"{self.device} is streaming AprilTag {self.target.family}")
        if not self.stream.running:
            self.stream = None
            self.retry_at = now + 2.0
            return
        try:
            frame = self.stream.frames.get_nowait()
        except Empty:
            return
        age = max(0.0, time.monotonic() - frame["timestamp"])
        if (age <= MAX_FRAME_AGE_S and frame["family"] == self.target.family
                and frame["target_id"] == self.render_id):
            self.frame_at = frame["timestamp"]
            self.publish_frame(frame, age)

    def publish_frame(self, frame, age):
        stamp = self.get_clock().now() - Duration(seconds=age)
        header = Header(stamp=stamp.to_msg(), frame_id=self.frame_id)
        detections = [
            AprilTagDetection(
                id=tag["id"],
                center=Point32(x=tag["center"][0], y=tag["center"][1]),
                corners=[Point32(x=x, y=y) for x, y in tag["corners"]],
                size_px=tag["size_px"],
            )
            for tag in frame["tags"]
        ]
        self.detections.publish(AprilTagFrame(
            header=header, family=frame["family"], frame_valid=True,
            image_width=frame["width"], image_height=frame["height"], detections=detections,
        ))
        if self.preview.get_subscription_count():
            pixels = cv2.imdecode(np.frombuffer(frame["jpeg"], dtype=np.uint8), cv2.IMREAD_COLOR)
            if pixels is not None:
                self.preview.publish(Image(
                    header=header, encoding="bgr8", height=frame["height"], width=frame["width"],
                    step=frame["width"] * 3, data=pixels.tobytes(),
                ))

    def close(self):
        if self.stream is not None:
            self.stream.stop()


def main():
    rclpy.init()
    node = None
    try:
        node = AprilTagNode()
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
