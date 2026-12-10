"""Publish continuous AprilTag detection and annotated images from the gripper camera."""

from queue import Empty
from dataclasses import asdict
import time

import rclpy
from geometry_msgs.msg import Point32
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from sensor_msgs.msg import Image, CompressedImage
from std_msgs.msg import Header, String
from rebotarm_msgs.msg import CameraDevice, CameraResolution, CameraConfiguration
from rebotarm_msgs.srv import ListCameras, SelectCamera, ListCameraResolutions, SetCameraResolution

from rebotarm_apriltag_msgs.msg import AprilTagDetection, AprilTagFrame
from robotending_core.vision.target_tag import TargetTag, load_target
from robotending_core.vision.vision_camera import CameraStream
from robotending_core.vision.annotation import annotate, jpeg_preview
from .cameras import Cameras, DEFAULT_CAMERA, camera_frame_id


CAMERA_DEVICE = DEFAULT_CAMERA
TOPIC = "/rebotarm/apriltag"
MAX_FRAME_AGE_S = 0.5


class AprilTagNode(Node):
    def __init__(self):
        super().__init__("rebotarm_apriltag")
        self.cameras = Cameras()
        self.device = self.declare_parameter("device", self.cameras.load()).value
        self.default_target = TargetTag(self.declare_parameter("family", "25h9").value,
                                        self.declare_parameter("target_id", 0).value)
        self.target = self.default_target
        self.frame_id = self.declare_parameter("frame_id", "gripper_camera_optical_frame").value
        self.detections = self.create_publisher(AprilTagFrame, f"{TOPIC}/detections", qos_profile_sensor_data)
        self.preview = self.create_publisher(Image, f"{TOPIC}/image", qos_profile_sensor_data)
        self.compressed = self.create_publisher(CompressedImage, "/rebotarm/apriltag/image/compressed", qos_profile_sensor_data)
        self.raw = self.create_publisher(Image, "/rebotarm/camera/image_raw", qos_profile_sensor_data)
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.selection = self.create_publisher(String, "/rebotarm/camera/selected", retained)
        self.configuration = self.create_publisher(CameraConfiguration, "/rebotarm/camera/configuration", retained)
        self.profile = None
        self.configuration_message = CameraConfiguration()
        self.publish_configuration()
        self.camera_error = ""
        # Camera capture stays in vision domain 42; observe physical control in 43.
        self.control_mode = ""
        self.control_context = Context()
        self.control_context.init(args=[], domain_id=43)
        self.control_node = Node("rebotarm_camera_guard", context=self.control_context)
        self.control_executor = SingleThreadedExecutor(context=self.control_context)
        self.control_executor.add_node(self.control_node)
        self.control_node.create_subscription(String, "/rebotarm/control_mode", self.on_control_mode, retained)
        self.create_timer(.02, lambda: self.control_executor.spin_once(timeout_sec=0.0))
        self.create_service(ListCameras, "/rebotarm/camera/list", self.on_list)
        self.create_service(SelectCamera, "/rebotarm/camera/select", self.on_select)
        self.create_service(ListCameraResolutions, "/rebotarm/camera/resolutions", self.on_resolutions)
        self.create_service(SetCameraResolution, "/rebotarm/camera/resolution", self.on_resolution)
        self.stream = None
        self.retry_at = 0.0
        self.frame_at = self.invalid_at = -float("inf")
        self.refresh_target()
        self.create_timer(0.25, self.refresh_target)
        self.create_timer(0.01, self.poll_camera)

    def on_control_mode(self, message):
        self.control_mode = message.data

    def on_list(self, request, response):
        response.cameras = [CameraDevice(**asdict(item)) for item in self.cameras.devices()]
        response.selected_id = self.device
        response.can_select = self.control_mode in {"disabled", "read_only"}
        response.streaming = time.monotonic() - self.frame_at <= MAX_FRAME_AGE_S
        response.message = self.camera_error if response.can_select else "请先失能机械臂，再切换摄像头"
        response.configuration = self.configuration_message
        try:
            response.resolutions = [self.resolution_message(item) for item in self.cameras.modes(self.device)]
        except OSError as error:
            response.message = str(error)
        return response

    @staticmethod
    def resolution_message(item):
        return CameraResolution(id=item.id, width=item.width, height=item.height, inference_size=item.inference_size)

    def publish_configuration(self):
        self.selection.publish(String(data=self.device))
        self.configuration_message = CameraConfiguration(
            header=Header(stamp=self.get_clock().now().to_msg(), frame_id=self.source), camera_id=self.device,
            resolution=self.resolution_message(self.profile) if self.profile else CameraResolution())
        self.configuration.publish(self.configuration_message)

    @property
    def source(self):
        return camera_frame_id(self.device, self.profile.width, self.profile.height) if self.profile else ""

    def change(self, identifier, resolution=None):
        if self.control_mode not in {"disabled", "read_only"}:
            raise ValueError("请先失能机械臂，再切换摄像头或分辨率")
        device = self.cameras.require(identifier)
        profile = self.cameras.resolution(device.endpoint, resolution)
        if profile is None: raise ValueError("摄像头没有支持的分辨率")
        if self.stream is not None:
            self.stream.stop()
            if not self.stream.closed:
                raise ValueError("旧摄像头仍在关闭，请稍后重试")
            self.stream = None
        self.cameras.save(device, profile)
        self.device, self.profile = device.endpoint, profile
        self.frame_at = -float("inf")
        self.retry_at = 0.0
        self.camera_error = ""
        self.publish_configuration()

    def on_resolutions(self, request, response):
        response.configuration = self.configuration_message
        response.can_select = self.control_mode in {"disabled", "read_only"}
        try:
            response.resolutions = [self.resolution_message(item) for item in self.cameras.modes(self.device)]
            response.message = self.camera_error
        except OSError as error:
            response.message = str(error)
        return response

    def on_resolution(self, request, response):
        try:
            if request.camera_id != self.device: raise ValueError("摄像头已改变，请刷新后重试")
            self.change(request.camera_id, request.id)
            response.success = True
            response.message = "分辨率已选择，等待实时画面"
        except (OSError, ValueError) as error:
            response.message = str(error)
        response.configuration = self.configuration_message
        return response

    def on_select(self, request, response):
        response.selected_id = self.device
        try:
            self.change(request.id)
            response.success, response.selected_id = True, self.device
            response.message = "摄像头已选择，等待实时画面"
        except (OSError, ValueError) as error:
            response.message = str(error)
        return response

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
            try:
                profile = self.cameras.resolution(self.device)
                if profile is None: raise ValueError("摄像头没有支持的分辨率")
                if profile != self.profile:
                    self.profile = profile
                    self.publish_configuration()
                self.stream = CameraStream(self.device, self.render_id, self.target.family, refine_corners=True,
                    width=profile.width, height=profile.height, pixel_format=profile.pixel_format)
                self.stream.start()
            except (OSError, ValueError) as error:
                self.camera_error = str(error)
                self.retry_at = now + 2.0
        if self.stream is not None:
            self.read_stream(now)
        if now - self.frame_at > MAX_FRAME_AGE_S and now - self.invalid_at >= 1.0:
            self.invalid_at = now
            header = Header(stamp=self.get_clock().now().to_msg(), frame_id=self.source)
            self.detections.publish(AprilTagFrame(header=header, family=self.target.family))

    def read_stream(self, now):
        while True:
            try:
                status = self.stream.statuses.get_nowait()
            except Empty:
                break
            if status["state"] == "error":
                self.camera_error = status["message"]
                self.get_logger().warning(status["message"])
            elif status["state"] == "running":
                self.camera_error = ""
                self.get_logger().info(f"{self.device} is streaming AprilTag {self.target.family}")
        if not self.stream.running:
            if self.stream.closed:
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
        header = Header(stamp=stamp.to_msg(), frame_id=self.source)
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
        if self.raw.get_subscription_count():
            pixels = frame["raw_frame"]
            self.raw.publish(Image(header=header, encoding="bgr8", height=frame["height"],
                width=frame["width"], step=frame["width"] * 3, data=pixels.tobytes()))
        if self.preview.get_subscription_count() or self.compressed.get_subscription_count():
            pixels = annotate(frame["raw_frame"], [], frame["tags"])
            if self.preview.get_subscription_count():
                self.preview.publish(Image(header=header, encoding="bgr8", height=frame["height"], width=frame["width"],
                    step=frame["width"] * 3, data=pixels.tobytes()))
            if self.compressed.get_subscription_count():
                self.compressed.publish(CompressedImage(header=header, format="jpeg", data=jpeg_preview(pixels)))

    def close(self):
        if self.stream is not None:
            self.stream.stop()
        self.control_executor.shutdown(timeout_sec=.2)
        self.control_node.destroy_node()
        self.control_context.try_shutdown()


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
