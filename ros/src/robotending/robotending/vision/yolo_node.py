"""Subscribe to the selected ROS camera, infer on one worker, publish bounded results."""

from collections import OrderedDict
from concurrent.futures import ThreadPoolExecutor
import json
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rebotarm_apriltag_msgs.msg import AprilTagFrame
from rebotarm_msgs.msg import ObjectDetection, ObjectDetectionFrame, CameraConfiguration
from sensor_msgs.msg import Image, CompressedImage
from std_msgs.msg import String
from std_srvs.srv import SetBool
from robotending_core.vision.yolo import YoloDetector
from robotending_core.vision.annotation import annotate, jpeg_preview


class YoloNode(Node):
    def __init__(self):
        super().__init__("rebotarm_yolo")
        models = Path(get_package_share_directory("robotending")) / "models"
        self.model = Path(self.declare_parameter("model", str(models / "yolo11n.onnx")).value)
        self.names = Path(self.declare_parameter("names", str(models / "coco.names.json")).value)
        self.enabled = self.declare_parameter("enabled", True).value
        self.detector = None
        self.size, self.loaded_size = 320, None
        self.fps, self.last_output = 0., 0.
        self.latest = self.job = None
        self.generation = 0
        self.source = ""
        self.selected_at = 0
        self.tags = OrderedDict()
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="yolo")
        self.outputs = self.create_publisher(ObjectDetectionFrame, "/rebotarm/yolo/detections", qos_profile_sensor_data)
        self.preview = self.create_publisher(Image, "/rebotarm/yolo/image", qos_profile_sensor_data)
        self.compressed = self.create_publisher(CompressedImage, "/rebotarm/yolo/image/compressed", qos_profile_sensor_data)
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = self.create_publisher(String, "/rebotarm/yolo/status", retained)
        self.create_subscription(CameraConfiguration, "/rebotarm/camera/configuration", self.on_selection, retained)
        self.create_subscription(Image, "/rebotarm/camera/image_raw", self.on_image, qos_profile_sensor_data)
        self.create_subscription(AprilTagFrame, "/rebotarm/apriltag/detections", self.on_tags, qos_profile_sensor_data)
        self.create_service(SetBool, "/rebotarm/yolo/enable", self.on_enable)
        self.create_timer(.02, self.poll)
        self.error = ""
        self.publish_status()

    def publish_status(self):
        self.status.publish(String(data=json.dumps({"model": self.model.name, "enabled": bool(self.enabled),
            "ready": self.detector is not None and self.loaded_size == self.size,
            "inferenceSize": self.size, "fps": round(self.fps, 1), "error": self.error}, ensure_ascii=False)))

    def on_selection(self, message):
        self.generation += 1
        self.source = message.header.frame_id
        self.selected_at = self.key(message.header)
        self.size = message.resolution.inference_size or 320
        self.fps, self.last_output = 0., 0.
        self.latest = None
        self.tags.clear()

    @staticmethod
    def key(header):
        return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec

    def current(self, header):
        return header.frame_id == self.source and self.key(header) >= self.selected_at

    def on_image(self, message):
        if self.current(message.header) and message.encoding == "bgr8" and message.width and message.height:
            self.latest = message

    def on_tags(self, message):
        if not self.current(message.header): return
        self.tags[self.key(message.header)] = message
        while len(self.tags) > 45: self.tags.popitem(last=False)

    def on_enable(self, request, response):
        self.enabled = request.data
        self.generation += 1
        self.latest = None
        self.publish_status()
        response.success, response.message = True, "YOLO 已开启" if self.enabled else "YOLO 已关闭"
        return response

    def infer(self, message, size):
        if self.detector is None or self.loaded_size != size:
            cv2.setNumThreads(2)
            model = self.model if size == 640 else self.model.with_name(f"{self.model.stem}-{size}{self.model.suffix}")
            self.detector = YoloDetector(model, self.names, size=size)
            self.loaded_size = size
        rows = np.frombuffer(bytes(message.data), np.uint8).reshape(message.height, message.step)
        pixels = rows[:, :message.width * 3].reshape(message.height, message.width, 3).copy()
        return pixels, self.detector.detect(pixels)

    def poll(self):
        if self.job is not None and self.job[0].done():
            job, generation, message = self.job
            self.job = None
            try:
                pixels, detections = job.result()
                self.error = ""
                if generation == self.generation and self.current(message.header):
                    age = (self.get_clock().now().nanoseconds - self.key(message.header)) / 1e9
                    if -.05 <= age <= .8: self.publish(message, pixels, detections)
            except Exception as error:
                self.error = str(error)
            self.publish_status()
        if self.enabled and self.job is None and self.latest is not None:
            message, self.latest = self.latest, None
            self.job = (self.worker.submit(self.infer, message, self.size), self.generation, message)

    def publish(self, message, pixels, detections):
        self.outputs.publish(ObjectDetectionFrame(header=message.header, model=self.model.name,
            image_width=message.width, image_height=message.height,
            detections=[ObjectDetection(**item) for item in detections]))
        now = time.monotonic()
        if self.last_output:
            rate = 1 / (now - self.last_output)
            self.fps = .8 * self.fps + .2 * rate if self.fps else rate
        self.last_output = now
        frame = self.tags.get(self.key(message.header))
        tags = [{"id": tag.id, "corners": [(point.x, point.y) for point in tag.corners]}
                for tag in frame.detections] if frame is not None else []
        pixels = annotate(pixels, detections, tags)
        if self.preview.get_subscription_count():
            self.preview.publish(Image(header=message.header, encoding="bgr8", height=message.height,
                width=message.width, step=message.width * 3, data=pixels.tobytes()))
        if self.compressed.get_subscription_count():
            self.compressed.publish(CompressedImage(header=message.header, format="jpeg", data=jpeg_preview(pixels)))

    def close(self):
        self.worker.shutdown(wait=True, cancel_futures=True)


def main():
    rclpy.init()
    node = YoloNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
