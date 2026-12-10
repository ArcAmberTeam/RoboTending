"""Executor-owned adapter to the independent camera/vision ROS domain."""

import json
import time

from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.task import Future
from rebotarm_apriltag_msgs.msg import AprilTagFrame
from rebotarm_msgs.msg import ObjectDetectionFrame, CameraConfiguration
from rebotarm_msgs.srv import ListCameras, SelectCamera, ListCameraResolutions, SetCameraResolution
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from std_srvs.srv import SetBool
from robotending.vision import camera_frame_id
from .camera_view import CameraViews


class VisionClient:
    def __init__(self, owner, *, domain_id=42, view_estimate=None, views=None):
        self.context = Context()
        self.context.init(args=[], domain_id=domain_id)
        self.node = Node("rebotarm_operator_vision", context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.timer = owner.create_timer(.01, self.poll)
        self.clients = {
            "camera_list": self.node.create_client(ListCameras, "/rebotarm/camera/list"),
            "camera_select": self.node.create_client(SelectCamera, "/rebotarm/camera/select"),
            "camera_resolutions": self.node.create_client(ListCameraResolutions, "/rebotarm/camera/resolutions"),
            "camera_resolution": self.node.create_client(SetCameraResolution, "/rebotarm/camera/resolution"),
            "yolo_enable": self.node.create_client(SetBool, "/rebotarm/yolo/enable"),
        }
        self.pending = {}
        self.selected, self.source, self.selected_at = "", "", 0
        self.configuration = None
        self.views = views if views is not None else CameraViews(view_estimate)
        self.frames = {}
        self.tags = self.objects = None
        self.yolo = {"enabled": False, "ready": False, "error": "YOLO 未连接", "model": ""}
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(String, "/rebotarm/camera/selected", self.on_selection, retained)
        self.node.create_subscription(CameraConfiguration, "/rebotarm/camera/configuration", self.on_configuration, retained)
        self.node.create_subscription(String, "/rebotarm/yolo/status", self.on_status, retained)
        for name, topic in (("camera", "/rebotarm/apriltag/image/compressed"), ("yolo", "/rebotarm/yolo/image/compressed")):
            self.node.create_subscription(CompressedImage, topic, lambda msg, key=name: self.on_image(key, msg), qos_profile_sensor_data)
        self.node.create_subscription(AprilTagFrame, "/rebotarm/apriltag/detections", self.on_tags, qos_profile_sensor_data)
        self.node.create_subscription(ObjectDetectionFrame, "/rebotarm/yolo/detections", self.on_objects, qos_profile_sensor_data)

    @staticmethod
    def stamp(header):
        return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec

    def current(self, message, age=.8):
        if message is None: return False
        stamp = self.stamp(message.header)
        return (message.header.frame_id == self.source and stamp >= self.selected_at
                and -.05 <= (self.node.get_clock().now().nanoseconds - stamp) / 1e9 <= age)

    def on_selection(self, message):
        if self.configuration is not None and message.data == self.configuration.camera_id: return
        self.configuration = None
        self.selected, self.source = message.data, camera_frame_id(message.data)
        self.selected_at = self.node.get_clock().now().nanoseconds
        self.frames.clear()
        self.tags = self.objects = None

    def on_configuration(self, message):
        if self.configuration is not None and self.stamp(message.header) < self.selected_at: return
        self.configuration = message
        self.selected, self.source = message.camera_id, message.header.frame_id
        self.selected_at = self.stamp(message.header)
        self.frames.clear()
        self.tags = self.objects = None

    @staticmethod
    def resolution(item):
        return {key: getattr(item, key) for key in ("id", "width", "height", "inference_size")}

    def on_status(self, message):
        try:
            value = json.loads(message.data)
            if isinstance(value, dict): self.yolo = value
        except ValueError:
            pass

    def on_image(self, key, message):
        if self.current(message): self.frames[key] = message

    def on_tags(self, message):
        if self.current(message): self.tags = message

    def on_objects(self, message):
        if self.current(message): self.objects = message

    def image(self):
        for key in ("yolo", "camera"):
            message = self.frames.get(key)
            if self.current(message): return message
        return None

    def state(self):
        tags = self.tags if self.current(self.tags) else None
        objects = self.objects if self.current(self.objects) else None
        online = bool(self.node.count_publishers("/rebotarm/yolo/status"))
        streaming = self.image() is not None
        configuration = self.configuration
        view = None
        if (streaming and configuration is not None
                and camera_frame_id(self.selected, configuration.resolution.width, configuration.resolution.height) == self.source):
            try:
                view = self.views.get(configuration)
            except (OSError, ValueError, TypeError):
                pass  # A broken display preference must not suppress joint/vision state.
        return {"selected": self.selected, "streaming": streaming, "view": view,
            "family": tags.family if tags else "", "tagIds": sorted({tag.id for tag in tags.detections if tag.id in (0, 2)}) if tags and tags.frame_valid else [],
            "yolo": {**self.yolo, "ready": online and bool(self.yolo.get("ready")),
                     "detecting": objects is not None,
                     "error": self.yolo.get("error", "") if online else "YOLO 未连接"},
            "objects": [{key: getattr(item, key) for key in ("class_id", "label", "confidence", "x", "y", "width", "height")}
                        for item in objects.detections] if objects else []}

    def poll(self):
        for _ in range(8): self.executor.spin_once(timeout_sec=0.)
        for call, (deadline, client, result) in tuple(self.pending.items()):
            if time.monotonic() >= deadline:
                self.pending.pop(call)
                client.remove_pending_request(call)
                result.set_exception(TimeoutError("视觉服务响应超时"))

    def request(self, request):
        action = request["action"]
        if action == "vision_state": return self.state()
        if action == "camera_view_set":
            configuration = self.configuration
            if (configuration is None or request.get("camera") != self.selected
                    or request.get("resolution") != configuration.resolution.id):
                raise ValueError("摄像头或分辨率已改变，请重新打开设置")
            view = self.views.save(configuration, request.get("horizontalFovDeg"))
            return {"accepted": True, "view": view}
        client = self.clients[action]
        if not client.service_is_ready(): raise ValueError("视觉服务未连接")
        if action == "camera_resolutions":
            message = ListCameraResolutions.Request()
        elif action == "camera_list":
            message = ListCameras.Request()
        elif action in {"camera_select", "camera_resolution"}:
            identifier = request.get("camera")
            if not isinstance(identifier, str) or not 0 < len(identifier) <= 512 or any(c in identifier for c in "\0\r\n"):
                raise ValueError("请选择有效摄像头")
            if action == "camera_resolution":
                if request.get("resolution") not in {"480p", "720p", "1080p"}: raise ValueError("无效分辨率")
                message = SetCameraResolution.Request(camera_id=identifier, id=request["resolution"])
            else:
                message = SelectCamera.Request(id=identifier)
        else:
            if type(request.get("enabled")) is not bool: raise ValueError("enabled 必须为布尔值")
            message = SetBool.Request(data=request["enabled"])
        result = Future()

        def completed(call):
            if self.pending.pop(call, None) is None: return
            try:
                response = call.result()
                if action == "camera_resolutions":
                    data = {"resolutions": [self.resolution(item) for item in response.resolutions],
                            "selected": response.configuration.camera_id,
                            "resolution": response.configuration.resolution.id,
                            "canSelect": response.can_select, "message": response.message}
                elif action == "camera_list":
                    data = {"cameras": [{key: getattr(item, key) for key in ("id", "name", "endpoint", "available", "reason")}
                                        for item in response.cameras], "selected": response.selected_id,
                            "canSelect": response.can_select, "streaming": response.streaming, "message": response.message,
                            "resolutions": [self.resolution(item) for item in response.resolutions],
                            "resolution": response.configuration.resolution.id}
                else:
                    if not response.success: raise ValueError(response.message)
                    data = {"accepted": True}
                    if action == "camera_select":
                        data["selected"] = response.selected_id
                        self.on_selection(String(data=response.selected_id))
                    elif action == "camera_resolution":
                        self.on_configuration(response.configuration)
                        data.update(selected=response.configuration.camera_id, resolution=response.configuration.resolution.id)
                    else:
                        self.frames.pop("yolo", None)
                        self.objects = None
                result.set_result(data)
            except Exception as error:
                result.set_exception(error)
        call = client.call_async(message)
        self.pending[call] = (time.monotonic() + 2.5, client, result)
        call.add_done_callback(completed)
        return result

    def close(self):
        self.executor.shutdown(timeout_sec=.2)
        self.node.destroy_node()
        self.context.try_shutdown()
