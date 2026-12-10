"""Typed camera RPC and selected-source isolation without opening hardware."""
import time
import math
import numpy as np
import pytest
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rebotarm_msgs.msg import CameraDevice, CameraConfiguration, CameraResolution
from rebotarm_msgs.srv import ListCameras, SelectCamera, ListCameraResolutions, SetCameraResolution
from sensor_msgs.msg import Image
from std_msgs.msg import String
from robotending.operator.vision_client import VisionClient
from robotending.vision import camera_frame_id
from robotending.operator.controller import Operator
from unittest.mock import Mock
from robotending.operator.camera_view import camera_view, CameraViews


def test_camera_rpc_and_old_camera_frames_are_discarded():
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=228)
    owner = Node("vision_test_owner", context=context)
    server = Node("vision_test_server", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(owner)
    executor.add_node(server)
    client = VisionClient(owner, domain_id=228)
    selected = "/dev/video0"
    def listing(_, response):
        response.cameras = [CameraDevice(id=selected, endpoint=selected, name="Test camera", available=True)]
        response.selected_id, response.can_select = selected, True
        return response
    def select(request, response):
        response.success = request.id in ("/dev/video0", "/dev/video2")
        response.selected_id = request.id if response.success else selected
        response.message = "camera unplugged"
        return response
    server.create_service(ListCameras, "/rebotarm/camera/list", listing)
    server.create_service(SelectCamera, "/rebotarm/camera/select", select)
    def configuration():
        result = CameraConfiguration(camera_id="/dev/video2", resolution=CameraResolution(id="720p", width=1280, height=720, inference_size=480))
        result.header.frame_id = camera_frame_id("/dev/video2", 1280, 720)
        result.header.stamp = server.get_clock().now().to_msg()
        return result
    def resolutions(_, response):
        response.configuration = configuration()
        response.resolutions = [response.configuration.resolution]
        response.can_select = True
        return response
    def resolution(request, response):
        response.success = request.camera_id == "/dev/video2" and request.id == "720p"
        response.configuration = configuration()
        return response
    server.create_service(ListCameraResolutions, "/rebotarm/camera/resolutions", resolutions)
    server.create_service(SetCameraResolution, "/rebotarm/camera/resolution", resolution)
    try:
        assert client.clients["camera_list"].wait_for_service(timeout_sec=5)
        assert client.clients["camera_select"].wait_for_service(timeout_sec=5)
        for request in ({"action": "camera_list"}, {"action": "camera_select", "camera": "/dev/video2"},
                        {"action": "camera_select", "camera": "/dev/gone"}):
            call = client.request(request)
            deadline = time.monotonic() + 4
            while not call.done() and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=.01)
                client.poll()
            assert call.done()
            if request.get("camera") == "/dev/gone":
                assert "unplugged" in str(call.exception())
            elif request["action"] == "camera_list":
                assert call.result()["cameras"][0]["id"] == selected
            else:
                assert call.result()["selected"] == "/dev/video2"
        image = Image(encoding="bgr8", width=1, height=1, step=3, data=b'\0\0\0')
        image.header.frame_id = camera_frame_id("/dev/video2")
        image.header.stamp = server.get_clock().now().to_msg()
        client.on_image("camera", image)
        assert client.image() is image
        client.on_selection(String(data="/dev/video0"))
        client.on_image("camera", image)
        assert client.image() is None
        assert client.state()["tagIds"] == []
        image.header.frame_id = camera_frame_id("/dev/video0")
        client.on_image("camera", image)  # Same source name with a pre-switch timestamp.
        assert client.image() is None
        image.header.stamp = server.get_clock().now().to_msg()
        client.on_image("camera", image)
        assert client.image() is image
        for request in ({"action": "camera_resolutions"}, {"action": "camera_resolution", "camera": "/dev/video2", "resolution": "720p"}):
            assert client.clients[request["action"]].wait_for_service(timeout_sec=5)
            call = client.request(request)
            deadline = time.monotonic() + 4
            while not call.done() and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=.01)
                client.poll()
            assert call.done() and call.result()["resolution"] == "720p"
        client.on_image("yolo", image)
        assert client.image() is None
        image.header.frame_id = camera_frame_id("/dev/video2", 1280, 720)
        image.header.stamp = server.get_clock().now().to_msg()
        client.on_image("yolo", image)
        assert client.image() is image
        client.on_selection(String(data="/dev/video2"))  # Late legacy notification cannot revert resolution.
        assert client.image() is image
    finally:
        client.close()
        executor.shutdown()
        server.destroy_node()
        owner.destroy_node()
        context.shutdown()


def test_annotated_image_replaces_fallback_with_the_same_capture_stamp():
    camera = Image(encoding="bgr8", width=32, height=32, step=96, data=bytes(32*32*3))
    annotated = Image(encoding="bgr8", width=32, height=32, step=96, data=bytes([255])*(32*32*3))
    camera.header.stamp.sec = annotated.header.stamp.sec = 10
    node = Mock(preview_key=None, preview=None)
    node.vision.image.return_value = camera
    original = Operator.camera(node, 0.)
    node.vision.image.return_value = annotated
    updated = Operator.camera(node, 0.)
    assert original and updated and original != updated
    assert Operator.camera(node, 0.) == updated


def test_ros_compressed_preview_is_forwarded_without_reencoding():
    import base64
    from sensor_msgs.msg import CompressedImage
    jpeg = b"\xff\xd8test\xff\xd9"
    node = Mock(preview_key=None, preview=None)
    node.vision.image.return_value = CompressedImage(format="jpeg", data=jpeg)
    assert Operator.camera(node, 0.) == "data:image/jpeg;base64," + base64.b64encode(jpeg).decode()


def test_fov_estimate_uses_focal_length_and_tcp_mounting_basis():
    # Optical +Z maps to TCP +X; image right maps to TCP -Y.
    basis = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
    view = camera_view(462., basis)
    assert view["horizontalFovDeg"] == pytest.approx(2 * math.degrees(math.atan(320 / 462)))
    assert view["verticalFovDeg"] == pytest.approx(2 * math.degrees(math.atan(240 / 462)))
    assert view["leftBearingDeg"] == pytest.approx(-view["horizontalFovDeg"] / 2)
    assert view["rightBearingDeg"] == pytest.approx(view["horizontalFovDeg"] / 2)
    theta = math.radians(10)
    yaw = np.array([[math.cos(theta), -math.sin(theta), 0], [math.sin(theta), math.cos(theta), 0], [0, 0, 1]])
    mounted = camera_view(462., yaw @ basis)
    assert mounted["leftBearingDeg"] == pytest.approx(view["leftBearingDeg"] - 10)
    assert mounted["rightBearingDeg"] == pytest.approx(view["rightBearingDeg"] - 10)
    for focal in (0., -1., math.nan, math.inf):
        assert camera_view(focal, basis) is None
    for invalid in (np.zeros((3, 3)), np.eye(2), np.eye(3), -basis):
        assert camera_view(462., invalid) is None


def test_fov_state_requires_fresh_matching_camera_and_resolution(tmp_path):
    from sensor_msgs.msg import CompressedImage
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=229)
    owner = Node("camera_view_test_owner", context=context)
    view = camera_view(462., [[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
    client = VisionClient(owner, domain_id=229, views=CameraViews(view, tmp_path / "views.json"))
    selected = "/dev/v4l/by-id/usb-UGREEN_Camera_UGREEN_Camera_SN0001-video-index0"
    def set_source(device, width=640, height=480):
        config = CameraConfiguration(camera_id=device, resolution=CameraResolution(width=width, height=height))
        config.header.frame_id = camera_frame_id(device, width, height)
        config.header.stamp = client.node.get_clock().now().to_msg()
        client.on_configuration(config)
        image = CompressedImage(format="jpeg", data=b"image")
        image.header = config.header
        client.on_image("camera", image)
        return image
    def state():
        return client.request({"action": "vision_state"})
    try:
        assert state()["view"] is None
        image = set_source(selected)
        assert state()["view"] == view
        image.header.stamp.sec -= 2
        assert state()["view"] is None
        set_source(selected, 1280, 720)
        assert state()["view"] is None
        set_source("/dev/video0")
        assert state()["view"] is None
        set_source(selected)
        assert state()["view"] == view
        client.configuration.resolution.id = "480p"
        reply = client.request({"action": "camera_view_set", "camera": selected, "resolution": "480p", "horizontalFovDeg": 90.})
        assert reply["accepted"] and state()["view"]["horizontalFovDeg"] == 90.
        assert state()["view"]["source"] == "manual-display"
        assert view["horizontalFovDeg"] != 90.  # Display overrides never mutate the focal estimate.
        with pytest.raises(ValueError, match="改变"):
            client.request({"action": "camera_view_set", "camera": selected, "resolution": "720p", "horizontalFovDeg": 80.})
        with pytest.raises(ValueError, match="10°"):
            client.request({"action": "camera_view_set", "camera": selected, "resolution": "480p", "horizontalFovDeg": 180.})
        assert CameraViews(view, tmp_path / "views.json").get(client.configuration)["horizontalFovDeg"] == 90.
        client.on_selection(String(data="/dev/video0"))
        assert state()["view"] is None
        set_source(selected, 1280, 720)
        assert state()["view"] is None
        (tmp_path / "views.json").write_text("broken")
        set_source(selected)
        assert state()["streaming"] and state()["view"] is None
    finally:
        client.close()
        owner.destroy_node()
        context.shutdown()
