"""Enumerate Linux capture devices through an injected V4L2 capability probe."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from rebotarm_msgs.srv import SelectCamera
from robotending.vision.cameras import Cameras
from robotending.vision.apriltag_node import AprilTagNode


def test_capture_nodes_stable_ids_permissions_and_unplug(tmp_path):
    sys, dev = tmp_path / "sys", tmp_path / "dev"
    aliases = dev / "v4l/by-id"
    aliases.mkdir(parents=True)
    for index in range(3):
        entry = sys / f"class/video4linux/video{index}"
        entry.mkdir(parents=True)
        (entry / "name").write_text("Test Camera")
        (entry / "index").write_text(str(index % 2))
        (dev / entry.name).touch()
    stable = aliases / "usb-camera-video-index0"
    stable.symlink_to(dev / "video0")
    def probe(path):
        if path.name == "video2": raise PermissionError()
        return path.name == "video0"
    cameras = Cameras(tmp_path / "selection.json", sys_root=sys, dev_root=dev, probe=probe)
    items = cameras.devices()
    assert [x.endpoint for x in items] == [str(stable), str(dev / "video2")]
    assert not items[1].available
    cameras.save(cameras.require(str(stable)))
    assert cameras.load() == str(stable)
    with pytest.raises(ValueError, match="权限"): cameras.require(str(dev / "video2"))
    (dev / "video0").unlink()
    with pytest.raises(ValueError): cameras.require(str(stable))


def test_selection_requires_disarmed_robot_and_released_capture():
    node = Mock(control_mode="rviz", device="old")
    node.change.side_effect = lambda *args: AprilTagNode.change(node, *args)
    request = SelectCamera.Request(id="new")
    assert not AprilTagNode.on_select(node, request, SelectCamera.Response()).success
    node.cameras.require.assert_not_called()
    node.control_mode = "disabled"
    node.stream.closed = False
    assert not AprilTagNode.on_select(node, request, SelectCamera.Response()).success
    node.cameras.save.assert_not_called()
    node.stream.closed = True
    node.cameras.resolution.return_value = SimpleNamespace(id="480p", width=640, height=480)
    node.cameras.require.return_value = SimpleNamespace(endpoint="new")
    result = AprilTagNode.on_select(node, request, SelectCamera.Response())
    assert result.success and result.selected_id == "new"
    assert node.stream is None and node.frame_at == -float("inf")



def test_resolution_inventory_discrete_and_stepwise(monkeypatch):
    import errno
    import struct
    from robotending.vision import resolutions
    monkeypatch.setattr(resolutions.os, 'open', lambda *args: 123)
    monkeypatch.setattr(resolutions.os, 'close', lambda fd: None)
    def ioctl(fd, command, data):
        index = struct.unpack_from('I', data)[0]
        if command == 0xc0405602:
            if index > 1: raise OSError(errno.EINVAL, 'end')
            data[44:48] = b'YUYV' if index == 0 else b'MJPG'
        else:
            if index: raise OSError(errno.EINVAL, 'end')
            if data[4:8] == b'YUYV':
                struct.pack_into('IIIIIII', data, 8, 3, 640, 1920, 640, 480, 1080, 240)
            else:
                struct.pack_into('III', data, 8, 1, 640, 480)
    monkeypatch.setattr(resolutions.fcntl, 'ioctl', ioctl)
    modes = resolutions.supported_resolutions('/dev/test')
    assert [(x.id, x.pixel_format) for x in modes] == [('480p', 'MJPG'), ('720p', 'YUYV')]


def test_resolution_is_supported_persisted_and_calibration_specific(tmp_path):
    from robotending.vision.resolutions import PROFILES
    from robotending.vision.cameras import DEFAULT_CAMERA, camera_frame_id
    cameras = Cameras(tmp_path / 'selection.json', modes=lambda device: list(PROFILES[:2]))
    camera = SimpleNamespace(endpoint=DEFAULT_CAMERA)
    assert cameras.resolution(DEFAULT_CAMERA).id == '480p'
    cameras.save(camera, cameras.resolution(DEFAULT_CAMERA, '720p'))
    assert cameras.resolution(DEFAULT_CAMERA).id == '720p'
    with pytest.raises(ValueError): cameras.resolution(DEFAULT_CAMERA, '1080p')
    assert camera_frame_id(DEFAULT_CAMERA) == 'gripper_camera_optical_frame'
    assert camera_frame_id(DEFAULT_CAMERA, 1280, 720) != 'gripper_camera_optical_frame'


def test_stale_camera_resolution_request_does_not_change_capture():
    from rebotarm_msgs.msg import CameraConfiguration
    from rebotarm_msgs.srv import SetCameraResolution
    node = Mock(device='new', configuration_message=CameraConfiguration())
    response = AprilTagNode.on_resolution(node, SetCameraResolution.Request(camera_id='old', id='720p'), SetCameraResolution.Response())
    assert not response.success
    node.change.assert_not_called()


def test_camera_rejects_negotiated_resolution_mismatch(tmp_path, monkeypatch):
    from robotending_core.vision.vision_camera import CameraStream
    from robotending_core.vision import vision_camera
    device = tmp_path / 'video'
    device.touch()
    capture = Mock()
    capture.isOpened.return_value = True
    capture.get.side_effect = [640., 480.]
    monkeypatch.setattr(vision_camera.cv2, 'VideoCapture', lambda *args: capture)
    stream = CameraStream(str(device), width=1280, height=720, pixel_format='MJPG')
    stream.start()
    stream.stop()
    messages = []
    while not stream.statuses.empty(): messages.append(stream.statuses.get_nowait())
    assert any(item['state'] == 'error' and '实际 640×480' in item['message'] for item in messages)
    capture.read.assert_not_called()
    capture.release.assert_called_once()
