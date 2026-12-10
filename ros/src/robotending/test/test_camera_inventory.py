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
    request = SelectCamera.Request(id="new")
    assert not AprilTagNode.on_select(node, request, SelectCamera.Response()).success
    node.cameras.require.assert_not_called()
    node.control_mode = "disabled"
    node.stream.closed = False
    assert not AprilTagNode.on_select(node, request, SelectCamera.Response()).success
    node.cameras.save.assert_not_called()
    node.stream.closed = True
    node.cameras.require.return_value = SimpleNamespace(endpoint="new")
    result = AprilTagNode.on_select(node, request, SelectCamera.Response())
    assert result.success and result.selected_id == "new"
    assert node.stream is None and node.frame_at == -float("inf")

