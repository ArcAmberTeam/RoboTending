"""ROS driver service callbacks with inert device adapters; no motor I/O."""

from collections import deque
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest
from rebotarm_msgs.srv import ListCanInterfaces, SelectCanInterface
from robotending.arm.can_bus import CanDevice
from robotending.arm.real_arm import DamiaoArm, RealArm


def driver():
    node = SimpleNamespace(mode="read_only", powered=False, granted=False, active=None,
        goal_reserved=False, stream_profile=None, states=None, arm=Mock(), transport="dm-serial",
        port="/dev/old", can_bus=Mock(), recent_feedback=deque([1]), origin=None, last_goal=None)
    node.can_select = lambda: RealArm.can_select(node)
    node.can_bus.require.return_value = CanDevice("socketcan:can0", "can0", "socketcan", "can0", "up", True)
    return node


@pytest.mark.parametrize("changes", [dict(powered=True), dict(granted=True), dict(mode="fault"),
    dict(active=object()), dict(goal_reserved=True), dict(stream_profile=object()),
    dict(states=[SimpleNamespace(status_code=1)])])
def test_rejects_switch_while_powered_busy_faulted_or_externally_enabled(changes):
    node = driver()
    node.__dict__.update(changes)
    reply = RealArm.on_can_select(node, SelectCanInterface.Request(id="socketcan:can0"), SelectCanInterface.Response())
    assert not reply.success
    node.arm.close.assert_not_called()
    node.can_bus.save.assert_not_called()


def test_selection_releases_old_bus_clears_feedback_and_persists_without_enable():
    node = driver()
    old_bus = node.arm
    reply = RealArm.on_can_select(node, SelectCanInterface.Request(id="socketcan:can0"), SelectCanInterface.Response())
    assert reply.success and reply.selected_id == "socketcan:can0"
    old_bus.close.assert_called_once()
    assert old_bus.method_calls == [("close", (), {})]
    assert node.arm is None and node.sample is None and node.states is None
    assert (node.transport, node.port, node.mode) == ("socketcan", "can0", "read_only")
    assert not node.powered and not node.granted and not node.recent_feedback
    node.can_bus.save.assert_called_once()


def test_disappeared_device_keeps_current_connection():
    node = driver()
    node.can_bus.require.side_effect = ValueError("CAN 接口已拔出")
    reply = RealArm.on_can_select(node, SelectCanInterface.Request(id="socketcan:can0"), SelectCanInterface.Response())
    assert not reply.success and reply.selected_id == "dm-serial:/dev/old"
    node.arm.close.assert_not_called()


def test_list_includes_current_selection_when_device_is_absent():
    node = driver()
    node.can_bus.devices.return_value = []
    reply = RealArm.on_can_list(node, ListCanInterfaces.Request(), ListCanInterfaces.Response())
    assert reply.interfaces == [] and reply.can_select
    assert reply.selected_id == "dm-serial:/dev/old"


@pytest.mark.parametrize("transport", ["socketcan", "dm-serial"])
def test_driver_routes_to_supported_sdk_transport_without_enabling(transport):
    with patch("robotending.arm.real_arm.Controller") as controller:
        arm = DamiaoArm("endpoint", transport)
        if transport == "socketcan":
            controller.assert_called_once_with(channel="endpoint")
            controller.from_dm_serial.assert_not_called()
        else:
            controller.from_dm_serial.assert_called_once_with("endpoint", 921600)
            controller.assert_not_called()
        assert len(arm.motors) == 7
        for motor in arm.motors:
            motor.enable.assert_not_called()
