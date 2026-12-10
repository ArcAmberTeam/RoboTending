"""Exercise the operator request boundary using an inert ROS adapter."""

import math
from unittest.mock import Mock

import pytest

# Use an inert instance to verify request rejection before any device interaction.
from robotending.operator.controller import Operator
from robotending_core.vision.target_tag import TargetTag


def operator():
    node = Mock()
    node.handling = None
    node.availability.return_value = ({name: True for name in (
        "hold", "enable", "disable", "arm102", "undo", "zero", "target", "speed",
        "snapshot", "rviz_mode", "tag", "approach", "return_zero",
    )}, False)
    node.number = Operator.number
    node.default_target = TargetTag()
    node.focal = 520.
    node.size, node.distance, node.speed = 40., 100., 5.
    return node


@pytest.mark.parametrize("value", [None, True, "5", math.nan, math.inf, -1, 301])
def test_rejects_invalid_numbers(value):
    with pytest.raises(ValueError):
        Operator.number({"size": value}, "size", 10, 300)


def test_rechecks_availability_on_every_command():
    node = operator()
    node.availability.return_value = ({"enable": False}, False)
    with pytest.raises(ValueError):
        Operator.execute(node, {"action": "enable"})
    node.submit.assert_not_called()


def test_hold_is_forwarded_and_zero_is_validated():
    node = operator()
    Operator.execute(node, {"action": "hold"})
    node.halt.assert_called_once()
    with pytest.raises(ValueError):
        Operator.execute(node, {"action": "zero", "joint": "arbitrary"})
    node.submit.assert_not_called()


def test_invalid_parameters_do_not_change_settings():
    node = operator()
    with pytest.raises(ValueError):
        Operator.execute(node, {"action": "snapshot", "size": 50, "distance": 50, "speed": 5})
    assert (node.size, node.distance, node.speed) == (40., 100., 5.)
    node.capture_snapshot.assert_not_called()


def test_target_uses_atomic_parameter_update():
    node = operator()
    Operator.execute(node, {"action": "target", "family": "25h9", "id": 2})
    node.parameters.assert_called_once_with({"family": "25h9", "target_id": 2}, key="target")


def test_disconnect_cancels_planned_motion():
    node = operator()
    node.planned_motion = object()
    Operator.execute(node, {"action": "detach"})
    node.halt.assert_called_once()
