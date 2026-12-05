"""Simulation controller names and mock-hardware identification."""

CONTROLLER_MANAGER = "/controller_manager"
LEADER_CONTROLLER = "arm102_controller"
TAG_CONTROLLER = "apriltag_controller"
RVIZ_CONTROLLERS = ("rebotarm_controller", "gripper_controller")
MODES = {"rviz": RVIZ_CONTROLLERS, "arm102": (LEADER_CONTROLLER,), "tag": (TAG_CONTROLLER,)}
CONTROLLED = {name for controllers in MODES.values() for name in controllers}


def active_mock(components):
    return (
        len(components) == 1
        and components[0].name == "RebotArmMockSystem"
        and components[0].plugin_name == "mock_components/GenericSystem"
        and components[0].state.label == "active"
    )
