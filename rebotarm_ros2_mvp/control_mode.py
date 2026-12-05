"""Switch the active input source on the running B601-DM mock simulation."""

import argparse
from pathlib import Path
import subprocess

import rclpy
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents, SwitchController
from rclpy.node import Node


CONTROLLER_MANAGER = "/controller_manager"
LEADER_CONTROLLER = "arm102_controller"
TAG_CONTROLLER = "apriltag_controller"
RVIZ_CONTROLLERS = ("rebotarm_controller", "gripper_controller")
MODES = {"rviz": RVIZ_CONTROLLERS, "arm102": (LEADER_CONTROLLER,), "tag": (TAG_CONTROLLER,)}
CONTROLLED = {name for controllers in MODES.values() for name in controllers}
CONTROLLER_CONFIGS = {
    LEADER_CONTROLLER: "arm102-controller.yaml",
    TAG_CONTROLLER: "apriltag-controller.yaml",
}


def active_mock(components):
    return (
        len(components) == 1
        and components[0].name == "RebotArmMockSystem"
        and components[0].plugin_name == "mock_components/GenericSystem"
        and components[0].state.label == "active"
    )


def call(node, service_type, service_name, request=None):
    endpoint = f"{CONTROLLER_MANAGER}/{service_name}"
    client = node.create_client(service_type, endpoint)
    try:
        if not client.wait_for_service(timeout_sec=4.0):
            raise RuntimeError(f"Service unavailable: {endpoint}")
        future = client.call_async(service_type.Request() if request is None else request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=6.0)
        if not future.done():
            raise RuntimeError(f"Service timed out: {endpoint}")
        return future.result()
    finally:
        node.destroy_client(client)


def controller_states(node):
    return {entry.name: entry.state for entry in call(node, ListControllers, "list_controllers").controller}


def print_mode(states):
    active = {name for name in CONTROLLED if states.get(name) == "active"}
    mode = next((mode for mode, desired in MODES.items() if active == set(desired)), "unknown")
    print(f"Mode: {mode}")
    for name in sorted(CONTROLLED):
        print(f"  {name}: {states.get(name, 'unloaded')}")
    return mode


def select_mode(node, mode):
    if not active_mock(call(node, ListHardwareComponents, "list_hardware_components").component):
        raise RuntimeError("The active B601-DM mock hardware was not found")
    states = controller_states(node)
    if mode == "status":
        print_mode(states)
        return

    desired = set(MODES[mode])
    for name in sorted(desired):
        if name not in CONTROLLER_CONFIGS or states.get(name) not in (None, "unconfigured"):
            continue
        config = Path(__file__).with_name(CONTROLLER_CONFIGS[name])
        subprocess.run(
            ["ros2", "run", "controller_manager", "spawner", name,
             "-c", CONTROLLER_MANAGER, "-p", str(config), "--inactive",
             "--controller-manager-timeout", "5", "--service-call-timeout", "5"],
            check=True, timeout=20,
        )
        states = controller_states(node)

    active = {name for name in CONTROLLED if states.get(name) == "active"}
    activate = sorted(desired - active)
    deactivate = sorted(active - desired)
    if activate or deactivate:
        request = SwitchController.Request(
            activate_controllers=activate,
            deactivate_controllers=deactivate,
            strictness=SwitchController.Request.STRICT,
        )
        request.timeout.sec = 3
        result = call(node, SwitchController, "switch_controller", request)
        if not result.ok:
            raise RuntimeError(f"Controller switch failed: {result.message}")
    if print_mode(controller_states(node)) != mode:
        raise RuntimeError("Controller state did not match the requested mode")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=(*MODES, "status"))
    args = parser.parse_args()
    rclpy.init()
    node = Node("rebotarm_select_control")
    try:
        select_mode(node, args.mode)
    except (RuntimeError, subprocess.SubprocessError) as exc:
        parser.exit(1, f"{exc}\n")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
