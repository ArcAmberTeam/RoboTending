"""Exercise typed ROS services with inert callbacks on an isolated ROS domain."""

import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rebotarm_msgs.msg import CanInterface
from rebotarm_msgs.srv import ListCanInterfaces, SelectCanInterface
from robotending.operator.can_client import CanClient


def test_can_ros_roundtrip_and_failure_propagation():
    # No RealArm instance, motor SDK, production domain or hardware commands.
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=227)
    server = Node("can_contract_server", context=context)
    caller = Node("can_contract_caller", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(server)
    executor.add_node(caller)
    selected = "socketcan:can0"

    def listing(_, response):
        response.interfaces = [CanInterface(id=selected, name="can0", transport="socketcan",
            endpoint="can0", state="up", available=True)]
        response.selected_id, response.can_select = selected, True
        return response

    def select(request, response):
        response.success = request.id == selected
        response.selected_id = selected
        response.message = "interface disappeared"
        return response

    server.create_service(ListCanInterfaces, "/rebotarm/can/list", listing)
    server.create_service(SelectCanInterface, "/rebotarm/can/select", select)
    client = CanClient(caller)
    try:
        assert client.list.wait_for_service(timeout_sec=5)
        assert client.select.wait_for_service(timeout_sec=5)
        for request in ({"action": "can_list"}, {"action": "can_select", "interface": selected},
                        {"action": "can_select", "interface": "socketcan:gone"}):
            future = client.request(request)
            deadline = time.monotonic() + 4
            while not future.done() and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=.05)
            assert future.done()
            if request.get("interface") == "socketcan:gone":
                assert isinstance(future.exception(), ValueError)
                assert "disappeared" in str(future.exception())
            elif request["action"] == "can_list":
                assert future.result()["interfaces"][0]["id"] == selected
                assert future.result()["canSelect"]
            else:
                assert future.result() == {"accepted": True, "selected": selected}
        assert not client.pending
    finally:
        executor.shutdown()
        caller.destroy_node()
        server.destroy_node()
        context.shutdown()
