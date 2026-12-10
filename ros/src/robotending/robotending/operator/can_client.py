"""Asynchronous ROS CAN service adapter for the operator socket protocol."""

from rclpy.task import Future
from rebotarm_msgs.srv import ListCanInterfaces, SelectCanInterface
import time


class CanClient:
    def __init__(self, node):
        self.list = node.create_client(ListCanInterfaces, "/rebotarm/can/list")
        self.select = node.create_client(SelectCanInterface, "/rebotarm/can/select")
        self.pending = {}
        self.timer = node.create_timer(.1, self.expire)

    def expire(self):
        for call, (deadline, client, result) in tuple(self.pending.items()):
            if time.monotonic() >= deadline:
                self.pending.pop(call)
                client.remove_pending_request(call)
                result.set_exception(TimeoutError("CAN 服务响应超时，请刷新连接状态"))

    def request(self, request):
        listing = request["action"] == "can_list"
        client = self.list if listing else self.select
        if not client.service_is_ready():
            raise ValueError("CAN 服务未连接，请检查 ROS 驱动")
        if listing:
            message = ListCanInterfaces.Request()
        else:
            identifier = request.get("interface")
            if not isinstance(identifier, str) or not 0 < len(identifier) <= 512:
                raise ValueError("请选择有效 CAN 接口")
            message = SelectCanInterface.Request(id=identifier)
        result = Future()

        def completed(call):
            if self.pending.pop(call, None) is None:
                return
            try:
                response = call.result()
                if listing:
                    data = {"interfaces": [{name: getattr(device, name) for name in (
                        "id", "name", "transport", "endpoint", "state", "available", "reason")}
                        for device in response.interfaces], "selected": response.selected_id,
                        "canSelect": response.can_select, "message": response.message}
                else:
                    if not response.success:
                        raise ValueError(response.message)
                    data = {"accepted": True, "selected": response.selected_id}
                result.set_result(data)
            except Exception as error:
                result.set_exception(error)

        call = client.call_async(message)
        self.pending[call] = (time.monotonic() + 2.5, client, result)
        call.add_done_callback(completed)
        return result
