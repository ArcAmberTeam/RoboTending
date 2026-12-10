"""Local Unix socket transport for the ROS operator, with executor-owned state."""

from concurrent.futures import Future, TimeoutError
import fcntl
import json
import os
from pathlib import Path
from queue import Empty, Full, Queue
import socketserver
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.task import Future as RosFuture
from .controller import Operator


def main():
    directory = Path(os.environ.get("XDG_STATE_HOME", str(Path.home() / ".local/state"))) / "rebotarm-desktop"
    directory.mkdir(parents=True, exist_ok=True)
    socket_path = Path(os.environ.get("RT_OPERATOR_SOCKET", str(directory / "operator.sock")))
    lock = open(str(socket_path) + ".lock", "a")
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    socket_path.unlink(missing_ok=True)
    requests = Queue(maxsize=16)

    class Handler(socketserver.StreamRequestHandler):
        def handle(self):
            self.connection.settimeout(4)
            future = Future()
            try:
                line = self.rfile.readline(4097)
                if len(line) > 4096 or not line.endswith(b"\n"):
                    raise ValueError("Request exceeds 4096 bytes or is incomplete")
                request = json.loads(line)
                if not isinstance(request, dict):
                    raise ValueError("Expected request object")
                requests.put_nowait((request, future))
                reply = future.result(timeout=3)
            except (ValueError, Full, TimeoutError, OSError) as error:
                future.cancel()
                reply = {"ok": False, "output": str(error) or "ROS operator is busy"}
            try:
                self.wfile.write(json.dumps(reply, allow_nan=False).encode() + b"\n")
            except OSError:
                pass

    class Server(socketserver.ThreadingUnixStreamServer):
        daemon_threads = True

    rclpy.init()
    node = Operator()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    last_client = time.monotonic()
    detached = False

    def finish_call(call, future):
        try:
            reply = {"ok": True, "output": "", "data": call.result()}
        except Exception as error:
            reply = {"ok": False, "output": str(error)}
        future.set_result(reply)

    def tick():
        nonlocal last_client, detached
        node.poll()
        for _ in range(8):
            try:
                request, future = requests.get_nowait()
            except Empty:
                break
            if not future.set_running_or_notify_cancel():
                continue
            last_client, detached = time.monotonic(), False
            try:
                result = node.execute(request)
                if isinstance(result, RosFuture):
                    result.add_done_callback(lambda call, pending=future: finish_call(call, pending))
                    continue
                reply = {"ok": True, "output": "", "data": result}
            except Exception as error:
                reply = {"ok": False, "output": str(error)}
            future.set_result(reply)
        if not detached and time.monotonic() - last_client > 3:
            node.execute({"action": "detach"})
            detached = True

    node.create_timer(.02, tick)
    try:
        with Server(str(socket_path), Handler) as server:
            os.chmod(socket_path, 0o600)
            thread = threading.Thread(target=server.serve_forever, daemon=True)
            thread.start()
            try:
                executor.spin()
            except (KeyboardInterrupt, ExternalShutdownException):
                pass
            finally:
                server.shutdown()
                thread.join()
    finally:
        node.handling.close()
        node.vision.close()
        node.locations.close()
        node.snapshot_worker.shutdown(wait=False, cancel_futures=True)
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
        socket_path.unlink(missing_ok=True)
        lock.close()
