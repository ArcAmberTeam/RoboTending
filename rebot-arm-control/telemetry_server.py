#!/usr/bin/env python3
"""Read-only TCP JSON Lines telemetry for the B601 console.

One UTF-8 JSON snapshot followed by ``\n`` is sent per message. The server
never reads commands and never imports hardware drivers. The Tk console keeps
publishing the same observations already shown in its UI. Direct LAN access is
intentional; no SSH tunnel is required.
"""

from __future__ import annotations

import copy
import json
import math
import socket
import socketserver
import threading
import time
from typing import Any


PROTOCOL = "rebot-b601-jsonl-v1"
DEFAULT_HOST = "0.0.0.0"
DEFAULT_PORT = 8766
MAX_MESSAGE_BYTES = 256 * 1024


def encode_snapshot(snapshot: dict[str, Any]) -> bytes:
    """Encode one finite, size-bounded JSONL message."""
    payload = json.dumps(
        snapshot, ensure_ascii=False, separators=(",", ":"), allow_nan=False
    ).encode("utf-8") + b"\n"
    if len(payload) > MAX_MESSAGE_BYTES:
        raise ValueError(f"Telemetry snapshot exceeds {MAX_MESSAGE_BYTES} bytes")
    return payload


class TelemetryHub:
    def __init__(self) -> None:
        self._condition = threading.Condition()
        self._snapshot: dict[str, Any] = {
            "service": "rebot-b601-telemetry",
            "protocol": PROTOCOL,
            "sequence": 0,
            "state": {"state": "disconnected", "message": ""},
            "auto_status": None,
            "telemetry": None,
            "server_time": time.time(),
        }

    def publish_state(self, state: str, message: str = "") -> None:
        with self._condition:
            self._snapshot["state"] = {"state": state, "message": message}
            self._snapshot["sequence"] += 1
            self._snapshot["server_time"] = time.time()
            self._condition.notify_all()

    def publish_telemetry(self, event: dict[str, Any]) -> None:
        telemetry = {
            key: copy.deepcopy(event.get(key))
            for key in ("leader", "follower", "torque", "overload", "fps", "controlling", "observe_ms", "leader_ms", "send_ms", "total_ms")
        }
        with self._condition:
            self._snapshot["telemetry"] = telemetry
            self._snapshot["sequence"] += 1
            self._snapshot["server_time"] = time.time()
            self._condition.notify_all()

    def publish_auto_status(self, event: dict[str, Any]) -> None:
        """Publish controller observations only; this API accepts no commands."""
        allowed = (
            "phase", "message", "request_id", "distance_mm",
            "error_x", "error_y", "deltas",
            "solver_ms", "vision_age_ms", "mode",
            "motion_direction", "motion_amount", "motion_vector_mm", "measurement_timestamp",
            "tag_id", "tag_family", "target_distance_mm",
        )
        with self._condition:
            self._snapshot["auto_status"] = {
                key: copy.deepcopy(event.get(key)) for key in allowed
            }
            self._snapshot["sequence"] += 1
            self._snapshot["server_time"] = time.time()
            self._condition.notify_all()

    def snapshot(self) -> dict[str, Any]:
        with self._condition:
            return copy.deepcopy(self._snapshot)

    def wait_for_snapshot(self, last_sequence: int, timeout: float = 1.0) -> dict[str, Any]:
        """Wait for new data, or return the current snapshot as a heartbeat."""
        with self._condition:
            self._condition.wait_for(lambda: self._snapshot["sequence"] != last_sequence, timeout=timeout)
            return copy.deepcopy(self._snapshot)


class ReadOnlyTelemetryServer:
    def __init__(self, hub: TelemetryHub, port: int = DEFAULT_PORT, host: str = DEFAULT_HOST) -> None:
        self.hub = hub
        self.host = host
        self.port = port
        self.tcpd: socketserver.ThreadingTCPServer | None = None
        self.thread: threading.Thread | None = None
        self.error: str | None = None

    def start(self) -> bool:
        if self.tcpd is not None:
            return True
        hub = self.hub

        class Handler(socketserver.BaseRequestHandler):
            def handle(self) -> None:
                self.request.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                last_sequence = -1
                try:
                    while True:
                        snapshot = hub.wait_for_snapshot(last_sequence, timeout=1.0)
                        # Advance before encoding so one invalid snapshot cannot
                        # cause a tight retry loop. The next valid snapshot wins.
                        last_sequence = snapshot["sequence"]
                        try:
                            payload = encode_snapshot(snapshot)
                        except (TypeError, ValueError):
                            continue
                        self.request.sendall(payload)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return

        class Server(socketserver.ThreadingTCPServer):
            allow_reuse_address = True
            daemon_threads = True

        try:
            # Direct read-only LAN telemetry. No socket input is ever read.
            self.tcpd = Server((self.host, self.port), Handler)
            self.thread = threading.Thread(target=self.tcpd.serve_forever, name="rebot-read-only-tcp", daemon=True)
            self.thread.start()
            self.error = None
            return True
        except OSError as exc:
            self.error = str(exc)
            self.tcpd = None
            return False

    def stop(self) -> None:
        tcpd, thread = self.tcpd, self.thread
        self.tcpd = None
        self.thread = None
        if tcpd is not None:
            tcpd.shutdown()
            tcpd.server_close()
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=2.0)


if __name__ == "__main__":
    # Hardware-free demo for validating TCP → WebSocket → model. It is clearly
    # marked and must never run alongside the real console on the same port.
    hub = TelemetryHub()
    server = ReadOnlyTelemetryServer(hub)
    if not server.start():
        raise SystemExit(server.error)
    hub.publish_state("connected", "硬件无关测试数据")
    print(f"Read-only B601 demo telemetry: tcp://{DEFAULT_HOST}:{DEFAULT_PORT} (JSON Lines)", flush=True)
    try:
        while True:
            now = time.monotonic()
            hub.publish_telemetry({
                "follower": {
                    "shoulder_pan.pos": 25.0 * math.sin(now * 0.45),
                    "shoulder_lift.pos": -25.0 + 12.0 * math.sin(now * 0.55),
                    "elbow_flex.pos": -55.0 + 16.0 * math.sin(now * 0.65),
                    "wrist_flex.pos": 8.0 * math.sin(now * 0.7),
                    "wrist_yaw.pos": 20.0 * math.sin(now * 0.5),
                    "wrist_roll.pos": 35.0 * math.sin(now * 0.8),
                    "gripper.pos": -2.5 - 2.5 * math.sin(now * 0.6),
                },
                "fps": 10.0,
                "controlling": False,
            })
            time.sleep(0.1)
    except KeyboardInterrupt:
        server.stop()
