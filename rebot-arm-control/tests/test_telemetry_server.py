import json
import math
import socket
import unittest

from telemetry_server import (
    DEFAULT_HOST,
    MAX_MESSAGE_BYTES,
    PROTOCOL,
    ReadOnlyTelemetryServer,
    TelemetryHub,
    encode_snapshot,
)


class TelemetryServerTests(unittest.TestCase):
    def setUp(self):
        self.hub = TelemetryHub()
        self.server = ReadOnlyTelemetryServer(self.hub, host="127.0.0.1", port=0)
        self.assertTrue(self.server.start(), self.server.error)
        self.port = self.server.tcpd.server_address[1]
        self.clients = []

    def tearDown(self):
        for client in self.clients:
            client.close()
        self.server.stop()

    def connect(self):
        client = socket.create_connection(("127.0.0.1", self.port), timeout=3)
        client.settimeout(3)
        self.clients.append(client)
        return client, client.makefile("rb")

    def read_snapshot(self, reader):
        line = reader.readline(MAX_MESSAGE_BYTES + 1)
        self.assertGreater(len(line), 1)
        self.assertLessEqual(len(line), MAX_MESSAGE_BYTES)
        self.assertTrue(line.endswith(b"\n"))
        return json.loads(line.decode("utf-8"))

    def test_default_binding_allows_direct_external_access(self):
        self.assertEqual(DEFAULT_HOST, "0.0.0.0")
        self.assertEqual(self.server.tcpd.server_address[0], "127.0.0.1")

    def test_tcp_snapshot_is_read_only_json_lines_with_unchanged_degrees(self):
        self.hub.publish_state("connected")
        self.hub.publish_telemetry({
            "follower": {"shoulder_pan.pos": 12.5},
            "torque": {"filtered": {"shoulder_pan": 0.25}, "available": False},
            "overload": {"joint": "shoulder_pan", "torque": 12.0, "limit": 12.0},
            "fps": 10.0,
        })
        client, reader = self.connect()
        snapshot = self.read_snapshot(reader)
        client.sendall(b'{"action":"stop"}\nhome\nmove\n')
        self.hub.publish_telemetry({"follower": {"shoulder_pan.pos": 13.0}, "fps": 10.0})
        following = self.read_snapshot(reader)
        self.assertEqual(snapshot["service"], "rebot-b601-telemetry")
        self.assertEqual(snapshot["protocol"], PROTOCOL)
        self.assertEqual(snapshot["state"]["state"], "connected")
        self.assertEqual(snapshot["telemetry"]["follower"]["shoulder_pan.pos"], 12.5)
        self.assertEqual(snapshot["telemetry"]["torque"]["filtered"]["shoulder_pan"], 0.25)
        self.assertEqual(snapshot["telemetry"]["overload"]["joint"], "shoulder_pan")
        self.assertEqual(following["telemetry"]["follower"]["shoulder_pan.pos"], 13.0)
        self.assertIsNone(following["telemetry"]["torque"])
        self.assertIsNone(following["telemetry"]["overload"])
        self.assertGreater(following["sequence"], snapshot["sequence"])
        self.assertTrue(math.isfinite(snapshot["server_time"]))

    def test_streams_changes_and_one_second_heartbeat(self):
        self.hub.publish_state("teleop")
        self.hub.publish_telemetry({"follower": {"gripper.pos": -2.5}, "controlling": True})
        _client, reader = self.connect()
        first = self.read_snapshot(reader)
        second = self.read_snapshot(reader)
        self.assertEqual(first["state"]["state"], "teleop")
        self.assertEqual(first["telemetry"]["follower"]["gripper.pos"], -2.5)
        self.assertTrue(first["telemetry"]["controlling"])
        self.assertEqual(second["sequence"], first["sequence"])
        self.assertEqual(second["telemetry"], first["telemetry"])

    def test_multiple_clients_each_get_latest_complete_snapshot(self):
        self.hub.publish_state("connected", "ready")
        self.hub.publish_telemetry({"follower": {"wrist_roll.pos": 30.0}})
        _first_client, first_reader = self.connect()
        _second_client, second_reader = self.connect()
        for reader in (first_reader, second_reader):
            snapshot = self.read_snapshot(reader)
            self.assertEqual(snapshot["state"]["message"], "ready")
            self.assertEqual(snapshot["telemetry"]["follower"]["wrist_roll.pos"], 30.0)

    def test_auto_status_is_complete_serialized_and_never_a_command(self):
        deltas = {"shoulder_pan": 0.1, "elbow_flex": -0.2}
        event = {
            "phase": "lost", "message": "视觉数据已过期，已保持当前姿态。",
            "request_id": "AUTO-TEST-0001", "distance_mm": 392.0,
            "error_x": 0.1, "error_y": -0.2, "deltas": deltas,
            "solver_ms": 3.5, "vision_age_ms": 710.0, "mode": "whole_arm",
            "action": "home", "command": "move", "auto_tracking": True,
        }
        self.hub.publish_auto_status(event)
        deltas["shoulder_pan"] = 99.0
        client, reader = self.connect()
        snapshot = self.read_snapshot(reader)
        client.sendall(b'{"action":"home","auto_tracking":true}\n')
        following = self.read_snapshot(reader)
        status = snapshot["auto_status"]
        self.assertEqual(status["phase"], "lost")
        self.assertEqual(status["deltas"], {"shoulder_pan": 0.1, "elbow_flex": -0.2})
        self.assertEqual(status["solver_ms"], 3.5)
        self.assertEqual(status["vision_age_ms"], 710.0)
        self.assertEqual(status["mode"], "whole_arm")
        self.assertNotIn("action", status)
        self.assertNotIn("command", status)
        self.assertNotIn("auto_tracking", status)
        self.assertEqual(following["auto_status"], status)
        self.assertNotIn("auto_tracking", snapshot)

    def test_encoding_rejects_non_finite_and_oversized_messages(self):
        with self.assertRaises(ValueError):
            encode_snapshot({"value": float("nan")})
        with self.assertRaises(ValueError):
            encode_snapshot({"value": float("inf")})
        with self.assertRaises(ValueError):
            encode_snapshot({"message": "x" * MAX_MESSAGE_BYTES})


if __name__ == "__main__":
    unittest.main()
