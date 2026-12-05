import queue
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from app import RebotApp
from camera_overlay import format_overlay


class Value:
    def __init__(self, value=""):
        self.value = value

    def get(self):
        return self.value

    def set(self, value):
        self.value = value


class Preview:
    def winfo_width(self):
        return 640

    def winfo_height(self):
        return 480


class CameraStatusTests(unittest.TestCase):
    def test_overlay_uses_matching_plan_and_clears_on_loss_or_expiry(self):
        status = {
            "phase": "approach", "message": "接近中", "tag_id": 0, "tag_family": "25h9",
            "measurement_timestamp": 9.9, "motion_direction": "forward", "motion_amount": 0.76,
            "distance_mm": 312, "target_distance_mm": 250,
        }
        target = {"id": 0, "family": "25h9", "timestamp": 9.95, "size_px": 50}
        plan, distance, direction = format_overlay(status, target, tracking=True, now=10, max_age=0.65)
        self.assertEqual(direction, "forward")
        self.assertIn("0.76 mm", plan)
        self.assertIn("312 mm", distance)
        self.assertIn("目标 250 mm", distance)

        for overlay_target, now in ((None, 10), ({**target, "id": 1}, 10), (target, 11)):
            _, distance, direction = format_overlay(status, overlay_target, tracking=True, now=now, max_age=0.65)
            self.assertIsNone(direction)
            self.assertNotIn("312 mm", distance)

        plan, _, direction = format_overlay(
            {**status, "phase": "stopped", "message": "手动停止"},
            target, tracking=False, now=10, max_age=0.65,
        )
        self.assertIsNone(direction)
        self.assertIn("手动停止", plan)
    def make_app(self, state="connected"):
        controller = SimpleNamespace(sent=[])
        controller.send = lambda command, **payload: controller.sent.append((command, payload))
        root = SimpleNamespace(winfo_exists=lambda: False)
        return SimpleNamespace(
            camera_stream=SimpleNamespace(statuses=queue.Queue(), frames=queue.Queue()),
            camera_state="running", camera_status_var=Value(), camera_ids_var=Value(),
            camera_preview=Preview(), camera_photo=None,
            camera_detected_ids=[], camera_tags=[],
            camera_last_frame_at=0.0, camera_last_preview_at=float("inf"),
            auto_tag_var=Value("0"), auto_track_status_var=Value(),
            auto_stop_notice="", controller=controller, root=root, state=state,
            _tag_family_key=lambda: "25h9",
            _update_auto_start_state=lambda: None,
        )

    @staticmethod
    def frame(timestamp):
        target = {
            "id": 0, "family": "25h9", "decoded": True,
            "center": (320.0, 240.0), "size_px": 50.0,
            "image_width": 640, "image_height": 480,
            "corners": ((295, 215), (345, 215), (345, 265), (295, 265)),
        }
        return {
            "jpeg": b"preview-is-deliberately-throttled", "ids": [0], "tags": [target],
            "quality": {"focus_score": 100.0},
            "family": "25h9", "width": 640, "height": 480,
            "timestamp": timestamp, "sequence": 1, "fps": 30.0,
            "capture_ms": 20.0, "detect_ms": 5.0,
        }

    def test_stop_reason_survives_valid_target_and_measurement_is_not_throttled(self):
        app = self.make_app()
        notice = "已停止／未启动 [lost]：视觉数据已过期，已保持当前姿态。"
        app.auto_stop_notice = notice
        app.auto_track_status_var.set("lost：视觉数据已过期，已保持当前姿态。")
        timestamp = time.monotonic()
        app.camera_stream.frames.put(self.frame(timestamp))

        RebotApp._poll_camera(app)

        self.assertEqual(app.auto_track_status_var.get(), "lost：视觉数据已过期，已保持当前姿态。")
        self.assertEqual(app.auto_stop_notice, notice)
        self.assertEqual(app.controller.sent[0][0], "vision_target")
        self.assertEqual(app.controller.sent[0][1]["target"]["timestamp"], timestamp)
        self.assertIn("30.0 fps", app.camera_status_var.get())
        self.assertIn("读取 20.0 ms", app.camera_status_var.get())
        self.assertIn("识别 5.0 ms", app.camera_status_var.get())
        self.assertEqual(len(app.controller.sent), 1)

    def test_stale_video_is_visible_even_without_a_new_frame(self):
        app = self.make_app()
        app.camera_last_frame_at = time.monotonic() - 1.0

        RebotApp._poll_camera(app)

        self.assertIn("画面未更新", app.camera_status_var.get())

    def test_start_with_no_tag_opens_camera_and_arms_selected_target(self):
        app = self.make_app()
        app.camera_stream = None
        app.camera_target = None
        app.center_axes_var = Value("仅水平")
        app.center_joint_order_var = Value("水平俯仰 / 垂直偏航")
        app.center_horizontal_sign_var = Value("反向")
        app.center_vertical_sign_var = Value("正向")
        app.approach_var = Value(False)
        app._center_axis_payload = lambda: RebotApp._center_axis_payload(app)
        app.center_speed_var = Value(3)
        app._selected_tag_id = lambda: 9
        app.open_camera = lambda: setattr(app, "camera_stream", object())
        with patch("app.messagebox.askokcancel", return_value=True):
            RebotApp.on_auto_track_start(app)
        self.assertEqual(app.controller.sent, [("center_start", {
            "confirmed": True, "tag_id": 9, "family": "25h9", "speed_deg_s": 3,
            "center_axes": "horizontal", "horizontal_joint": "wrist_flex", "horizontal_sign": -1,
            "vertical_joint": "wrist_yaw", "vertical_sign": 1,
        })])

    def test_camera_error_clears_target_and_schedules_retry_without_stopping_tracking(self):
        app = self.make_app(state="auto_track")
        app.camera_open_button = app.camera_close_button = SimpleNamespace(configure=lambda **_kwargs: None)
        app._auto_log = lambda _message: None
        retries = []
        app.root.after = lambda delay, callback: retries.append((delay, callback))
        app.camera_stream.statuses.put({"state": "error", "message": "测试相机故障"})
        app.camera_stream.frames.put(self.frame(time.monotonic()))
        RebotApp._poll_camera(app)
        self.assertEqual(app.controller.sent, [("vision_target", {"target": None})])
        self.assertEqual([delay for delay, _ in retries], [2000])
        self.assertIsNone(app.camera_target)

    def test_retry_only_for_the_current_stream(self):
        calls = []
        stream = SimpleNamespace(running=False)
        app = SimpleNamespace(
            closing=False, camera_stream=stream, open_camera=lambda retry_stream: calls.append(retry_stream),
        )
        RebotApp._retry_camera(app, stream)
        self.assertEqual(calls, [stream])
        app.camera_stream = None
        RebotApp._retry_camera(app, stream)
        app.camera_stream = stream
        app.closing = True
        RebotApp._retry_camera(app, stream)
        self.assertEqual(calls, [stream])

    def test_notice_only_reappears_after_an_explicit_new_start(self):
        app = self.make_app()
        app.auto_stop_notice = "已停止／未启动 [lost]：视觉数据已过期，已保持当前姿态。"
        app.auto_track_status_var.set("lost：视觉数据已过期，已保持当前姿态。")
        app.camera_stream.frames.put(self.frame(time.monotonic()))
        RebotApp._poll_camera(app)
        self.assertIn("视觉数据已过期", app.auto_track_status_var.get())

        # This is the same acknowledgment boundary used by the start handler.
        app.auto_stop_notice = ""
        app.camera_stream.frames.put(self.frame(time.monotonic()))
        RebotApp._poll_camera(app)
        self.assertIn("有效目标中心", app.auto_track_status_var.get())


if __name__ == "__main__":
    unittest.main()
