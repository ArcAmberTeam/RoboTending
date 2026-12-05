"""Real Tk acquisition flow with synthetic data and temporary storage only."""
import sys
import tempfile
import time
import traceback
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import tkinter as tk

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from collect_handeye import CollectionApp
from camera_calibration import load_handeye_samples, save_handeye_samples
from visual_servo import SERVO_JOINTS

errors = []


def exercise(app):
    try:
        app.root.update()
        assert app.camera_preview.winfo_width() > 400
        assert app.camera_preview.winfo_height() > 250
        assert app.handeye_panel.capture_button.winfo_ismapped()
        assert not hasattr(app, 'auto_track_start_button')
        now = time.monotonic()
        pose = {f'{j}.pos': 0.0 for j in SERVO_JOINTS}
        app._set_ui_state('connected')
        app.latest_follower = pose
        app.follower_motion_deg = 0.0
        app.capture_history.extend((now - 1.0 + i * 0.1, pose.copy()) for i in range(11))
        app.camera_stream = SimpleNamespace(running=True, statuses=__import__('queue').Queue(), frames=__import__('queue').Queue(), stop=lambda: None)
        app.camera_target = dict(id=0, family='25h9', center=[320, 240], corners=[[280,200],[360,200],[360,280],[280,280]], size_px=80, image_width=640, image_height=480, timestamp=now - .1)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'samples.json'
            with patch('handeye_panel.load_handeye_samples', lambda: load_handeye_samples(path)), patch('handeye_panel.save_handeye_samples', lambda samples: save_handeye_samples(samples, path)), patch('collect_handeye.load_handeye_samples', lambda: load_handeye_samples(path)):
                app.handeye_panel.capture()
                assert len(load_handeye_samples(path)) == 1, app.handeye_panel.metrics_var.get()
                app.handeye_panel.capture()
                assert len(load_handeye_samples(path)) == 1
                assert '过于接近' in app.handeye_panel.metrics_var.get()
                app.camera_target['timestamp'] = now - 5
                app.handeye_panel.capture()
                assert len(load_handeye_samples(path)) == 1
                app.solve_calibration()
                assert '断开' in app.handeye_panel.metrics_var.get()
        app.camera_stream = None
        app._set_ui_state('disconnected')
        assert app.controller.robot is None and app.controller.leader is None
        print('COLLECTION_GUI_OK: capture, duplicate, stale frame, disconnected solve, no hardware', flush=True)
    except Exception:
        errors.append(traceback.format_exc())
    finally:
        app.camera_stream = None
        app.smoke_test = True
        app.on_close()


if __name__ == '__main__':
    root = tk.Tk()
    app = CollectionApp(root)
    root.after(700, lambda: exercise(app))
    root.mainloop()
    if errors:
        print(errors[0], file=sys.stderr)
        raise SystemExit(1)
