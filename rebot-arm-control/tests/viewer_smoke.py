"""Render the real Tk/OpenGL window with synthetic feedback; never open serial ports."""

import sys
import traceback
from pathlib import Path

APP_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(APP_DIR))
sys.path.insert(0, str(APP_DIR / "vendor"))

import tkinter as tk
from OpenGL import GL
from PIL import Image

from app import RebotApp


errors = []


def exercise(app, screenshot: Path):
    try:
        assert app.viewer is not None, "3D viewer failed to load"
        app._set_ui_state("connected")
        follower = {
            "shoulder_pan.pos": 20.0,
            "shoulder_lift.pos": -35.0,
            "elbow_flex.pos": -60.0,
            "wrist_flex.pos": 15.0,
            "wrist_yaw.pos": 25.0,
            "wrist_roll.pos": 30.0,
            "gripper.pos": -2.5,
        }
        app._update_telemetry(
            {"leader": dict(follower), "follower": follower, "fps": 50.0, "controlling": False}
        )
        app.root.update()
        app.root.after(300, lambda: capture(app, screenshot))
    except Exception:
        errors.append(traceback.format_exc())
        app.smoke_test = True
        app.on_close()


def capture(app, screenshot: Path):
    try:
        app.root.update()
        canvas = app.viewer.canvas
        assert canvas.context_created, "GLX context was not created"
        assert canvas.error is None, canvas.error
        assert app.viewer.ready, app.viewer.status_var.get()
        assert len(canvas.display_lists) == 34, len(canvas.display_lists)
        assert canvas.transforms is not None, "No synthetic FK pose was rendered"
        assert canvas.frames is not None and set(canvas.frames) == {"end", "gripper", "grasp"}
        assert app.handeye_panel.winfo_exists(), "Hand-eye calibration tab failed to load"
        assert tuple(
            app.right_notebook.tab(tab, "text") for tab in app.right_notebook.tabs()
        ) == ("B601-DM 三维数字孪生", "运行日志")
        assert canvas.winfo_width() > 400 and canvas.winfo_height() > 200
        canvas.request_render()
        app.root.update()
        # Read the actual OpenGL framebuffer rather than the desktop, which may
        # legitimately be locked during a hardware-free SSH smoke test.
        width, height = canvas.winfo_width(), canvas.winfo_height()
        canvas.tkMakeCurrent()
        canvas.redraw()
        pixels = GL.glReadPixels(0, 0, width, height, GL.GL_RGB, GL.GL_UNSIGNED_BYTE)
        image = Image.frombytes("RGB", (width, height), pixels).transpose(Image.Transpose.FLIP_TOP_BOTTOM)
        image.save(screenshot)
        assert screenshot.stat().st_size > 10000
        assert len(image.convert("L").getextrema()) == 2
        assert image.convert("L").getextrema()[1] > 100, "Rendered frame is blank"
        # Also inspect the small coordinate markers with a close-up camera.
        canvas.target = canvas.frames["grasp"][:3, 3].copy()
        canvas.distance = 0.30
        canvas.request_render()
        app.root.update()
        canvas.tkMakeCurrent()
        canvas.redraw()
        pixels = GL.glReadPixels(0, 0, width, height, GL.GL_RGB, GL.GL_UNSIGNED_BYTE)
        closeup = Image.frombytes("RGB", (width, height), pixels).transpose(Image.Transpose.FLIP_TOP_BOTTOM)
        closeup_path = screenshot.with_name("viewer-frames-closeup.png")
        closeup.save(closeup_path)
        assert closeup_path.stat().st_size > 5000
        print(
            "VIEWER_SMOKE_OK",
            {"meshes": len(canvas.display_lists), "frames": list(canvas.frames), "canvas": (canvas.winfo_width(), canvas.winfo_height()), "screenshot": str(screenshot), "closeup": str(closeup_path)},
            flush=True,
        )
    except Exception:
        errors.append(traceback.format_exc())
    finally:
        app.smoke_test = True
        app.on_close()


def main():
    screenshot = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else APP_DIR / "viewer-smoke.png"
    root = tk.Tk()
    app = RebotApp(root, smoke_test=False)
    # Reserve enough render area below telemetry; gui_smoke checks default layout.
    root.geometry("1360x1000")
    root.after(1200, lambda: exercise(app, screenshot))
    root.mainloop()
    if errors:
        print(errors[0], file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
