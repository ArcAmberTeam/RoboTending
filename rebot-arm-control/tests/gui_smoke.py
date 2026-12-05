"""Exercises the real Tk window with synthetic data and no hardware access."""

import sys
import traceback
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import tkinter as tk
from tkinter import font as tkfont

from app import RebotApp


errors = []


def exercise(app):
    try:
        app._set_ui_state("connected")
        assert str(app.start_button["state"]) == "normal"
        assert str(app.stop_button["state"]) == "disabled"
        assert str(app.home_button["state"]) == "normal"

        app._update_telemetry(
            {
                "leader": {"wrist_roll.pos": 2.5},
                "follower": {"wrist_roll.pos": -2.0},
                "fps": 20.0,
                "controlling": True,
            }
        )
        values = app.tree.item("wrist_roll", "values")
        assert values == ("2.5", "2.0", "-0.5", "—", "—"), values

        app._set_ui_state("teleop")
        assert str(app.start_button["state"]) == "disabled"
        assert str(app.stop_button["state"]) == "normal"
        app._set_ui_state("disconnected")
        assert str(app.connect_button["state"]) == "normal"
        assert str(app.calibrate_button["state"]) == "normal"

        app.root.update_idletasks()
        assert app.root.winfo_width() >= 1060
        assert app.root.winfo_height() >= 700
        assert app.tree.winfo_width() > 400
        assert app.tree.winfo_height() > 200
        log_tab = next(
            tab for tab in app.right_notebook.tabs()
            if app.right_notebook.tab(tab, "text") == "运行日志"
        )
        app.right_notebook.select(log_tab)
        app.root.update()
        assert app.log_text.winfo_width() > 300
        app.right_notebook.select(0)
        app.root.update()
        assert app.start_button.winfo_width() > 100
        assert app.start_button.winfo_ismapped()
        default_font = tkfont.nametofont("TkDefaultFont")
        family = default_font.actual("family")
        assert family != "fixed", family
        assert default_font.measure("双臂控制台") > 0
        print(
            "LAYOUT",
            {
                "window": (app.root.winfo_width(), app.root.winfo_height()),
                "tree": (app.tree.winfo_width(), app.tree.winfo_height()),
                "log": (app.log_text.winfo_width(), app.log_text.winfo_height()),
                "font": family,
            },
            flush=True,
        )
        print("GUI_LAYOUT_OK", flush=True)
    except Exception:
        errors.append(traceback.format_exc())
    finally:
        app.smoke_test = True
        app.on_close()


def main():
    root = tk.Tk()
    app = RebotApp(root, smoke_test=False)
    root.after(500, lambda: exercise(app))
    root.mainloop()
    if errors:
        print(errors[0], file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
