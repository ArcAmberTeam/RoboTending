"""One desktop hardware owner, including the legacy console during upgrade."""
from __future__ import annotations

import os
from pathlib import Path


class ApplicationLock:
    def __enter__(self):
        if os.name != "posix":
            raise RuntimeError("硬件程序请在 Jetson Linux 桌面启动。")
        import fcntl
        # /proc inspection handles the old, already-running console which did
        # not acquire this lock. flock closes the race between new entry points.
        cache = Path.home() / ".cache"
        cache.mkdir(exist_ok=True)
        self.handle = open(cache / "rebot-arm-desktop.lock", "a+")
        try:
            fcntl.flock(self.handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
            for proc in Path("/proc").iterdir():
                if not proc.name.isdigit() or int(proc.name) == os.getpid():
                    continue
                try:
                    args = (proc / "cmdline").read_bytes().split(b"\0")
                    if not args or "python" not in Path(os.fsdecode(args[0])).name:
                        continue
                    for arg in args[1:3]:
                        script = Path(os.fsdecode(arg))
                        if script.name not in {"app.py", "collect_handeye.py"}:
                            continue
                        if not script.is_absolute():
                            script = (proc / "cwd").resolve() / script
                        if (script.parent / "controller.py").is_file() and (script.parent / "camera_calibration.py").is_file():
                            raise RuntimeError("主控制台或采集程序已经打开。请先在原窗口正常退出，再启动本程序；退出已连接的程序会回零。")
                except (OSError, ValueError):
                    continue
        except BlockingIOError:
            self.handle.close()
            raise RuntimeError("主控制台或采集程序已经打开，请先正常退出原窗口。") from None
        except Exception:
            self.handle.close()
            raise
        return self

    def __exit__(self, *_):
        self.handle.close()
