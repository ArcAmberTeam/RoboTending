"""Exercise the installed launcher with inert process and station commands."""

import os
from pathlib import Path
import shutil
import subprocess
from tempfile import TemporaryDirectory
import unittest


LAUNCHER = Path(__file__).resolve().parents[1] / "launchers/desktop-control.sh"


class ConnectionStartupTest(unittest.TestCase):
    def test_connect_starts_only_gateway_and_unarmed_driver_and_is_idempotent(self):
        self.run_connection(False)

    def test_failed_gateway_never_starts_driver(self):
        self.run_connection(True)

    def test_monitor_starts_only_gateway_and_readonly_driver(self):
        self.run_connection(False, action="real-monitor")

    def test_monitor_reuses_existing_readonly_driver_without_signalling_it(self):
        self.run_connection(False, action="real-monitor", existing_driver=True)

    def test_failed_monitor_gateway_never_starts_driver(self):
        self.run_connection(True, action="real-monitor")

    def test_macos_reports_unsupported_platform_before_starting_any_nodes(self):
        for action in ["real-connect", "real-monitor"]:
            self.run_connection(False, "Darwin", action=action)

    def run_connection(self, fail_gateway, platform="Linux", *, action="real-connect", existing_driver=False):
        with TemporaryDirectory(prefix="rt connect ") as directory:
            root = Path(directory)
            binaries = root / "bin"
            binaries.mkdir()
            shutil.copyfile(LAUNCHER, root / "desktop-control.sh")
            (root / "ros-environment.sh").write_text("export ROS_DOMAIN_ID=42\n")
            # A regression must never send a signal to a real process.
            (root / "shell-env").write_text('kill() { printf "unexpected signal\\n" >> "$TEST_STATION/commands"; return 1; }\n')
            if existing_driver:
                (root / "driver").touch()

            def script(path, content):
                path.write_text(content)
                path.chmod(0o755)

            script(binaries / "flock", "#!/bin/sh\nexit 0\n")
            script(binaries / "uname", f"#!/bin/sh\nprintf '%s\\n' '{platform}'\n")
            script(binaries / "notify-send", "#!/bin/sh\nexit 0\n")
            script(binaries / "sleep", "#!/usr/bin/env python3\nimport time\ntime.sleep(.01)\n")
            script(binaries / "pgrep", """#!/usr/bin/env python3
import os
from pathlib import Path
import sys
pattern = sys.argv[-1]
name = 'gateway' if 'operator_gateway' in pattern else 'driver' if 'real_arm' in pattern else 'unexpected'
if not (Path(os.environ['TEST_STATION']) / name).exists() or (pattern.endswith('$') and os.environ['READONLY_DRIVER'] != '1'):
    sys.exit(1)
print(12345)
""")
            for launcher, name in [("run-operator-gateway.sh", "gateway"), ("run-real-arm.sh", "driver")]:
                script(root / launcher, f"""#!/bin/sh
printf '%s %s %s\\n' '{name}' "$ROS_DOMAIN_ID" "$*" >> "$TEST_STATION/commands"
if [ '{name}' = gateway ] && [ "$FAIL_GATEWAY" = 1 ]; then exit 1; fi
touch "$TEST_STATION/{name}"
""")
            # If optional station components are reached the launcher must fail.
            for name in ["run-apriltag.sh", "run-real-moveit.sh", "run-real-tag.sh", "run-leader-teleop.sh", "run-real-arm102.sh"]:
                script(root / name, "#!/bin/sh\nprintf 'unexpected\\n' >> \"$TEST_STATION/commands\"\nexit 1\n")
            environment = {**os.environ, "PATH": str(binaries) + os.pathsep + os.environ["PATH"],
                "XDG_STATE_HOME": str(root / "state"), "TEST_STATION": directory,
                "FAIL_GATEWAY": "1" if fail_gateway else "0", "BASH_ENV": str(root / "shell-env"),
                "READONLY_DRIVER": "1" if existing_driver else "0"}
            result = subprocess.run(["bash", str(root / "desktop-control.sh"), action],
                env=environment, capture_output=True, text=True, timeout=15)
            if platform != "Linux":
                self.assertNotEqual(result.returncode, 0)
                self.assertIn("请在目标机上操作", result.stderr)
                self.assertNotIn("另一个快捷方式", result.stderr)
                self.assertFalse((root / "commands").exists())
                return
            commands = (root / "commands").read_text().splitlines()
            if fail_gateway:
                self.assertNotEqual(result.returncode, 0)
                self.assertEqual(commands, ["gateway 43 "])
                self.assertIn("ROS 节点未启动", result.stderr)
            else:
                self.assertEqual(result.returncode, 0, result.stderr)
                expected = ["gateway 43 "]
                if not existing_driver:
                    expected.append("driver 43 --motion" if action == "real-connect" else "driver 43 ")
                self.assertEqual(commands, expected)
                again = subprocess.run(["bash", str(root / "desktop-control.sh"), action],
                    env=environment, capture_output=True, text=True, timeout=15)
                self.assertEqual(again.returncode, 0, again.stderr)
                self.assertEqual((root / "commands").read_text().splitlines(), commands)


if __name__ == "__main__":
    unittest.main()
