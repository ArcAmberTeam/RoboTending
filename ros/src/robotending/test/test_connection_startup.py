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

    def test_macos_reports_unsupported_platform_before_starting_any_nodes(self):
        self.run_connection(False, "Darwin")

    def run_connection(self, fail_gateway, platform="Linux"):
        with TemporaryDirectory(prefix="rt connect ") as directory:
            root = Path(directory)
            binaries = root / "bin"
            binaries.mkdir()
            shutil.copyfile(LAUNCHER, root / "desktop-control.sh")
            (root / "ros-environment.sh").write_text("export ROS_DOMAIN_ID=42\n")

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
if pattern.endswith('$') or not (Path(os.environ['TEST_STATION']) / name).exists():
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
                "FAIL_GATEWAY": "1" if fail_gateway else "0"}
            result = subprocess.run(["bash", str(root / "desktop-control.sh"), "real-connect"],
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
                self.assertEqual(commands, ["gateway 43 ", "driver 43 --motion"])
                again = subprocess.run(["bash", str(root / "desktop-control.sh"), "real-connect"],
                    env=environment, capture_output=True, text=True, timeout=15)
                self.assertEqual(again.returncode, 0, again.stderr)
                self.assertEqual((root / "commands").read_text().splitlines(), commands)


if __name__ == "__main__":
    unittest.main()
