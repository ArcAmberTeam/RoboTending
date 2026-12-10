import importlib.machinery
import importlib.util
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch


DESKTOP = Path(__file__).resolve().parents[1] / "desktop"
loader = importlib.machinery.SourceFileLoader("desktop_sessions", str(DESKTOP / "session-control"))
spec = importlib.util.spec_from_loader(loader.name, loader)
sessions = importlib.util.module_from_spec(spec)
loader.exec_module(sessions)


class DesktopSessionsTest(unittest.TestCase):
    def test_container_install_defers_console_until_desktop_login(self):
        with patch.object(Path, "is_dir", return_value=False), \
             patch.object(subprocess, "run") as run:
            sessions.main("start")
        run.assert_not_called()

    def run_session(self, action, active=True):
        with patch.object(Path, "is_dir", return_value=True), \
             patch.object(Path, "glob", return_value=[Path("/run/user/0/bus"), Path("/run/user/1000/bus")]), \
             patch.object(sessions.pwd, "getpwuid", return_value=SimpleNamespace(pw_name="operator")) as account, \
             patch.object(subprocess, "run", side_effect=lambda args, **kwargs: SimpleNamespace(
                 returncode=0 if active or "is-active" not in args else 3)) as run:
            sessions.main(action)
        account.assert_called_once_with(1000)
        commands = [call.args[0] for call in run.call_args_list]
        for command in commands:
            if command[0] == "/usr/lib/robotending-manager/configure-database":
                self.assertEqual(command, ["/usr/lib/robotending-manager/configure-database", "operator"])
                continue
            self.assertEqual(command[:4], ["runuser", "-u", "operator", "--"])
            self.assertIn("XDG_RUNTIME_DIR=/run/user/1000", command)
            self.assertIn("DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/1000/bus", command)
        return commands

    def test_upgrade_starts_new_console_as_desktop_user(self):
        commands = self.run_session("start")
        self.assertEqual(commands[-2], ["/usr/lib/robotending-manager/configure-database", "operator"])
        self.assertEqual(commands[-1][-2:], ["restart", "robotending-manager.service"])

    def test_logged_out_user_is_not_started_by_root_installer(self):
        commands = self.run_session("start", active=False)
        self.assertFalse(any("restart" in command for command in commands))

    def test_upgrade_stop_targets_only_managed_console(self):
        commands = self.run_session("stop")
        self.assertEqual(commands[-1][-2:], ["stop", "robotending-manager.service"])
        self.assertFalse(any("restart" in command for command in commands))

    def test_failed_service_start_is_reported_to_installer(self):
        with patch.object(Path, "is_dir", return_value=True), \
             patch.object(Path, "glob", return_value=[Path("/run/user/1000/bus")]), \
             patch.object(sessions.pwd, "getpwuid", return_value=SimpleNamespace(pw_name="operator")), \
             patch.object(subprocess, "run", side_effect=[SimpleNamespace(returncode=0),
                 SimpleNamespace(returncode=0), SimpleNamespace(returncode=0), subprocess.CalledProcessError(1, "restart")]):
            with self.assertRaises(subprocess.CalledProcessError):
                sessions.main("start")


class DisplayPreferencesTest(unittest.TestCase):
    def test_gnome_settings_are_applied_without_modifying_real_desktop(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            log = root / "commands"
            fake = root / "gsettings"
            fake.write_text("#!/bin/sh\n"
                "if [ \"$1\" = list-schemas ]; then\n"
                "  printf '%s\\n' org.gnome.desktop.session org.gnome.settings-daemon.plugins.power\n"
                "else\n  printf '%s\\n' \"$*\" >> \"$SETTINGS_LOG\"\nfi\n")
            fake.chmod(0o755)
            subprocess.run(["bash", str(DESKTOP / "configure-display")], check=True,
                env={**os.environ, "PATH": directory + os.pathsep + os.defpath, "SETTINGS_LOG": str(log)})
            self.assertEqual(log.read_text().splitlines(), [
                "set org.gnome.desktop.session idle-delay 0",
                "set org.gnome.settings-daemon.plugins.power sleep-inactive-ac-type nothing",
                "set org.gnome.settings-daemon.plugins.power sleep-inactive-battery-type nothing",
            ])


if __name__ == "__main__":
    unittest.main()
