import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from robotending_core.arm.zero_offsets import JointZeroOffsets
from robotending_core.station_paths import calibration_directory, state_directory
from robotending_core.vision import target_tag


class StationPathTest(unittest.TestCase):
    def test_installed_launchers_do_not_receive_machine_settings(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            launchers = root / "share/robotending/launchers"
            launchers.mkdir(parents=True)
            (launchers.parent / "package.xml").write_text("<package/>")
            with patch.dict(os.environ, {
                "ROBOTENDING_LEGACY_WORKSPACE": str(launchers),
                "XDG_STATE_HOME": str(root / "state"),
            }, clear=True):
                self.assertEqual(state_directory(), root / "state/robotending")
                self.assertEqual(calibration_directory(), root / "state/robotending/config")

    def test_existing_station_uses_the_original_calibration_and_target(self):
        with TemporaryDirectory() as directory:
            old = Path(directory) / "rebotarm_ros2_mvp"
            old.mkdir()
            with patch.dict(os.environ, {"ROBOTENDING_LEGACY_WORKSPACE": str(old)}, clear=True):
                self.assertEqual(state_directory(), old)
                self.assertEqual(calibration_directory(), old.parent / "rebot-arm-control/config")
                path = old / "target-tag.json"
                path.write_text('{"family":"36h11","target_id":12}')
                with patch.object(target_tag, "TARGET_FILE", path):
                    self.assertEqual(target_tag.load_target(target_tag.TargetTag()), target_tag.TargetTag("36h11", 12))

    def test_new_state_and_separate_camera_directory(self):
        with TemporaryDirectory() as directory:
            state = Path(directory) / "station"
            camera = Path(directory) / "camera"
            with patch.dict(os.environ, {"ROBOTENDING_STATE_DIR": str(state)}, clear=True):
                self.assertEqual(calibration_directory(), state / "config")
                with patch.dict(os.environ, {"ROBOTENDING_CALIBRATION_DIR": str(camera)}):
                    self.assertEqual(calibration_directory(), camera)
                zeros = state_directory() / "real-arm-zero-offsets.json"
                saved = JointZeroOffsets(zeros, ["joint1"])
                saved.calibrate([0.03], [0])
                self.assertEqual(JointZeroOffsets(zeros, ["joint1"]).current, (0.03,))
                target = target_tag.TargetTag("25h9", 4)
                with patch.object(target_tag, "TARGET_FILE", state / "targets/target-tag.json"):
                    target_tag.save_target(target)
                    self.assertEqual(target_tag.load_target(target_tag.TargetTag()), target)
