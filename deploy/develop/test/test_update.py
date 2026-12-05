from pathlib import Path
from tempfile import TemporaryDirectory
import subprocess
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from update import git, synchronize


class DesktopDeploymentTest(unittest.TestCase):
    def setUp(self):
        temporary = TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        root = Path(temporary.name)
        self.origin = root / "upstream"
        self.origin.mkdir()
        git(self.origin, "init", "--quiet", "-b", "develop")
        git(self.origin, "config", "user.name", "Deployment test")
        git(self.origin, "config", "user.email", "test@example.invalid")
        self.target = root / "Desktop/RoboTending"
        self.initial = self.commit("first")

    def commit(self, text):
        (self.origin / "README.md").write_text(text)
        git(self.origin, "add", ".")
        git(self.origin, "commit", "--quiet", "-m", text)
        return git(self.origin, "rev-parse", "HEAD")

    def deploy(self, sha):
        return synchronize(self.target, sha, str(self.origin))

    def test_waits_for_verified_head_and_preserves_local_files(self):
        self.assertTrue(self.deploy(self.initial))
        (self.target / "calibration.json").write_text("local state")
        intermediate = self.commit("second")
        latest = self.commit("third")
        self.assertFalse(self.deploy(intermediate))
        self.assertEqual(git(self.target, "rev-parse", "HEAD"), self.initial)
        self.assertTrue(self.deploy(latest))
        self.assertTrue(self.deploy(latest))
        self.assertEqual((self.target / "calibration.json").read_text(), "local state")

    def test_existing_files_and_local_edits(self):
        self.target.mkdir(parents=True)
        (self.target / "notes").touch()
        with self.assertRaises(ValueError):
            self.deploy(self.initial)
        (self.target / "notes").unlink()
        self.assertTrue(self.deploy(self.initial))
        (self.target / "README.md").write_text("station edit")
        with self.assertRaises(ValueError):
            self.deploy(self.commit("second"))
        self.assertEqual((self.target / "README.md").read_text(), "station edit")

    def test_locally_ignored_file_is_preserved_on_collision(self):
        self.assertTrue(self.deploy(self.initial))
        (self.target / ".git/info/exclude").write_text("station.ini\n")
        (self.target / "station.ini").write_text("station")
        (self.origin / "station.ini").write_text("versioned")
        with self.assertRaises(subprocess.CalledProcessError):
            self.deploy(self.commit("new config"))
        self.assertEqual((self.target / "station.ini").read_text(), "station")
