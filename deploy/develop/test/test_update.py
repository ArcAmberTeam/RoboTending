from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import update


class StationPackageTest(unittest.TestCase):
    sha = "a" * 40

    def test_already_installed_revision_needs_no_release(self):
        with patch.object(update, "branch_head", return_value=self.sha), \
             patch.object(update, "installed", return_value=("1", self.sha)), \
             patch.object(update, "assets_for") as assets:
            update.main()
            assets.assert_not_called()

    def test_superseded_revision_does_not_install(self):
        with patch.object(update, "branch_head", side_effect=[self.sha, "b" * 40]), \
             patch.object(update, "installed", return_value=None), \
             patch.object(update, "assets_for", return_value=[{}, {}]), \
             patch.object(update, "download"), patch.object(update, "verify", return_value="1"), \
             patch.object(subprocess, "run") as command:
            update.main()
            command.assert_not_called()

    def test_invalid_signature_rejected_before_reading_package_metadata(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            deb, signature = root / "package.deb", root / "package.sig"
            deb.write_bytes(b"untrusted content")
            signature.write_bytes(b"invalid signature")
            with self.assertRaises(subprocess.CalledProcessError) as failure:
                update.verify(deb, signature, self.sha)
            self.assertEqual(failure.exception.cmd[0], "openssl")

    def test_signed_release_for_another_commit_rejected(self):
        with patch.object(subprocess, "run"), \
             patch.object(subprocess, "check_output", side_effect=[update.PACKAGE, "amd64", "b" * 40]):
            with self.assertRaisesRegex(ValueError, "commit"):
                update.verify("package.deb", "package.sig", self.sha)


if __name__ == "__main__":
    unittest.main()
