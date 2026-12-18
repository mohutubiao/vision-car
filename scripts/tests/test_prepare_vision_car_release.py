import importlib.util
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch


spec = importlib.util.spec_from_file_location(
    "prepare_vision_car_release",
    Path(__file__).resolve().parents[1] / "prepare_vision_car_release.py",
)
release = importlib.util.module_from_spec(spec)
spec.loader.exec_module(release)


class ReleaseInputTests(unittest.TestCase):
    def collect(self, root, tracked):
        with patch.object(release, "ROOT", root), \
                patch.object(release, "EXTRA_FILES", ()), \
                patch.object(release, "EXTRA_DIRS", ()), \
                patch.object(release.subprocess, "check_output",
                             return_value="\0".join(tracked).encode("utf-8")):
            return release.release_paths()

    def test_excludes_credentials_workflows_and_other_local_boards(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root / "LICENSE").write_text("license", encoding="utf-8")
            result = self.collect(root, [
                "LICENSE", ".env.local", "main/web_server/certs/prvtkey.pem",
                "main/boards/s3-robot-v2/wy_private_config.h",
                ".github/workflows/build.yml", "main/boards/zhengchen-toy/config.json",
                "main/boards/s3-robot/config.json", "old.elf", "capture.log",
            ])
            self.assertEqual(result, [Path("LICENSE")])

    def test_missing_source_fails_instead_of_producing_incomplete_package(self):
        with tempfile.TemporaryDirectory() as temp:
            with self.assertRaises(FileNotFoundError):
                self.collect(Path(temp), ["missing.cc"])

    def test_key_content_is_rejected_even_with_source_extension(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root / "unsafe.cc").write_bytes(b"-----BEGIN PRIVATE KEY-----\ntest-only\n")
            with self.assertRaises(ValueError):
                self.collect(root, ["unsafe.cc"])

    def test_inputs_are_sorted_and_deduplicated(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            for name in ("a.cc", "b.cc"):
                (root / name).write_text("// source", encoding="utf-8")
            self.assertEqual(self.collect(root, ["b.cc", "a.cc", "b.cc"]),
                             [Path("a.cc"), Path("b.cc")])


if __name__ == "__main__":
    unittest.main()
