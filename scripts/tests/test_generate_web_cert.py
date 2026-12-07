import importlib.util
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch


ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location(
    "generate_web_cert", ROOT / "scripts/generate_web_cert.py"
)
cert_tool = importlib.util.module_from_spec(spec)
spec.loader.exec_module(cert_tool)


class WebCertificateTests(unittest.TestCase):
    def invoke(self, target, *args):
        with patch.object(sys, "argv", ["generate_web_cert.py", "--output-dir", str(target), *args]):
            cert_tool.main()

    def test_existing_credentials_are_not_overwritten(self):
        with tempfile.TemporaryDirectory() as temp:
            target = Path(temp)
            for name in ("servercert.pem", "prvtkey.pem"):
                (target / name).write_bytes(b"existing")
            with patch.object(cert_tool.subprocess, "run") as run:
                self.invoke(target)
                run.assert_not_called()
            self.assertEqual((target / "prvtkey.pem").read_bytes(), b"existing")

    def test_incomplete_pair_is_rejected(self):
        with tempfile.TemporaryDirectory() as temp:
            target = Path(temp)
            (target / "prvtkey.pem").write_bytes(b"existing")
            with self.assertRaises(SystemExit):
                self.invoke(target)
            self.assertEqual((target / "prvtkey.pem").read_bytes(), b"existing")
            self.assertFalse((target / "servercert.pem").exists())

    def test_generation_uses_validated_ip_and_private_output(self):
        with tempfile.TemporaryDirectory() as temp:
            target = Path(temp)

            def generate(command, **kwargs):
                self.assertIn("subjectAltName=DNS:localhost,IP:192.0.2.1", command)
                self.assertNotIn("shell", kwargs)
                Path(command[command.index("-keyout") + 1]).write_bytes(b"test-key")
                Path(command[command.index("-out") + 1]).write_bytes(b"test-cert")

            with patch.object(cert_tool.shutil, "which", return_value="openssl"), \
                    patch.object(cert_tool.subprocess, "run", side_effect=generate):
                self.invoke(target, "--ip", "192.0.2.1")
            self.assertEqual((target / "prvtkey.pem").read_bytes(), b"test-key")
            self.assertEqual((target / "servercert.pem").read_bytes(), b"test-cert")
            self.assertEqual(len(list(target.iterdir())), 2)

    def test_invalid_ip_is_rejected_before_generation(self):
        with tempfile.TemporaryDirectory() as temp:
            with patch.object(cert_tool.subprocess, "run") as run:
                with self.assertRaises(SystemExit):
                    self.invoke(Path(temp), "--ip", "not-an-ip")
                run.assert_not_called()

    def test_openssl_failure_leaves_no_credentials(self):
        with tempfile.TemporaryDirectory() as temp:
            target = Path(temp)
            with patch.object(cert_tool.shutil, "which", return_value="openssl"), \
                    patch.object(cert_tool.subprocess, "run",
                                 side_effect=subprocess.CalledProcessError(1, "openssl")):
                with self.assertRaises(subprocess.CalledProcessError):
                    self.invoke(target)
            self.assertEqual(list(target.iterdir()), [])


if __name__ == "__main__":
    unittest.main()
