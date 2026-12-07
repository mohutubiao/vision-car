"""Compile and run real MusicSpectrum logic against an independent host DFT."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


class MusicSpectrumHostTest(unittest.TestCase):
    def test_spectrum_behavior(self):
        compiler = os.environ.get("MUSIC_SPECTRUM_CXX") or shutil.which("g++") or shutil.which("clang++")
        if not compiler:
            self.skipTest("No host C++ compiler; set MUSIC_SPECTRUM_CXX to a host g++/clang++")
        root = Path(__file__).resolve().parents[2]
        with tempfile.TemporaryDirectory(prefix="music-spectrum-host-") as temp:
            binary = Path(temp) / ("spectrum.exe" if os.name == "nt" else "spectrum")
            subprocess.run([
                compiler, "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pthread",
                "-I", str(root / "scripts/tests/music_spectrum_host"),
                "-I", str(root / "main/audio"),
                str(root / "scripts/tests/test_music_spectrum.cc"),
                str(root / "main/audio/music_spectrum.cc"), "-o", str(binary),
            ], cwd=temp, check=True)
            subprocess.run([str(binary)], cwd=temp, check=True)


if __name__ == "__main__":
    unittest.main(verbosity=2)
