"""Export a source-only vision-car snapshot without local credentials or debug files."""

import argparse
import hashlib
from pathlib import Path
import re
import shutil
import subprocess
import zipfile


ROOT = Path(__file__).resolve().parents[1]
EXTRA_FILES = (
    "_gen_gzip.py", "dependencies.lock",
    "docs/roboeyes-emotion.md", "docs/s3-robot-v2-wiring.md", "docs/video-control.md",
    "main/audio/music_spectrum.cc", "main/audio/music_spectrum.h",
    "main/audio/pinyin_table.h", "main/audio/wake_word_models.cc", "main/audio/wake_word_models.h",
    "main/display/boot_frames.h", "main/display/clock_bitmaps.h",
    "main/display/car_oled_display.cc", "main/display/car_oled_display.h",
    "main/display/roboeyes_adapter.cc", "main/display/roboeyes_adapter.h",
    "main/protocols/bounded_tls_write.cc", "main/protocols/bounded_tls_write.h",
    "scripts/gen_oled_assets.py", "scripts/gen_pinyin_table.py",
    "scripts/generate_web_cert.py", "scripts/prepare_vision_car_release.py",
)
EXTRA_DIRS = (
    "main/boards/s3-robot-v2", "main/web_server", "main/third_party/roboeyes",
    "scripts/tests",
)
EXCLUDED_DIRS = {".git", ".github", ".claude", ".cache", "__pycache__", "certs",
                 "zhengchen-toy", "s3-robot"}
EXCLUDED_SUFFIXES = {".pem", ".key", ".log", ".err", ".pyc", ".elf", ".bin", ".bak"}
PRIVATE_KEY = re.compile(rb"(?m)^-----BEGIN (?:RSA |EC |OPENSSH |ENCRYPTED )?PRIVATE KEY-----")


def release_paths():
    tracked = subprocess.check_output(
        ["git", "-C", str(ROOT), "ls-files", "-z"],
    ).decode("utf-8").split("\0")
    names = {name for name in tracked if name and name != "SOURCE_MANIFEST.sha256"}
    names.update(EXTRA_FILES)
    for directory in EXTRA_DIRS:
        names.update(path.relative_to(ROOT).as_posix()
                     for path in (ROOT / directory).rglob("*") if path.is_file())
    result = []
    for name in sorted(names):
        relative = Path(name)
        if any(part in EXCLUDED_DIRS for part in relative.parts):
            continue
        if relative.parts[:2] == ("main", "boards") and (
            len(relative.parts) < 3 or relative.parts[2] not in {"common", "s3-robot-v2"}
        ):
            continue
        if relative.name == "wy_private_config.h":
            continue
        if relative.suffix.lower() in EXCLUDED_SUFFIXES or relative.name.startswith(".env"):
            continue
        source = ROOT / relative
        if not source.exists():
            raise FileNotFoundError(f"Missing release input: {name}")
        if source.is_symlink() or not source.is_file():
            raise ValueError(f"Release input is not a regular file: {name}")
        if PRIVATE_KEY.search(source.read_bytes()):
            raise ValueError(f"Private key detected in release input: {name}")
        result.append(relative)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True,
                        help="New directory for the source snapshot; must not exist")
    args = parser.parse_args()
    output = args.output.resolve()
    archive = output.with_suffix(".zip")
    if output.exists() or archive.exists():
        parser.error("Output directory or archive already exists; choose a new path")
    paths = release_paths()
    output.mkdir(parents=True)
    manifest = []
    for relative in paths:
        destination = output / relative
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(ROOT / relative, destination)
        digest = hashlib.sha256(destination.read_bytes()).hexdigest()
        manifest.append(f"{digest}  {relative.as_posix()}")
    (output / "SOURCE_MANIFEST.sha256").write_text("\n".join(manifest) + "\n", encoding="utf-8")
    with zipfile.ZipFile(archive, "w", compression=zipfile.ZIP_DEFLATED) as bundle:
        for relative in paths + [Path("SOURCE_MANIFEST.sha256")]:
            bundle.write(output / relative, f"vision-car/{relative.as_posix()}")
    print(f"Exported {len(paths)} source files to {output}")
    print(f"Source archive: {archive}")
    print("No credentials, Git history, GitHub workflows or firmware binaries included.")
    print("Validate this snapshot before publishing; this command does not upload it.")


if __name__ == "__main__":
    main()
