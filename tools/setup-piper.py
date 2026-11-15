#!/usr/bin/env python3
"""Populate the configured voice-model directory with the reviewed Piper voice."""

import hashlib
import json
import shutil
import subprocess
import tempfile
from pathlib import Path
from urllib.request import urlopen

ROOT = Path(__file__).resolve().parents[1]
SOURCE = (
    "https://huggingface.co/rhasspy/piper-voices/resolve/v1.0.0/"
    "en/en_GB/southern_english_female/low/"
)


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def install_voice(directory):
    directory.mkdir(parents=True, exist_ok=True)
    for line in (ROOT / "docker/tts/model.sha256").read_text().splitlines():
        expected, filename = line.split()
        target = directory / filename
        if target.is_file() and digest(target) == expected:
            continue
        with tempfile.TemporaryDirectory(dir=directory) as staging_dir:
            staged = Path(staging_dir) / filename
            with urlopen(SOURCE + filename, timeout=60) as response, staged.open("wb") as output:
                shutil.copyfileobj(response, output)
            actual = digest(staged)
            if actual != expected:
                raise ValueError(f"{filename} checksum mismatch: expected {expected}, got {actual}")
            staged.replace(target)


def main():
    config = json.loads(
        subprocess.check_output(
            ["docker", "compose", "--profile", "local-voice", "config", "--format", "json"],
            cwd=ROOT,
            text=True,
        )
    )
    mounts = config["services"]["tts"]["volumes"]
    directory = Path(next(v["source"] for v in mounts if v["target"] == "/models"))
    install_voice(directory)
    print(f"Verified Piper model at {directory}")


if __name__ == "__main__":
    main()
