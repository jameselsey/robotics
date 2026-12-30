#!/usr/bin/env python3
"""Read-only deployment checks using Compose's resolved paths and environment."""

import argparse
import hashlib
import json
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def check(mode, inference="external"):
    external = mode == "robot" and inference == "external"
    drive = mode == "drive"
    camera_preview = mode == "bench-camera"
    if camera_preview or drive:
        mode = "bench"
    args = ["docker", "compose", "-f", str(ROOT / "docker-compose.yml")]
    if mode == "robot":
        args += ["-f", str(ROOT / "compose.hardware.yaml")]
        if external:
            args += ["-f", str(ROOT / "compose.external-voice.yaml")]
    if mode == "bench":
        if not drive:
            args += ["-f", str(ROOT / "compose.bench.yaml")]
        if drive:
            args += ["-f", str(ROOT / "compose.drive.yaml")]
        elif camera_preview:
            args += ["-f", str(ROOT / "compose.bench-camera.yaml")]
    profile = "drive" if drive else "bench" if mode == "bench" else "*"
    args += ["--profile", profile, "config", "--format", "json"]
    config = json.loads(subprocess.check_output(args, cwd=ROOT, text=True))
    errors = []
    for name, service in config["services"].items():
        for mount in service.get("tmpfs", []):
            if not mount.startswith("/"):
                errors.append(
                    f"{name}: invalid tmpfs mount {mount!r}; quote comma-containing YAML mount strings"
                )
    if mode == "build":
        available = shutil.disk_usage(ROOT).free
        print(
            f"Free disk: {available / 2**30:.1f} GiB; allow at least 8 GiB for an uncached build."
        )
        return errors
    shared = mode == "bench" or external
    selected = ["openwakeword", "tts"]
    if not shared:
        selected.extend(["speech", "geniex"])
    if mode in {"robot", "bench"}:
        service_name = {"robot": "ros", "bench": "ros-drive" if drive else "ros-bench"}[mode]
        selected.append(service_name)
    for name in selected:
        service = config["services"][name]
        for volume in service.get("volumes", []):
            if volume["type"] == "bind" and not Path(volume["source"]).exists():
                errors.append(f"{name}: missing {volume['source']}")
        for device in service.get("devices", []):
            source = device.split(":", 1)[0] if isinstance(device, str) else device["source"]
            if not Path(source).exists():
                errors.append(f"{name}: missing device {source}")
    wake_mounts = config["services"]["openwakeword"].get("volumes", [])
    custom = next((Path(v["source"]) for v in wake_mounts if v["target"] == "/custom"), None)
    if custom is not None and not list(custom.glob("*.tflite")):
        errors.append(f"Wake-word TFLite models missing under {custom}; run make prepare")
    tts_mounts = config["services"]["tts"]["volumes"]
    tts_source = Path(next(v["source"] for v in tts_mounts if v["target"] == "/models"))
    for line in (ROOT / "docker/tts/model.sha256").read_text().splitlines():
        expected, filename = line.split()
        model_file = tts_source / filename
        if not model_file.is_file():
            errors.append(f"tts: missing {model_file}; run make setup-tts")
            continue
        with model_file.open("rb") as stream:
            actual = hashlib.file_digest(stream, "sha256").hexdigest()
        if actual != expected:
            errors.append(f"tts: checksum mismatch for {model_file}; run make setup-tts")

    if not shared:
        speech_mounts = config["services"]["speech"]["volumes"]
        source = Path(
            next(v["source"] for v in speech_mounts if v["target"] == "/mnt/work/models/asr")
        )
        if not list(source.glob("**/*.bin")):
            errors.append(f"speech: model binaries missing under {source}; run make setup-models")
        if list(source.glob("**/.download")):
            errors.append(f"speech: incomplete model download under {source}")
        mounts = config["services"]["geniex"]["volumes"]
        runtime = Path(next(v["source"] for v in mounts if v["target"] == "/opt/geniex"))
        binary = runtime / "geniex"
        if binary.is_file():
            expected = (ROOT / "docker/inference/geniex.sha256").read_text().split()[0]
            with binary.open("rb") as stream:
                actual = hashlib.file_digest(stream, "sha256").hexdigest()
            if actual != expected:
                errors.append(
                    "GenieX binary differs from the validated runtime; review before updating the checksum"
                )
        else:
            errors.append(f"GenieX executable missing: {binary}")
        running = subprocess.check_output(["docker", "ps", "-q"], text=True).split()
        if running:
            containers = json.loads(
                subprocess.check_output(["docker", "inspect", *running], text=True)
            )
            for container in containers:
                project = (container["Config"].get("Labels") or {}).get(
                    "com.docker.compose.project"
                )
                devices = container["HostConfig"].get("Devices") or []
                if project != config["name"] and any("fastrpc" in d["PathOnHost"] for d in devices):
                    errors.append(
                        f"Accelerator already used by {container['Name'].lstrip('/')}; switch stacks from its own terminal"
                    )
    if mode == "robot":
        print("Runtime startup will require the robot MCU firmware and exclusive launch lock.")
    if shared:
        import urllib.request

        env = config["services"][service_name]["environment"]
        endpoints = [
            ("SPEECH_URL", "/audio-analytics/v1/api/health"),
            ("GENIEX_BASE_URL", "/models"),
        ]
        # Default Piper is a Compose dependency that has not necessarily started yet.
        if env.get("BENCH_TTS_URL"):
            endpoints.append(("TTS_URL", "/audio-analytics/v1/api/health"))
        for key, suffix in endpoints:
            url = env[key].rstrip("/") + suffix
            try:
                with urllib.request.urlopen(url, timeout=3) as response:
                    if external and key == "GENIEX_BASE_URL":
                        models = json.load(response)["data"]
                        model = env["GENIEX_MODEL"]
                        if not any(
                            item["id"] == model or item["id"].startswith(model + ":")
                            for item in models
                        ):
                            errors.append(f"GenieX does not list configured model {model}")
                    else:
                        response.read(1024)
            except Exception as exc:
                errors.append(f"External inference unavailable at {url}: {exc}")
    return errors


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--mode",
        choices=("build", "local", "robot", "bench", "bench-camera", "drive"),
        default="build",
    )
    parser.add_argument("--inference", choices=("external", "managed"), default="external")
    options = parser.parse_args()
    failures = check(options.mode, options.inference)
    for failure in failures:
        print(failure, file=sys.stderr)
    if failures:
        sys.exit(1)
    print("Preflight passed; API liveness still does not establish model readiness.")
