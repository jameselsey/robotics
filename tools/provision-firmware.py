#!/usr/bin/env python3
"""Verify a pinned VENTUNO build; upload only with explicit disconnected-hardware flags."""

import argparse
import fcntl
import hashlib
import json
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SKETCH = ROOT / "firmware/robot_io/sketch"


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def artifacts(work):
    props = dict(
        line.split("=", 1)
        for line in (work / "properties.txt").read_text().splitlines()
        if "=" in line
    )
    if (
        props.get("build.variant") != "arduino_ventuno_q_stm32h5f5xx"
        or props.get("version") != "1.0.0"
        or props.get("build.boot_mode") != "immediate"
        or props.get("build.fqbn") != "arduino:zephyr:ventunoq:wait_linux_boot=no"
    ):
        raise ValueError("Expected VENTUNO core 1.0.0 and immediate startup build")
    core = Path(props["runtime.platform.path"])
    paths = {
        "loader": Path(props["upload.artifacts.loader"]),
        "sketch": Path(props["upload.artifacts.sketch"]),
        "recipe": core / "variants" / props["build.variant"] / "flash_sketch.cfg",
        "uploader": Path(props["runtime.tools.remoteocd.path"]) / "remoteocd",
    }
    if paths["sketch"].resolve().parent != (work / "output").resolve():
        raise ValueError("Sketch artifact is outside the selected build output")
    return props, paths


def build_record(work):
    props, paths = artifacts(work)
    return {
        "fqbn": props["build.fqbn"],
        "sources": {
            str(p.relative_to(ROOT)): digest(p) for p in sorted(SKETCH.glob("*")) if p.is_file()
        },
        "artifacts": {key: {"path": str(p), "sha256": digest(p)} for key, p in paths.items()},
    }


def verify_build(work):
    record = json.loads((work / "manifest.json").read_text())
    if record != build_record(work):
        raise ValueError("Firmware source/artifacts changed; run bash tools/build-firmware.sh")
    _, paths = artifacts(work)
    return [
        str(paths["uploader"]),
        "upload",
        "-f",
        str(paths["recipe"]),
        str(paths["loader"]),
        str(paths["sketch"]),
    ]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build-dir", type=Path, default=ROOT / "runtime/firmware-build")
    parser.add_argument("--record-build", action="store_true")
    parser.add_argument("--upload", action="store_true")
    parser.add_argument("--disconnected-hardware", action="store_true")
    args = parser.parse_args()
    work = args.build_dir.resolve()
    if args.record_build:
        if args.upload:
            parser.error("Recording a build and uploading are separate operations")
        (work / "manifest.json").write_text(json.dumps(build_record(work), indent=2) + "\n")
        print("Recorded source and artifact hashes for VENTUNO core 1.0.0.")
        return
    identity = Path("/sys/firmware/devicetree/base/compatible").read_bytes().split(b"\0")[0]
    if identity != b"arduino,monza":
        raise ValueError("Provisioning requires the actual VENTUNO Q board")
    command = verify_build(work)
    if not args.upload:
        print("Verified VENTUNO build; upload is disabled. Recipe command:")
        print("\n".join(command))
        return
    if not args.disconnected_hardware:
        parser.error(
            "Upload requires --disconnected-hardware (no motors/encoders/LED loads connected)"
        )
    # Match the foreground launcher's shared lock; never stop an active launch.
    with (ROOT / "runtime/state/ros/robot-launch.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        for service in ("ros", "ros-nova", "ros-bench"):
            running = subprocess.check_output(
                ["docker", "ps", "-q", "--filter", f"label=com.docker.compose.service={service}"],
                text=True,
            ).strip()
            if running:
                raise RuntimeError(
                    f"Running {service} container; stop it from your own terminal before provisioning"
                )
        default = subprocess.check_output(
            ["arduino-app-cli", "properties", "get", "default"], text=True
        ).strip()
        if default != "No default app set":
            raise RuntimeError(
                "An Arduino default App may replace robot firmware at boot; review it first"
            )
        print(
            "Provisioning VENTUNO loader/sketch using the pinned Arduino local recipe.", flush=True
        )
        subprocess.run(command, check=True, timeout=120)
        subprocess.run(
            [
                "docker",
                "run",
                "--rm",
                "--network",
                "none",
                "-v",
                "/var/run/arduino-router.sock:/var/run/arduino-router.sock",
                "-v",
                f"{ROOT / 'tools/check-mcu.py'}:/check-mcu.py:ro",
                "--entrypoint",
                "/opt/robot/bin/entrypoint.sh",
                "robotics-ros:jazzy",
                "python",
                "/check-mcu.py",
                "--wait-seconds",
                "30",
                "--require-idle",
            ],
            check=True,
            timeout=40,
        )
        print(
            "Provisioning passed: protocol-1 status, no fault, no active session or enabled outputs."
        )


if __name__ == "__main__":
    main()
