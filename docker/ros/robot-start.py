#!/usr/bin/env python3
"""Hold a shared exclusive launch lock and check the installed MCU before ROS."""

import fcntl
import os
import runpy
import shlex
import sys
from pathlib import Path


def launch_arguments(environ):
    args = ["ros2", "launch", "bringup", "all.launch.py"]
    defaults = {
        "drive_params_file": "/config/drive/drive_controller.yaml",
        "voice_params_file": "/config/senses/voice_agent.yaml",
        "voice_backend": environ.get("VOICE_BACKEND", "local"),
        "audio_device_name": environ.get("AUDIO_INPUT_NAME", "Brio"),
        "audio_output_device_name": environ.get("AUDIO_OUTPUT_NAME", ""),
        "foxglove_port": environ.get("FOXGLOVE_PORT", "8765"),
        "oww_host": environ.get("OWW_HOST", "127.0.0.1"),
        "oww_port": environ.get("OWW_PORT", "10400"),
        "aws_profile": environ.get("AWS_PROFILE", "default"),
        "aws_region": environ.get("AWS_REGION", "us-east-1"),
        "saved_map_file": environ.get("ROBOT_MAP_FILE", "/maps/house.yaml"),
    }
    extra = shlex.split(environ.get("ROS_LAUNCH_ARGS", ""))
    if any(":=" not in arg or arg.startswith("-") for arg in extra):
        raise ValueError("ROS_LAUNCH_ARGS must contain launch name:=value assignments")
    if any(
        arg.startswith(("voice_backend:=", "drive_params_file:=", "voice_params_file:="))
        for arg in extra
    ):
        raise ValueError(
            "Select backend/configuration through Compose; do not override safety selections"
        )
    if environ.get("ROBOT_MODE", "robot") == "bench":
        if extra:
            raise ValueError("Bench arguments are fixed; use .env for audio selection")
        args += [
            "hardware_backend:=sim",
            "enable_robot_io:=false",
            "enable_joystick:=false",
            "enable_mapping:=false",
            "enable_navigation:=false",
            "enable_camera:=false",
            "enable_lidar:=false",
            "vision_enabled:=false",
        ]
    return args + [f"{key}:={value}" for key, value in defaults.items() if value != ""] + extra


def check_mcu(transport):
    from drive_controller.mcu_backend import Snapshot

    state = Snapshot.parse(transport.call("robot_state"))
    if state.enabled or state.fault:
        raise RuntimeError("MCU outputs active or firmware fault; inspect before launching")
    return state


def main():
    backend = os.environ.get("VOICE_BACKEND", "local")
    if backend not in {"local", "nova"}:
        sys.exit(f"Unsupported VOICE_BACKEND: {backend}")
    args = launch_arguments(os.environ)
    # Both Compose robot variants mount this same persistent state directory.
    lock = open(Path(os.environ.get("ROS_HOME", "/state/ros")) / "robot-launch.lock", "a")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        sys.exit("Another robot launch owns the shared runtime lock")
    mode = os.environ.get("ROBOT_MODE", "robot")
    if mode not in {"robot", "bench"}:
        sys.exit(f"Unsupported ROBOT_MODE: {mode}")
    if mode == "robot":
        from drive_controller.mcu_backend import RouterTransport

        transport = RouterTransport()
        try:
            check_mcu(transport)
        finally:
            transport.close()
    if mode == "bench":
        warm = runpy.run_path(str(Path(__file__).with_name("warm-models.py")))["warm"]
        os.environ["LOCAL_ASR_SESSION_ID"] = warm(os.environ, retain_asr=True)
    # Keep the lock through exec and for the complete foreground ROS launch lifetime.
    os.set_inheritable(lock.fileno(), True)
    os.execvp(args[0], args)


if __name__ == "__main__":
    main()
