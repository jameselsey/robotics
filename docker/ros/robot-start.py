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
        # Read filter settings from the same read-only mount as the preview.
        "imu_params_file": "/config/drive/imu.yaml",
        "drive_params_file": "/config/drive/drive_controller.yaml",
        "voice_params_file": "/config/senses/voice_agent.yaml",
        "audio_device_name": environ.get("AUDIO_INPUT_NAME", "Brio"),
        "audio_output_device_name": environ.get("AUDIO_OUTPUT_NAME", ""),
        "foxglove_port": environ.get("FOXGLOVE_PORT", "8765"),
        "oww_host": environ.get("OWW_HOST", "127.0.0.1"),
        "oww_port": environ.get("OWW_PORT", "10400"),
        "saved_map_file": environ.get("ROBOT_MAP_FILE", "/maps/house.yaml"),
    }
    extra = shlex.split(environ.get("ROS_LAUNCH_ARGS", ""))
    if any(":=" not in arg or arg.startswith("-") for arg in extra):
        raise ValueError("ROS_LAUNCH_ARGS must contain launch name:=value assignments")
    if any(
        arg.startswith(("drive_params_file:=", "voice_params_file:=", "imu_params_file:="))
        for arg in extra
    ):
        raise ValueError("Select configuration through Compose; do not override safety selections")
    mode = environ.get("ROBOT_MODE", "robot")
    if mode == "imu":
        if extra:
            raise ValueError("IMU preview arguments are fixed")
        return [
            "ros2",
            "launch",
            "bringup",
            "imu.launch.py",
            "imu_params_file:=/config/drive/imu.yaml",
            f"foxglove_port:={defaults['foxglove_port']}",
        ]
    if mode in {"bench", "drive"}:
        drive = mode == "drive"
        if extra:
            raise ValueError("Bench and drive arguments are fixed; use .env for audio selection")
        bench_camera = "true" if drive else environ.get("BENCH_CAMERA_ENABLED", "false")
        if bench_camera not in {"true", "false"}:
            raise ValueError("BENCH_CAMERA_ENABLED must be true or false")
        args += [
            "hardware_backend:=mcu" if drive else "hardware_backend:=sim",
            "enable_robot_io:=true" if drive else "enable_robot_io:=false",
            "enable_joystick:=true" if drive else "enable_joystick:=false",
            # Keep bench and drive commissioning independent of IMU hardware.
            "enable_imu:=false",
            "enable_mapping:=false",
            "enable_navigation:=false",
            f"enable_camera:={bench_camera}",
            "enable_lidar:=false",
            f"vision_enabled:={bench_camera}",
        ]
    return args + [f"{key}:={value}" for key, value in defaults.items() if value != ""] + extra


def check_mcu(transport):
    from drive_controller.mcu_backend import Snapshot

    state = Snapshot.parse(transport.call("robot_state"))
    if state.enabled or state.fault:
        raise RuntimeError("MCU outputs active or firmware fault; inspect before launching")
    return state


def main():
    args = launch_arguments(os.environ)
    # Robot and bench modes mount this same persistent state directory.
    lock = open(Path(os.environ.get("ROS_HOME", "/state/ros")) / "robot-launch.lock", "a")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        sys.exit("Another robot launch owns the shared runtime lock")
    mode = os.environ.get("ROBOT_MODE", "robot")
    if mode not in {"robot", "bench", "drive", "imu"}:
        sys.exit(f"Unsupported ROBOT_MODE: {mode}")
    if mode in {"robot", "drive", "imu"}:
        from drive_controller.mcu_backend import RouterTransport

        transport = RouterTransport()
        try:
            state = check_mcu(transport)
            if mode == "imu" and state.session:
                sys.exit("IMU preview requires an idle MCU with no drive session")
        finally:
            transport.close()
    if mode in {"bench", "drive"}:
        warm = runpy.run_path(str(Path(__file__).with_name("warm-models.py")))["warm"]
        os.environ["LOCAL_ASR_SESSION_ID"] = warm(os.environ, retain_asr=True)
    # Keep the lock through exec and for the complete foreground ROS launch lifetime.
    os.set_inheritable(lock.fileno(), True)
    os.execvp(args[0], args)


if __name__ == "__main__":
    main()
