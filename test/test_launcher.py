"""Launcher selection and readiness must fail before starting ROS."""

import importlib.util
from pathlib import Path

import pytest


def launcher():
    spec = importlib.util.spec_from_file_location(
        "robot_start", Path(__file__).resolve().parents[1] / "docker/ros/robot-start.py"
    )
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


def test_launch_arguments_preserve_mapping_and_audio_override():
    result = launcher().launch_arguments(
        {
            "AUDIO_INPUT_NAME": "USB Microphone",
            "ROS_LAUNCH_ARGS": "use_saved_map:=true enable_navigation:=true",
        }
    )
    assert "audio_device_name:=USB Microphone" in result
    assert "use_saved_map:=true" in result
    for value in ("--show-args", "voice_params_file:=/bad", "drive_params_file:=/bad"):
        with pytest.raises(ValueError):
            launcher().launch_arguments({"ROS_LAUNCH_ARGS": value})


def test_bench_forces_simulation_and_disables_robot_peripherals():
    result = launcher().launch_arguments({"ROBOT_MODE": "bench"})
    for argument in (
        "hardware_backend:=sim",
        "enable_camera:=false",
        "enable_lidar:=false",
        "enable_mapping:=false",
        "enable_navigation:=false",
        "enable_joystick:=false",
        "vision_enabled:=false",
    ):
        assert argument in result
    camera = launcher().launch_arguments({"ROBOT_MODE": "bench", "BENCH_CAMERA_ENABLED": "true"})
    assert {"enable_camera:=true", "vision_enabled:=true", "enable_robot_io:=false"} <= set(camera)
    with pytest.raises(ValueError):
        launcher().launch_arguments(
            {"ROBOT_MODE": "bench", "ROS_LAUNCH_ARGS": "hardware_backend:=mcu"}
        )


def test_empty_optional_values_use_launch_defaults_and_real_ros_parser_accepts_args():
    from ros2launch.api.api import parse_launch_arguments

    args = launcher().launch_arguments({"ROBOT_MODE": "bench", "AUDIO_OUTPUT_NAME": ""})
    assert "audio_output_device_name:=" not in args
    assert all(arg.partition(":=")[2] for arg in args[4:])
    parsed = dict(parse_launch_arguments(args[4:]))
    assert parsed["hardware_backend"] == "sim"
    selected = launcher().launch_arguments({"AUDIO_OUTPUT_NAME": "USB Speaker"})
    assert dict(parse_launch_arguments(selected[4:]))["audio_output_device_name"] == "USB Speaker"
