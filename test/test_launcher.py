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
    assert "imu_params_file:=/config/drive/imu.yaml" in result
    assert "use_saved_map:=true" in result
    for value in ("--show-args", "voice_params_file:=/bad", "drive_params_file:=/bad"):
        with pytest.raises(ValueError):
            launcher().launch_arguments({"ROS_LAUNCH_ARGS": value})


def test_bench_forces_simulation_and_disables_robot_peripherals():
    result = launcher().launch_arguments({"ROBOT_MODE": "bench"})
    for argument in (
        "hardware_backend:=sim",
        "enable_camera:=false",
        "enable_imu:=false",
        "enable_lidar:=false",
        "enable_mapping:=false",
        "enable_navigation:=false",
        "enable_joystick:=false",
        "vision_enabled:=false",
    ):
        assert argument in result
    camera = launcher().launch_arguments({"ROBOT_MODE": "bench", "BENCH_CAMERA_ENABLED": "true"})
    assert {
        "enable_camera:=true",
        "vision_enabled:=true",
        "enable_robot_io:=false",
    } <= set(camera)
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


def test_drive_uses_real_wheels_and_camera_without_navigation():
    from ros2launch.api.api import parse_launch_arguments

    env = {"ROBOT_MODE": "drive"}
    args = dict(parse_launch_arguments(launcher().launch_arguments(env)[4:]))
    assert args["hardware_backend"] == "mcu"
    for key in (
        "enable_robot_io",
        "enable_joystick",
        "enable_camera",
        "vision_enabled",
    ):
        assert args[key] == "true"
    for key in ("enable_lidar", "enable_mapping", "enable_navigation", "enable_imu"):
        assert args[key] == "false"
    with pytest.raises(ValueError):
        launcher().launch_arguments(dict(env, ROS_LAUNCH_ARGS="enable_navigation:=true"))


def test_drive_closes_voice_gate(monkeypatch):
    import runpy
    from unittest.mock import patch

    from ament_index_python.packages import get_package_share_directory
    from launch import LaunchContext

    monkeypatch.setenv("ROBOT_MODE", "drive")
    path = Path(get_package_share_directory("senses")) / "launch/senses.launch.py"
    with patch("launch_ros.actions.Node") as node:
        runpy.run_path(str(path))["generate_launch_description"]()
    voice = next(
        call.kwargs
        for call in node.call_args_list
        if call.kwargs.get("executable") == "voice_agent"
    )
    context = LaunchContext()
    context.launch_configurations["enable_robot_io"] = "true"
    assert voice["parameters"][-1]["enable_robot_io"].evaluate(context) is False


def test_imu_preview_is_standalone_and_fixed():
    env = {"ROBOT_MODE": "imu", "FOXGLOVE_PORT": "9999"}
    assert launcher().launch_arguments(env) == [
        "ros2",
        "launch",
        "bringup",
        "imu.launch.py",
        "imu_params_file:=/config/drive/imu.yaml",
        "foxglove_port:=9999",
    ]
    with pytest.raises(ValueError):
        launcher().launch_arguments(dict(env, ROS_LAUNCH_ARGS="enable_robot_io:=true"))
