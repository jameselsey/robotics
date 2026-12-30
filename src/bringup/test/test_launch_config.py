"""Evaluate launch arguments and parameters without executing any processes."""

import importlib.util
import json
import re
import xml.etree.ElementTree as ET
from pathlib import Path

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters

ROOT = Path(__file__).resolve().parents[2]


def description(package, filename):
    spec = importlib.util.spec_from_file_location(
        "launch_under_test", ROOT / package / "launch" / filename
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description()


def defaults(ld, **overrides):
    context = LaunchContext()
    context.launch_configurations.update(overrides)
    for action in ld.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    return context


def parameters(node, context):
    # Inspect normalized ROS parameters; never call Node.execute().
    return evaluate_parameters(context, node._Node__parameters)


def test_mapping_and_localization_are_mutually_exclusive_and_navigation_opt_in():
    ld = description("bringup", "all.launch.py")
    for saved in ("true", "false"):
        context = defaults(ld, use_saved_map=saved)
        mapping = next(a for a in ld.entities if isinstance(a, GroupAction))
        conditional = [
            a
            for a in mapping.get_sub_entities()
            if isinstance(a, IncludeLaunchDescription) and a.condition is not None
        ]
        assert len(conditional) == 2
        assert sum(a.condition.evaluate(context) for a in conditional) == 1
        assert context.launch_configurations["enable_navigation"] == "false"
    context = defaults(ld, foxglove_port="9876", drive_params_file="/deployment/drive.yaml")
    nodes = [a for a in ld.entities if isinstance(a, Node)]
    bridge = next(a for a in nodes if a.node_package == "foxglove_bridge")
    assert parameters(bridge, context)[0]["port"] == 9876
    assert parameters(bridge, context)[0]["max_qos_depth"] == 100
    drive = next(a for a in nodes if a.node_package == "drive_controller")
    assert str(parameters(drive, context)[0]) == "/deployment/drive.yaml"
    assert parameters(drive, context)[1]["hardware_backend"] == "mcu"
    bench = defaults(ld, enable_mapping="false", enable_joystick="false", hardware_backend="sim")
    assert not mapping.condition.evaluate(bench)
    joystick = next(
        a
        for a in ld.entities
        if isinstance(a, IncludeLaunchDescription) and a.condition is not None
    )
    assert not joystick.condition.evaluate(bench)
    assert parameters(drive, bench)[1]["hardware_backend"] == "sim"
    bench.launch_configurations["enable_robot_io"] = "false"
    assert not drive.condition.evaluate(bench)


def test_camera_forwarding_and_typed_lidar_and_voice_parameters():
    ld = description("senses", "senses.launch.py")
    context = defaults(
        ld,
        camera_device="/dev/video2",
        serial_port="/dev/serial/by-id/lidar",
        audio_output_device_name="USB speaker",
        oww_host="wakeword",
        oww_port="10500",
    )
    camera = next(a for a in ld.entities if isinstance(a, IncludeLaunchDescription))
    assert (
        perform_substitutions(
            context,
            normalize_to_list_of_substitutions(dict(camera.launch_arguments)["camera_device"]),
        )
        == "/dev/video2"
    )
    assert not camera.condition.evaluate(defaults(ld, enable_camera="false"))
    nodes = [a for a in ld.entities if isinstance(a, Node)]
    voice = next(a for a in nodes if a.node_executable == "voice_agent")
    values = parameters(voice, context)[1]
    assert values["output_device_name"] == "USB speaker"
    assert values["oww_host"] == "wakeword" and values["oww_port"] == 10500
    assert values["max_session_seconds"] == 240.0
    lidar = next(a for a in nodes if a.node_package == "sllidar_ros2")
    values = parameters(lidar, context)[0]
    assert values["serial_port"] == "/dev/serial/by-id/lidar"
    assert values["serial_baudrate"] == 460800
    assert values["inverted"] is False and values["angle_compensate"] is True
    camera_ld = description("senses", "eyes.launch.py")
    camera_context = defaults(camera_ld, camera_device="/dev/video2")
    node = next(
        a for a in camera_ld.entities if isinstance(a, Node) and a.node_package == "v4l2_camera"
    )
    assert parameters(node, camera_context)[0]["video_device"] == "/dev/video2"


def test_foxglove_preserves_public_topics_and_bench_omits_robot_io():
    import re

    ld = description("bringup", "all.launch.py")
    nodes = [a for a in ld.entities if isinstance(a, Node)]
    bridge = next(a for a in nodes if a.node_package == "foxglove_bridge")
    config = parameters(bridge, defaults(ld))[0]
    for topic in (
        "/robot_description",
        "/tf",
        "/tf_static",
        "/odom",
        "/imu/data",
        "/scan",
        "/map",
        "/image_viz/compressed",
        "/voice_state",
        "/voice_transcript",
        "/wheel_diagnostics",
        "/foxglove_health",
        "/visualization_marker_array",
        "/plan",
    ):
        assert any(re.fullmatch(pattern, topic) for pattern in config["topic_whitelist"]), topic
    assert not any(
        re.fullmatch(pattern, "/unreviewed_private_topic") for pattern in config["topic_whitelist"]
    )
    context = defaults(ld, enable_robot_io="false")
    for executable in (
        "drive_controller",
        "joint_state_publisher",
        "static_transform_publisher",
        "foxglove_health_monitor.py",
    ):
        node = next(a for a in nodes if a.node_executable == executable)
        assert not node.condition.evaluate(context)


def test_robot_imu_is_sensor_only_and_requires_real_io():
    ld = description("bringup", "all.launch.py")
    imu = next(a for a in ld.entities if isinstance(a, Node) and a.node_executable == "imu_preview")
    context = defaults(ld, imu_params_file="/config/drive/imu.yaml")
    assert imu.condition.evaluate(context)
    path, options = parameters(imu, context)
    assert str(path) == "/config/drive/imu.yaml"
    assert options["preview_tf"] is False
    for key in ("enable_robot_io", "enable_imu"):
        assert not imu.condition.evaluate(defaults(ld, **{key: "false"}))
    assert not imu.condition.evaluate(defaults(ld, hardware_backend="sim"))


def test_imu_preview_has_no_drive_or_navigation():
    ld = description("bringup", "imu.launch.py")
    context = defaults(ld, foxglove_port="9888")
    nodes = [a for a in ld.entities if isinstance(a, Node)]
    assert {n.node_executable for n in nodes} == {
        "imu_preview",
        "robot_state_publisher",
        "joint_state_publisher",
        "static_transform_publisher",
        "foxglove_bridge",
    }
    bridge = next(n for n in nodes if n.node_package == "foxglove_bridge")
    imu = next(n for n in nodes if n.node_executable == "imu_preview")
    assert parameters(imu, context)[1]["preview_tf"] is True
    settings = parameters(bridge, context)[0]
    assert settings["port"] == 9888
    assert "imu/data" in settings["topic_whitelist"][0]
    assert "clientPublish" not in settings["capabilities"]


def test_imu_layout_renders_the_launched_model_in_the_stationary_frame():
    layout = json.loads((ROOT.parent / "foxglove/imu-preview.json").read_text())
    panel = layout["configById"][layout["layout"]]
    assert panel["fixedFrame"] == panel["followTf"] == "imu_world"
    assert panel["followMode"] == "follow-none"
    assert not panel["scene"]["transforms"]["visible"]
    model = panel["topics"]["/robot_description"]
    assert model["visible"] and model["controlMode"] == "transforms"
    assert model["displayMode"] == "visual"

    ld = description("bringup", "imu.launch.py")
    context = defaults(ld)
    nodes = {n.node_package: n for n in ld.entities if isinstance(n, Node)}
    params = parameters(nodes["robot_state_publisher"], context)[0]
    robot = ET.fromstring(params["robot_description"])
    assert robot.find("./link[@name='base_link']/visual") is not None
    patterns = parameters(nodes["foxglove_bridge"], context)[0]["topic_whitelist"]
    for topic in ("/tf", "/tf_static", "/robot_description"):
        assert any(re.fullmatch(pattern, topic) for pattern in patterns)


def test_full_robot_imu_layouts_use_display_only_frames():
    ld = description("bringup", "all.launch.py")
    bridge = next(
        a for a in ld.entities if isinstance(a, Node) and a.node_package == "foxglove_bridge"
    )
    patterns = parameters(bridge, defaults(ld))[0]["topic_whitelist"]
    for name in ("tilt", "motion", "lift"):
        layout = json.loads((ROOT.parent / f"foxglove/imu-{name}.json").read_text())
        panel = layout["configById"][layout["layout"]]
        frame = panel["fixedFrame"]
        assert frame == panel["followTf"] == next(iter(panel["layers"].values()))["frameId"]
        assert frame not in ("base_link", "odom", "map")
        assert panel["topics"]["/robot_description"]["visible"]
        assert panel["topics"][f"/studio/{frame}"]["visible"]
        (script,) = layout["userNodes"].values()
        assert f'child_frame_id: "{frame}"' in script["sourceCode"]
        for topic in ("/imu/data", "/tf", "/tf_static", "/robot_description"):
            assert any(re.fullmatch(pattern, topic) for pattern in patterns)
