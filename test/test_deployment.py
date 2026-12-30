"""Deployment invariants: isolation, scoped devices, and persistent artifacts."""

import re
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]


def test_robot_is_foreground_and_devices_are_scoped():
    config = yaml.safe_load((ROOT / "docker-compose.yml").read_text())
    services = config["services"]
    for service in services.values():
        assert service.get("privileged", False) is False
        assert service.get("restart", "no") == "no"
        assert service.get("profiles")  # plain `up` must not unexpectedly start hardware
    robot = services["ros"]
    assert robot["stop_signal"] == "SIGINT"
    assert robot["network_mode"] == "host"
    assert robot["read_only"] and "devices" not in robot
    assert not any(".aws" in str(v) for v in robot["volumes"])
    assert services["checks"]["network_mode"] == "none"
    assert "volumes" not in services["checks"] and "devices" not in services["checks"]
    for name in ("speech", "geniex", "openwakeword"):
        assert all(port.startswith("127.0.0.1:") for port in services[name]["ports"])
        assert "@sha256:" in services[name]["image"]
    tts = services["tts"]
    assert all(port.startswith("127.0.0.1:") for port in tts["ports"])
    assert tts["read_only"] and "devices" not in tts
    assert tts["build"]["dockerfile"] == "docker/tts/Dockerfile"
    assert re.search(
        r"^FROM .+@sha256:[a-f0-9]{64}$",
        (ROOT / "docker/tts/Dockerfile").read_text(),
        re.M,
    )
    assert services["ros-bench"]["depends_on"]["tts"]["condition"] == "service_healthy"
    hardware = yaml.safe_load((ROOT / "compose.hardware.yaml").read_text())["services"]
    assert set(hardware) == {"ros"}
    camera = yaml.safe_load((ROOT / "compose.bench-camera.yaml").read_text())["services"][
        "ros-bench"
    ]
    assert camera["environment"]["BENCH_CAMERA_ENABLED"] == "true"
    assert camera["devices"] == ["${CAMERA_DEVICE:-/dev/video0}:/dev/video0"]
    assert "arduino-router" not in str(camera["volumes"])
    assert len(hardware["ros"]["devices"]) == 4
    assert hardware["ros"]["volumes"][0]["bind"]["create_host_path"] is False


def test_vendor_and_python_dependencies_are_locked():
    vendors = yaml.safe_load((ROOT / "vendor.repos").read_text())["repositories"]
    assert set(vendors) == {"sllidar_ros2"}
    assert re.fullmatch(r"[a-f0-9]{40}", vendors["sllidar_ros2"]["version"])
    lock = (ROOT / "docker/ros/requirements.lock").read_text()
    packages = [line for line in lock.splitlines() if line and not line.startswith("#")]
    assert len(packages) > 20
    assert all("==" in line and "--hash=sha256:" in line for line in packages)
    ignore = (ROOT / ".dockerignore").read_text().splitlines()
    assert {".git", ".aws", ".env", "runtime", "ros_venv"}.issubset(ignore)


def test_drive_inherits_bench_endpoints_and_scopes_devices():
    services = yaml.safe_load((ROOT / "docker-compose.yml").read_text())["services"]
    drive = services["ros-drive"]
    assert drive["profiles"] == ["drive"]
    assert drive["environment"] == dict(services["ros-bench"]["environment"], ROBOT_MODE="drive")
    assert set(drive["depends_on"]) == {"tts", "openwakeword"}
    overlay = yaml.safe_load((ROOT / "compose.drive.yaml").read_text())["services"]["ros-drive"]
    targets = {v["target"] for v in overlay["volumes"] if isinstance(v, dict)}
    assert targets == {"/dev/input", "/var/run/arduino-router.sock"}
    assert all("ttyUSB" not in item for item in overlay["devices"])


def test_imu_preview_needs_only_router_and_local_state():
    service = yaml.safe_load((ROOT / "docker-compose.yml").read_text())["services"]["ros-imu"]
    assert service["profiles"] == ["imu"]
    assert service["environment"]["ROBOT_MODE"] == "imu"
    assert "devices" not in service and "depends_on" not in service
    assert "./runtime/state:/state" in service["volumes"]
    assert "./src/drive_controller/config:/config/drive:ro" in service["volumes"]
    sockets = [v for v in service["volumes"] if isinstance(v, dict)]
    assert len(sockets) == 1 and sockets[0]["target"] == "/var/run/arduino-router.sock"
    assert not sockets[0]["bind"]["create_host_path"]
