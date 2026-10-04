"""Use the real protocol parser at the launch boundary without sending IO commands."""

import importlib.util
from pathlib import Path

import pytest
from drive_controller.mcu_backend import SimulatedTransport


def load_launcher():
    spec = importlib.util.spec_from_file_location(
        "readiness_launcher", Path(__file__).resolve().parents[1] / "docker/ros/robot-start.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize("state", ["idle", "enabled", "fault", "wrong_protocol"])
def test_startup_reads_status_and_fails_closed_before_ros(state):
    transport = SimulatedTransport()
    payload = transport.call("robot_state")
    if state == "enabled":
        payload["enabled"] = True
    elif state == "fault":
        payload["fault"] = "fixture fault"
    elif state == "wrong_protocol":
        payload["protocol"] = 99

    class ReadOnlyTransport:
        calls = []

        def call(self, method, *args):
            self.calls.append((method, args))
            assert method == "robot_state" and not args
            return payload

    reader = ReadOnlyTransport()
    if state == "idle":
        snapshot = load_launcher().check_mcu(reader)
        assert not snapshot.enabled and snapshot.left == snapshot.right == 0
    else:
        with pytest.raises((RuntimeError, ValueError)):
            load_launcher().check_mcu(reader)
    assert reader.calls == [("robot_state", ())]
