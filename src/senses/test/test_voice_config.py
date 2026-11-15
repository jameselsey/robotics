"""Deployment configuration and audio selection without ROS or hardware."""

from types import SimpleNamespace

import pytest
from senses.audio_devices import select_audio_device
from senses.voice_config import declare_voice_config, parameter_defaults


class Parameters:
    def __init__(self, **overrides):
        self.values = overrides

    def declare_parameter(self, name, default):
        self.values.setdefault(name, default)

    def get_parameter(self, name):
        return SimpleNamespace(value=self.values[name])


def test_environment_defaults_and_ros_overrides(monkeypatch):
    monkeypatch.setenv("GENIEX_MODEL", "fixture")
    monkeypatch.setenv("ROS_HOME", "/state")
    settings = declare_voice_config(Parameters(geniex_model="selected", vision_enabled="false"))
    assert parameter_defaults()["geniex_model"] == "fixture"
    assert settings.geniex_model == "selected"
    assert settings.navigation_log_path == "/state/robopi/navigation_events.jsonl"
    assert settings.vision_enabled is False


def test_disabled_robot_io_overrides_tool_enable():
    settings = declare_voice_config(Parameters(local_tools_enabled=True, enable_robot_io=False))
    assert settings.local_tools_enabled is False


@pytest.mark.parametrize("direction,expected", [("input", 1), ("output", 0)])
def test_device_name_matches_only_correct_direction(direction, expected):
    devices = [
        {"name": "USB speaker", "maxInputChannels": 0, "maxOutputChannels": 2},
        {"name": "USB microphone", "maxInputChannels": 1, "maxOutputChannels": 0},
    ]
    assert select_audio_device(devices, name="usb", direction=direction) == expected
    assert select_audio_device(devices, name="missing", fallback_index=3) == 3
    assert select_audio_device(devices, name="missing") is None
    with pytest.raises(ValueError):
        select_audio_device(devices, name="usb", direction="other")
