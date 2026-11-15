"""Voice parameter defaults and typed settings, independent of ROS and devices."""

import os
from dataclasses import dataclass
from pathlib import Path
from typing import Any


def parse_bool(value: Any) -> bool:
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        return value.strip().lower() in {"1", "true", "yes", "on"}
    return bool(value)


def parameter_defaults(environ=None) -> dict[str, Any]:
    """Read deployment environment defaults when a voice node is constructed."""
    environ = os.environ if environ is None else environ
    defaults = {
        "speech_url": environ.get("SPEECH_URL", "http://127.0.0.1:18085"),
        "tts_url": environ.get("TTS_URL", "http://127.0.0.1:18086"),
        "geniex_base_url": environ.get("GENIEX_BASE_URL", "http://127.0.0.1:28181/v1"),
        "geniex_model": environ.get("GENIEX_MODEL", "qualcomm/Qwen3-VL-4B-Instruct"),
        "local_tools_enabled": False,
        # False locks out movement and navigation tools, including on the camera bench.
        "enable_robot_io": True,
        # Startup-only template mode: qwen3 supplies QAIRT's missing schemas; native trusts the server.
        "local_tool_prompt_mode": "qwen3",
        "oww_host": "127.0.0.1",
        "oww_port": 10400,
        "wake_model_name": "computer",
        "chunk_size": 1280,
        "input_device_name": "Brio",
        "input_device_index": -1,
        "output_device_index": -1,
        # Maximum generated reply tokens; controls the GenieX completion bound.
        "max_tokens": int(environ.get("LOCAL_MAX_TOKENS", "1024")),
        "idle_timeout_seconds": 45.0,
        "max_session_seconds": 420.0,
        "session_heartbeat_seconds": 5.0,
        "strands_log_level": environ.get("STRANDS_LOG_LEVEL", "DEBUG"),
        "rooms_config_path": "",
        "vision_enabled": True,
        "vision_topic": environ.get("VISION_TOPIC", "/image_viz/compressed"),
        "vision_frame_timeout_seconds": 3.0,
        "led_pin": 19,
        "led_pwm_hz": 400,
        "led_amp_gain": 3.0,
        "led_smooth_alpha": 0.25,
        "output_device_name": "",
        "navigation_log_path": str(
            Path(environ.get("ROS_HOME") or Path.home() / ".ros")
            / "robopi"
            / "navigation_events.jsonl"
        ),
    }
    return defaults


@dataclass
class VoiceConfig:
    """Settings shared by conversation, inference, audio, and ROS adapters."""

    speech_url: str
    tts_url: str
    geniex_base_url: str
    geniex_model: str
    local_tools_enabled: bool
    enable_robot_io: bool
    local_tool_prompt_mode: str
    oww_host: str
    oww_port: int
    wake_model_name: str
    chunk_size: int
    input_device_name: str
    input_device_index: int
    output_device_index: int
    max_tokens: int
    idle_timeout_seconds: float
    max_session_seconds: float
    session_heartbeat_seconds: float
    strands_log_level: str
    rooms_config_path: str
    vision_enabled: bool
    vision_topic: str
    vision_frame_timeout_seconds: float
    output_device_name: str
    navigation_log_path: str
    led_pin: int
    led_pwm_hz: int
    led_amp_gain: float
    led_smooth_alpha: float


def declare_voice_config(node) -> VoiceConfig:
    """Declare the existing ROS parameters and normalize their selected values."""
    for name, default in parameter_defaults().items():
        node.declare_parameter(name, default)
    values = {}
    values["oww_host"] = str(node.get_parameter("oww_host").value)
    values["oww_port"] = int(node.get_parameter("oww_port").value)
    values["wake_model_name"] = str(node.get_parameter("wake_model_name").value)
    values["chunk_size"] = int(node.get_parameter("chunk_size").value)
    values["input_device_name"] = str(node.get_parameter("input_device_name").value)
    values["input_device_index"] = int(node.get_parameter("input_device_index").value)
    values["output_device_index"] = int(node.get_parameter("output_device_index").value)
    values["max_tokens"] = int(node.get_parameter("max_tokens").value)
    values["idle_timeout_seconds"] = float(node.get_parameter("idle_timeout_seconds").value)
    values["max_session_seconds"] = float(node.get_parameter("max_session_seconds").value)
    values["session_heartbeat_seconds"] = float(
        node.get_parameter("session_heartbeat_seconds").value
    )
    values["strands_log_level"] = str(node.get_parameter("strands_log_level").value).upper()
    values["rooms_config_path"] = str(node.get_parameter("rooms_config_path").value).strip()
    values["vision_enabled"] = parse_bool(node.get_parameter("vision_enabled").value)
    values["vision_topic"] = str(node.get_parameter("vision_topic").value).strip()
    values["vision_frame_timeout_seconds"] = float(
        node.get_parameter("vision_frame_timeout_seconds").value
    )
    values["output_device_name"] = str(node.get_parameter("output_device_name").value)
    values["navigation_log_path"] = str(node.get_parameter("navigation_log_path").value)
    values["led_pin"] = int(node.get_parameter("led_pin").value)
    values["led_pwm_hz"] = int(node.get_parameter("led_pwm_hz").value)
    values["led_amp_gain"] = float(node.get_parameter("led_amp_gain").value)
    values["led_smooth_alpha"] = float(node.get_parameter("led_smooth_alpha").value)
    for name in ("speech_url", "tts_url", "geniex_base_url", "geniex_model"):
        values[name] = str(node.get_parameter(name).value)
    values["enable_robot_io"] = parse_bool(node.get_parameter("enable_robot_io").value)
    values["local_tools_enabled"] = values["enable_robot_io"] and parse_bool(
        node.get_parameter("local_tools_enabled").value
    )
    values["local_tool_prompt_mode"] = str(node.get_parameter("local_tool_prompt_mode").value)
    if values["local_tool_prompt_mode"] not in {"native", "qwen3"}:
        raise ValueError("local_tool_prompt_mode must be native or qwen3")
    return VoiceConfig(**values)
