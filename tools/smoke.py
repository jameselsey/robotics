"""Import production dependencies and inspect installed resources without starting ROS."""

import importlib
import subprocess
from pathlib import Path
from types import SimpleNamespace

from ament_index_python.packages import get_package_share_directory
from pywebrtc_audio import AudioProcessor
from senses.local_backend import create_local_agent
from senses.movement_tools import MovementController
from senses.voice_config import declare_voice_config

for module in (
    "senses.voice_agent",
    "senses.local_backend",
    "senses.local_audio",
    "senses.geniex_model",
    "drive_controller.router_bridge.bridge",
    "senses.joystick_voice_control",
    "senses.room_markers",
    "drive_controller.drive_controller_node",
    "drive_controller.angular_calibration",
    "strands.experimental.bidi.models",
    "pywebrtc_audio",
    "pyaudio",
    "gi",
    "openai",
    "websockets",
):
    importlib.import_module(module)

processor = AudioProcessor(
    sample_rate=16000,
    num_channels=1,
    echo_cancellation=True,
    noise_suppression=True,
    auto_gain_control=True,
    stream_delay_ms=10,
)
for filename in ("r2-sound-acknowledged.mp3", "stop-listening.mp3"):
    path = Path(get_package_share_directory("senses")) / "resource" / filename
    subprocess.run(["ffmpeg", "-v", "error", "-i", str(path), "-f", "null", "-"], check=True)
share = Path(get_package_share_directory("tank_description"))
subprocess.run(["check_urdf", str(share / "urdf/robot.urdf")], check=True, capture_output=True)
subprocess.run(["ros2", "pkg", "executables", "sllidar_ros2"], check=True)
subprocess.run(
    ["ros2", "launch", "bringup", "all.launch.py", "--show-args"],
    check=True,
    stdout=subprocess.DEVNULL,
)
print("Production imports, AEC construction, installed resources and launch arguments pass.")

# Exercise actual Strands decorator schemas rather than the unit suite's stubs.


class Parameters:
    def __init__(self):
        self.values = {}

    def declare_parameter(self, name, value):
        self.values[name] = value

    def get_parameter(self, name):
        return SimpleNamespace(value=self.values[name])


settings = declare_voice_config(Parameters())
agent = create_local_agent(settings, [])
controller = MovementController(
    SimpleNamespace(
        create_publisher=lambda *args: SimpleNamespace(publish=lambda msg: None),
        create_subscription=lambda *args: None,
    )
)
tools = controller.make_tools()
assert any(t.tool_spec["name"] == "drive_forward_distance" for t in tools)
print("Real local agent construction, Router client imports and movement tool schemas pass.")
