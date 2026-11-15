"""ROS 2 voice agent node backed by local speech services and Strands."""

import asyncio
import json
import logging
import select
import socket
import threading
import time
from pathlib import Path

import pyaudio
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from std_msgs.msg import String
from strands import tool
from strands_tools import current_time

from senses.audio_devices import select_audio_device
from senses.audio_feedback import LedController
from senses.local_backend import close_unused_warm_session, local_session
from senses.movement_tools import MovementController
from senses.semantic_map_tools import SemanticMapController
from senses.vision_tools import VisionController
from senses.voice_config import declare_voice_config
from senses.wyoming_protocol import wyoming_recv_event, wyoming_send_event


class VoiceAgent(Node):
    def __init__(self):
        super().__init__("voice_agent")
        self.get_logger().info("Voice agent node starting (wake word + local speech).")

        self.state_pub = self.create_publisher(String, "voice_state", 10)
        self.transcript_pub = self.create_publisher(String, "voice_transcript", 10)
        self.create_subscription(String, "voice_control", self._voice_control_callback, 10)
        self._movement = MovementController(self)
        self._manual_wake_event = threading.Event()
        self._conversation_stop_event: threading.Event | None = None
        self._conversation_lock = threading.Lock()

        self.config = declare_voice_config(self)
        self.RATE = 16000
        self.CHANNELS = 1
        self.WIDTH_BYTES = 2
        self.FORMAT = pyaudio.paInt16

        package_dir = Path(get_package_share_directory("senses"))
        self.sound_path = str(package_dir / "resource" / "r2-sound-acknowledged.mp3")
        self.stop_sound_path = str(package_dir / "resource" / "stop-listening.mp3")
        if not self.config.rooms_config_path:
            self.config.rooms_config_path = str(package_dir / "config" / "rooms.yaml")
        self._semantic_map = SemanticMapController(
            self,
            self.config.rooms_config_path,
            navigation_log_path=self.config.navigation_log_path,
        )
        self._vision = VisionController(
            self,
            topic=self.config.vision_topic,
            enabled=self.config.vision_enabled,
            frame_timeout_seconds=self.config.vision_frame_timeout_seconds,
            local_base_url=self.config.geniex_base_url,
            local_model=self.config.geniex_model,
        )

        try:
            logging.getLogger("strands").setLevel(
                getattr(logging, self.config.strands_log_level, logging.DEBUG)
            )
        except Exception:
            pass

        self.pa = pyaudio.PyAudio()
        self._log_audio_devices()
        self.input_device = self._find_audio_device(
            self.config.input_device_name, self.config.input_device_index
        )
        self.output_device = self._find_audio_device(
            self.config.output_device_name, self.config.output_device_index, direction="output"
        )
        self.led = LedController(
            self,
            pin=self.config.led_pin,
            pwm_hz=self.config.led_pwm_hz,
            amp_gain=self.config.led_amp_gain,
            smooth_alpha=self.config.led_smooth_alpha,
        )

        self._stop = False
        self._thread = threading.Thread(target=self._wake_loop, daemon=True)
        self._thread.start()

    def _publish_state(self, state: str) -> None:
        msg = String()
        msg.data = state
        self.state_pub.publish(msg)
        self.get_logger().info(f"Voice state: {state}")

    def _voice_control_callback(self, msg: String) -> None:
        command = (msg.data or "").strip().lower()
        if command == "wake":
            self.get_logger().info("Voice control wake requested")
            self._manual_wake_event.set()
            return
        if command == "stop":
            self.get_logger().info("Voice control stop requested")
            with self._conversation_lock:
                stop_event = self._conversation_stop_event
            if stop_event is not None:
                self._movement.cancel_session()
                stop_event.set()
            else:
                self._manual_wake_event.clear()
            return
        self.get_logger().warn(f"Ignoring unknown voice control command: {msg.data!r}")

    def _log_audio_devices(self) -> None:
        for i in range(self.pa.get_device_count()):
            info = self.pa.get_device_info_by_index(i)
            name = info.get("name", "")
            max_input = int(info.get("maxInputChannels", 0))
            max_output = int(info.get("maxOutputChannels", 0))
            if max_input > 0 or max_output > 0:
                self.get_logger().info(
                    f"Audio device index={i}, inputs={max_input}, outputs={max_output}, name={name}"
                )

    def _find_audio_device(self, device_name, fallback_index, direction="input"):
        devices = [self.pa.get_device_info_by_index(i) for i in range(self.pa.get_device_count())]
        index = select_audio_device(
            devices, name=device_name, fallback_index=fallback_index, direction=direction
        )
        if index is None:
            self.get_logger().warn(f"Using system default {direction} device")
        else:
            self.get_logger().info(f"Selected audio {direction} device index={index}")
        return index

    def destroy_node(self):
        self._stop = True
        with self._conversation_lock:
            if self._conversation_stop_event is not None:
                self._conversation_stop_event.set()
        if hasattr(self, "_thread"):
            self._thread.join(timeout=12)
        try:
            close_unused_warm_session(self.config.speech_url)
        except Exception as exc:
            self.get_logger().warn(f"Unused ASR warm-up session cleanup failed: {exc}")
        self.led.close()
        try:
            if getattr(self, "pa", None):
                self.pa.terminate()
        except Exception:
            pass
        super().destroy_node()

    def _wake_loop(self):
        self._publish_state("idle")
        while rclpy.ok() and not self._stop:
            sock = None
            mic_stream = None
            try:
                sock = socket.create_connection(
                    (self.config.oww_host, self.config.oww_port), timeout=5
                )
                sock.settimeout(3)
                wyoming_send_event(sock, "detect", {"names": [self.config.wake_model_name]})
                wyoming_send_event(
                    sock,
                    "audio-start",
                    {"rate": self.RATE, "width": self.WIDTH_BYTES, "channels": self.CHANNELS},
                )

                mic_stream = self.pa.open(
                    format=self.FORMAT,
                    channels=self.CHANNELS,
                    rate=self.RATE,
                    input=True,
                    frames_per_buffer=self.config.chunk_size,
                    input_device_index=self.input_device,
                )

                self.get_logger().info(
                    f"Listening for wake word '{self.config.wake_model_name}'..."
                )
                detected = False
                detected_name = None

                while rclpy.ok() and not self._stop:
                    if self._manual_wake_event.is_set():
                        self._manual_wake_event.clear()
                        detected = True
                        detected_name = "controller"
                        break

                    pcm_bytes = mic_stream.read(self.config.chunk_size, exception_on_overflow=False)
                    wyoming_send_event(
                        sock,
                        "audio-chunk",
                        {"rate": self.RATE, "width": self.WIDTH_BYTES, "channels": self.CHANNELS},
                        payload=pcm_bytes,
                    )

                    ready, _, _ = select.select([sock], [], [], 0)
                    if not ready:
                        continue

                    event_type, data, _payload = wyoming_recv_event(sock)
                    if event_type == "detection":
                        detected = True
                        detected_name = data.get("name") or self.config.wake_model_name
                        break
                    if event_type == "not-detected":
                        break

                try:
                    wyoming_send_event(sock, "audio-stop", {})
                except Exception:
                    pass
                if mic_stream:
                    mic_stream.stop_stream()
                    mic_stream.close()
                    mic_stream = None

                if not detected:
                    continue

                # Close the wake-word mic stream before opening the transcription stream.
                self.get_logger().info(f"Wake word detected (model={detected_name})")
                self._publish_state("wake_detected")
                asyncio.run(self._run_conversation())
                self.led.off()
                self._publish_state("idle")

            except Exception as exc:
                self.get_logger().error(f"Voice wake loop error: {exc}")
                self.led.off()
                time.sleep(1.0)
            finally:
                try:
                    if mic_stream:
                        mic_stream.close()
                except Exception:
                    pass
                try:
                    if sock:
                        sock.close()
                except Exception:
                    pass

    def _make_sleep_tool(self, stop_event: threading.Event):
        @tool
        def go_to_sleep() -> str:
            """End this voice conversation and return the robot to wake-word listening mode."""
            stop_event.set()
            return "Going back to sleep."

        return go_to_sleep

    def _publish_transcript(self, transcript):
        message = String()
        message.data = json.dumps(transcript, sort_keys=True)
        self.transcript_pub.publish(message)

    async def _run_conversation(self):
        self._movement.arm_session()
        self._publish_state("conversation")
        stop_event = threading.Event()
        with self._conversation_lock:
            self._conversation_stop_event = stop_event
        try:
            tools = []
            if self.config.local_tools_enabled:
                tools = (
                    [current_time, self._make_sleep_tool(stop_event)]
                    + self._movement.make_tools()
                    + self._semantic_map.make_tools()
                    + self._vision.make_tools()
                )
            else:
                self.get_logger().warn(
                    "Local robot tools disabled until structured-tool validation passes"
                )
            return await local_session(self, stop_event, tools)
        finally:
            self._movement.cancel_session()
            stop_event.set()
            with self._conversation_lock:
                if self._conversation_stop_event is stop_event:
                    self._conversation_stop_event = None
            self._publish_state("sleeping")


def main(args=None):
    rclpy.init(args=args)
    node = VoiceAgent()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
