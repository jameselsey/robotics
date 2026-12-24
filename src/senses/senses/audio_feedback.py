"""MCU LED feedback and sound effects on the selected audio output device."""

import os
import socket
import subprocess
import threading

import numpy as np
import pyaudio
from drive_controller.mcu_backend import RouterTransport


class BenchLed:
    def __init__(self, path):
        self.path = path
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.sock.settimeout(0.15)

    def call(self, method, value):
        if method != "robot_led":
            raise ValueError("Bench permits LED feedback only")
        self.sock.sendto(bytes([round(value * 255)]), self.path)

    def close(self):
        self.sock.close()


class LedController:
    def __init__(self, node, pin, pwm_hz, amp_gain, smooth_alpha, transport=None):
        # Legacy pin/frequency parameters accepted for compatibility; firmware owns IO.
        self._node, self._amp_gain, self._smooth_alpha = node, amp_gain, smooth_alpha
        self._brightness = 0.0
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._transport = transport
        self._thread = threading.Thread(target=self._writer, daemon=True)
        self._thread.start()

    def _writer(self):
        try:
            if os.environ.get("ROBOT_MODE") == "bench":
                path = os.environ.get("BENCH_LED_SOCKET")
                if not path:
                    return
                self._transport = BenchLed(path)
            elif self._transport is None:
                self._transport = RouterTransport()
            while not self._stop.is_set():
                with self._lock:
                    value = self._brightness
                self._transport.call("robot_led", value)
                self._stop.wait(0.05)
        except Exception as exc:
            self._node.get_logger().warn(f"MCU LED unavailable: {exc}")
        finally:
            if self._transport is not None:
                try:
                    self._transport.call("robot_led", 0.0)
                except Exception:
                    pass
                self._transport.close()

    def wake(self):
        self.set(0.65)

    def off(self):
        self.set(0.0)

    def set(self, value):
        with self._lock:
            self._brightness = max(0.0, min(1.0, value))

    def audio_bytes(self, data):
        if not data:
            self.off()
            return
        audio = np.frombuffer(data[: len(data) // 2 * 2], dtype="<i2").astype(np.float32)
        if not audio.size:
            return
        amp = float(np.sqrt(np.mean((audio / 32768.0) ** 2)))
        target = min(1.0, self._amp_gain * amp)
        with self._lock:
            self._brightness = (
                self._smooth_alpha * self._brightness + (1.0 - self._smooth_alpha) * target
            )

    def close(self):
        self._stop.set()
        self._thread.join(timeout=5)


def play_sound_with_led(node, led, sound_path, label, pa, output_device):
    """Finish the sound before releasing playback to conversation/wake listening."""
    stream = None
    try:
        rate = (
            int(pa.get_device_info_by_index(output_device)["defaultSampleRate"])
            if output_device is not None
            else 16000
        )
        pcm = subprocess.run(
            [
                "ffmpeg",
                "-hide_banner",
                "-loglevel",
                "error",
                "-i",
                sound_path,
                "-f",
                "s16le",
                "-ac",
                "1",
                "-ar",
                str(rate),
                "pipe:1",
            ],
            check=True,
            capture_output=True,
            timeout=10,
        ).stdout
        stream = pa.open(
            format=pyaudio.paInt16,
            channels=1,
            rate=rate,
            output=True,
            output_device_index=output_device,
        )
        frame_bytes = int(rate * 0.02) * 2
        for start in range(0, len(pcm), frame_bytes):
            chunk = pcm[start : start + frame_bytes]
            led.audio_bytes(chunk)
            stream.write(chunk)
    except Exception as exc:
        node.get_logger().warn(f"Could not play {label} sound: {exc}")
    finally:
        if stream is not None:
            stream.stop_stream()
            stream.close()
        led.off()
